// act_ms41908 — the Panasonic MS41908M (AN41908A clone) SPI lens stepper.
//
// The Xiongmai HI3516D_N81820 boards (HiSilicon Hi3516A V100) drive zoom/focus
// with an MS41908M wired straight to the SoC — SPI1 (/dev/spidev1.0) + PL061 GPIO
// (EN chip-select, VD_FZ move latch) — with no UART lens MCU. The bus/register
// map, SPI1 pinmux+clock, interrupt setup and per-move handshake are the ones the
// OpenIPC/motors `ms41908-lens` tool proved on hardware, ported here verbatim.
//
// Two things make a stepper fit behind motion.c's Pelco-shaped policy:
//
//   1. motion.c drives a lens as *continuous* travel (drive(+1) ... drive(0)). So
//      emit() does not step — it just sets a direction — and a stepping thread
//      issues micro-step bursts at a fixed cadence while a direction is held. Steps
//      then track time linearly. (The autofocus search on this lens is af3, which
//      steps exactly through focus_step(); see focus_steps below.)
//
//   2. The MS41908M reports no magnification (there is no MCU). But WE command the
//      zoom stepper, so we dead-reckon the zoom position and derive magnification
//      from it, pushing it through af_zoom_report() exactly where the UART reader
//      would.
//
// CALIBRATION: the zoom->magnification curve (ms_zoom_mag) and the focus mechanics
// below are best-effort for LENS_LH13_FHD_X16 and are finalised by an on-hardware
// pass. The soft travel limits are the measured libxmaf values and are exact.
//
// The motor only STEPS while the ISP pipeline is producing VD timing, so majestic
// must be streaming for motion — SPI register access (init) needs no streamer.
//
// Another board says how it differs in the ptz.lens* keys (ms_board_read): its spidev,
// whether the Hi3516A registers above exist, the GPIO that carries VD_FZ, each
// motor's gear ratio and wiring, and the lens figures. A lens with no focus
// statistic to search can carry a zoom-to-focus table, along which focus follows
// every zoom.

#include "act_ms41908.h"
#include "actuator.h"
#include "motion.h"
#include "settings.h"

#include <majestic/af_plugin_abi.h>

#include <errno.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <majestic/log.h>

Actuator act_ms41908;   // the vtable, at the end: ms_lens_from_config sets its focus travel

// musl's <sys/ioctl.h> does not expose _IOC_SIZEBITS, which <linux/spi/spidev.h>'s
// SPI_IOC_MESSAGE() references; the kernel value is 14. glibc/uClibc define it, so
// this only fills the musl gap (the OpenIPC target toolchain).
#ifndef _IOC_SIZEBITS
#define _IOC_SIZEBITS 14
#endif

// engine.c: the magnification sink. A UART lens reaches it via the reader thread;
// we reach it directly from the stepping thread as the zoom position changes.
void af_zoom_report(float mag);

// ---- device / register map (from the ms41908-lens tool) --------------------

#define MS_SPI_FLAGS (SPI_LSB_FIRST | SPI_CS_HIGH) /* 0x0C with mode 0, as libxmaf */

#ifndef MS_GPIO_ROOT
#define MS_GPIO_ROOT "/sys/class/gpio"
#endif

#define GPIO_BASE(g) (0x20140000u + (unsigned)(g) * 0x10000u)
#define GPIO_DIR(g) (GPIO_BASE(g) + 0x400u)
#define EN_GRP 8
#define EN_PIN 7 /* xmspi_enable — HIGH during each SPI transfer */
#define VD_GRP 10
#define VD_PIN 5 /* VD_FZ move latch/trigger */
#define PIF_GRP 0
#define PIF_PIN 3 /* focus photo-interrupter (input) */
#define PIZ_GRP 0
#define PIZ_PIN 4 /* zoom photo-interrupter (input) */

#define INTR_STAT 0x20220414u
#define INTR_CLR 0x2022041Cu
#define ISR_ZOOM 1
#define ISR_FOCUS 0

#define CTRL_BASE 0x0400
#define CTRL_DIR 0x0100
#define REG_ZOOM 0x24
#define REG_FOCUS 0x29

// The coil duty of a channel, both coils in one word, in the register below its
// ctrl register (0x23, 0x28). A motor that steps gets DUTY_MOVE, the value
// libxmaf writes. A motor that stands gets a third of full scale, the share
// Novatek's AN41908 driver holds a lens at between moves (STANDBY_PWR_PULSE_WIDTH,
// 0x37 of PWMMOD 21 x 8). Full scale here is the PWMMOD 28 x 8 that init's
// 0x5C02 in 0x20 sets.
#define DUTY_MOVE 0xD0D0
#define DUTY_REST 0x4A4A
#define REST_AFTER_MS 100

// The stepping cadence (MS_STEP_BURST / MS_BURST_MS) and the derived focus
// mechanics (MS_TRAVEL_MS / MS_TRAVEL_MAX_MS / MS_BACKLASH_MS) live in
// act_ms41908.h so the unit test pins the derivation.

// The pure helpers (ms_verb_axis / ms_clamp_step / ms_zoom_mag) live in
// ms41908_calc.c, declared in act_ms41908.h, so the unit test can pin them
// without this file's SPI / /dev/mem / thread / log dependencies.

// ---- transport state -------------------------------------------------------

static pthread_mutex_t s_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_cv = PTHREAD_COND_INITIALIZER;
static pthread_t s_thread;
static bool s_thread_valid = false;
static volatile int s_run = 0;
static int s_focus_dir = 0;   // -1 near, +1 far, 0 stop
static int s_zoom_dir = 0;    // -1 wide, +1 tele, 0 stop
static int s_focus_pos = 0;   // microsteps from the near stop, [0, MS_FOCUS_MAX]
static int s_focus_last_dir = 0;   // +1 FAR / -1 NEAR: the last focus burst's way; 0 none yet
static int s_zoom_pos = 0;    // microsteps from the wide stop, [0, MS_ZOOM_MAX]
// The lens has no absolute position sensor, so a software counter seeded at 0 is
// NOT a physical reference until an axis has been driven onto its home (near/wide)
// stop. Until then the toward-0 soft limit is suppressed (so the homing seek runs)
// and zoom magnification is not published (its origin is unknown). s_*_run counts
// microsteps driven toward 0 in one continuous sweep; a full travel's worth means
// the axis is at its stop.
static bool s_focus_homed = false;
static bool s_zoom_homed = false;
static int s_focus_run = 0;
static int s_zoom_run = 0;
// A magnification restored from the last run (ms_seed_zoom), or <0 for none. The
// zoom stepper holds position unpowered, so this IS where the lens still sits: it
// seeds s_zoom_pos and marks zoom homed WITHOUT a physical seek, so the step
// thread reports magnification from the first move instead of leaving /zoom stale
// until the operator drives fully wide. Applied under s_mu on every open (the
// transport can reopen on a retry), and immediately if the thread is already up.
static float s_zoom_seed_mag = -1.0f;

// The lens on this chip, read at open (ms_lens_from_config): the LH13 16x lens's
// figures unless ptz.lens* say otherwise. s_swap puts zoom on the focus motor and
// focus on the zoom motor, for a lens wired the other way round to the chip.
static MsLens s_lens = MS_LENS_DEFAULT;
static bool s_swap = false;
// The board, read from majestic.yaml at open, and the bus that reaches the chip
// (NULL while closed). A test may put its own bus in place (ms41908_set_io).
static MsBoard s_board;
static const MsIo *s_io = NULL;
static const MsIo *s_test_io = NULL;
// Zoom-to-focus tracking (MsBoard.track_*): focus is kept s_track_offset steps
// off the table's curve. The offset is what the last focus move that was not
// tracking left, so a focus set by hand or by a pass is kept through a zoom.
// Until one is known (s_track_set) nothing tracks.
static int s_track_offset = 0;
static bool s_track_set = false;
// Focus was put where it is by something other than tracking, and the zoom has not
// moved since, so tracking leaves it there. Otherwise the clamp in
// track_target_locked takes a focus just homed onto its stop out to stop_clear,
// between the steps of the pass that homed it.
static bool s_track_held = false;
// The end of a zoom-out (MsBoard.zoom_out_overshoot). The zoom gear has slack: after
// a reversal toward wide the lens sits that much more tele than its count, while a
// tracking table is measured approaching every point from the wide side. So a
// zoom-out that ends is carried on wide and brought back tele by the same count.
// 1 = the wide leg, 2 = the tele leg, 0 = none. The legs are counted here, on the
// stepping thread, where the steps are: a leg clamped at the wide end is returned
// exactly as far as it went, which a timed leg could not do.
static int s_bounce = 0;
static int s_bounce_left = 0;    // steps still to go on this leg
static int s_bounce_taken = 0;   // steps the wide leg went, for the tele leg to return
static bool s_zoom_last_wide = false;   // the last zoom burst went wide
// Homing at open (ptz.lensHome), for a lens whose photo-interrupters read nothing
// useful, so that no position is ever a guess: 1 = ramming zoom into its home
// stop, 2 = ramming focus into its near stop, 3 = taking zoom back to where the
// last run left it (s_zoom_target), 4 = then focus (s_focus_target), 5 = back onto
// it moving NEAR when that is how it was reached, 0 = none or done. Focus goes back
// last because a zoom displaces it.
static int s_home_phase = 0;
static bool s_unhomed_told = false;   // the refused-move warning, once per open
static int s_zoom_target = -1;
static int s_focus_target = -1;
// The side the focus target was arrived at from (+1 FAR, -1 NEAR, 0 not known). Homing
// leaves focus on its near stop, so phase 4 always moves FAR; a target last reached
// moving NEAR is then overshot by MS_FOCUS_OVERSHOOT and taken back NEAR (phase 5), so
// the gear slack sits where it sat. Arriving FAR at a position a pass landed on moving
// NEAR put the #2385 dome 7 microsteps off it after every reboot, visibly soft at wide.
static int s_focus_target_dir = 0;
static int s_focus_seed_dir = 0;   // the side that came with s_focus_seed
#define MS_FOCUS_OVERSHOOT 64      // past any gear slack seen (the estimate is ~40)
// The focus position the engine restored for this boot (ms_seed_focus), kept like
// s_zoom_seed_mag: the engine sends it once, and the lens may open only on a later
// retry, so every open takes it from here. <0 for none.
static long s_focus_seed = -1;
static bool s_lens_home = false;   // ptz.lensHome, as read at the last open
// The positions last logged, so a move's end is logged once (ms_log_positions).
static int s_logged_zoom = -1, s_logged_focus = -1;
static bool s_moved_manual = false;   // an operator's move stepped since the last log

// Synchronous precise-move channel, for af3's step-based focus search. emit() must never block
// (it is called under motion.c's policy lock), so the SPI work stays on the stepping thread: a
// caller (the engine worker running af3) posts a request here, signals the thread, and waits on
// s_done for the result — the thread owns the bus, the caller only blocks itself. kind: 0 = none,
// 1 = move exactly n focus microsteps in s_req_dir, 2 = home focus (ram to the near stop). abort
// is raised by any emit() so a manual/zoom command preempts a precise move promptly.
static pthread_cond_t s_done = PTHREAD_COND_INITIALIZER;
static uint16_t s_ircut = 0;   // the filter pulse asked for (MS_IRCUT_IN or _OUT), 0 for none
static long long s_ircut_at = 0;    // not before this (real_now_us), after a failed one
static bool s_ircut_hot = false;    // the filter's output may still be on
static int s_ircut_tries = 0;       // failed attempts to put it off
static bool s_setup_owed = false;   // the chip was reset and has not taken its setup yet
static int s_req_kind = 0;
static int s_req_dir = 0;
static int s_req_n = 0;
static long s_req_rot_us = 0;   // a timed step's rotation; 0 for a step at the cadence
static int s_req_moved = 0;
static volatile int s_req_abort = 0;

static int spi_fd = -1;
static bool s_swap_bits = false;    // the controller sends the high bit first only
static bool s_split_read = false;   // ... and cannot receive while it sends
static int mem_fd = -1;
static int strobe_fd = -1;

// ---- /dev/mem MMIO (page-cached), from the tool ----------------------------

#define MAX_PAGES 16
static struct { uint32_t base; volatile uint8_t *p; } pages[MAX_PAGES];

static volatile uint32_t *reg(uint32_t phys) {
    uint32_t base = phys & ~0xFFFu;
    int i;
    for (i = 0; i < MAX_PAGES && pages[i].p; i++) {
        if (pages[i].base == base) {
            return (volatile uint32_t *)(pages[i].p + (phys & 0xFFF));
        }
    }
    if (i == MAX_PAGES) return NULL;
    // Issue SYS_mmap2 directly (offset in PAGES), NOT the libc mmap symbol.
    // majestic exports a uClibc-ABI mmap for the vendor MPP blobs — signature
    // `mmap(..., uint32_t off_bytes)` (src/libc/uclibc.c) — and when majestic
    // dlopens this .so, our <sys/mman.h> mmap (64-bit off_t) binds to THAT symbol.
    // The 64-bit offset is then read as the wrong 32-bit register, so the mapping
    // lands on a garbage page and register reads come back as RAM (observed:
    // GPIO8 0x201C0000 read junk while /dev/spidev worked). The raw syscall is
    // immune to which mmap symbol wins.
    // SYS_mmap2 (offset in 4 KiB pages) is the 32-bit ARM entry this camera runs;
    // off the target -- the native host build that only exists to catch compile
    // errors, never to touch hardware -- fall back to the libc mmap so the file
    // still compiles.
#ifdef SYS_mmap2
    void *m = (void *)syscall(SYS_mmap2, NULL, (size_t)0x1000,
                              PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, base >> 12);
#else
    void *m = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd,
                   (off_t)base);
#endif
    if (m == MAP_FAILED) {
        log_e("ms41908: mmap %#x: %s", base, strerror(errno));
        return NULL;
    }
    pages[i].base = base;
    pages[i].p = m;
    return (volatile uint32_t *)(pages[i].p + (phys & 0xFFF));
}

static void unmap_pages(void) {
    for (int i = 0; i < MAX_PAGES && pages[i].p; i++) {
        munmap((void *)pages[i].p, 0x1000);
        pages[i].p = NULL;
        pages[i].base = 0;
    }
}

static uint32_t mmio_r(uint32_t a) { volatile uint32_t *r = reg(a); return r ? *r : 0; }
static void mmio_w(uint32_t a, uint32_t v) { volatile uint32_t *r = reg(a); if (r) *r = v; }

static void gpio_set(int g, int pin, bool lvl) {
    mmio_w(GPIO_BASE(g) + (1u << (pin + 2)), lvl ? (1u << pin) : 0);
}
static bool vd_fz_pulse(void) {
    gpio_set(VD_GRP, VD_PIN, true);
    usleep(1000);
    gpio_set(VD_GRP, VD_PIN, false);
    return true;
}
static void clear_isr(int bit) { mmio_w(INTR_CLR, mmio_r(INTR_CLR) | (1u << bit)); }
static int poll_done(int bit, int timeout_us) {
    for (int w = 0; w < timeout_us; w += 2000) {
        if ((mmio_r(INTR_STAT) >> bit) & 1) return 1;
        usleep(2000);
    }
    return 0;
}

// Validate that every register page the backend needs actually mapped. reg()
// caches pages and returns NULL on a failed mmap, after which mmio_r() reads 0
// and mmio_w() silently drops the write — so without this a failed mapping would
// leave the VD pulse (or a GPIO direction) a no-op while every move still reported
// success and advanced the software position. Called at open; a page maps once
// and stays mapped until close, so a validated page cannot then fail at runtime.
static bool map_required(void) {
    static const uint32_t bases[] = {
        0x200F0000u,  // IOCONFIG pinmux
        0x20140000u,  // GPIO0 (focus/zoom PI)
        0x201C0000u,  // GPIO8 (EN chip-select) + SPI1 clock
        0x201E0000u,  // GPIO10 (VD_FZ)
        0x20220000u,  // motion-done interrupt block
    };
    for (unsigned i = 0; i < sizeof bases / sizeof *bases; i++) {
        if (!reg(bases[i])) {
            log_e("ms41908: cannot map register page %#x", bases[i]);
            return false;
        }
    }
    return true;
}

// SPI1 pad-function + clock + the EN chip-select GPIO. OpenIPC leaves the pads as
// GPIO, so this must run before any SPI or every read is 0 (libxmaf ms419_plsintr_init).
static void spi_pads_init(void) {
    mmio_w(0x200F0060, 1); mmio_w(0x200F0064, 1); mmio_w(0x200F0068, 1); /* SPI1 SCLK/SDO/SDI = func 1 */
    mmio_w(0x200F006C, 0);
    mmio_w(0x201C0000, mmio_r(0x201C0000) | 0x80u);                     /* SPI1 clock enable */
    mmio_w(GPIO_DIR(EN_GRP), mmio_r(GPIO_DIR(EN_GRP)) | (1u << EN_PIN)); /* EN output */
    gpio_set(EN_GRP, EN_PIN, false);                                    /* xmspi_disable */
}

static void plsintr_init(void) {
    spi_pads_init();
    mmio_w(0x200F0150, 1); mmio_w(0x200F014C, 1);
    for (uint32_t a = 0x20220400; a <= 0x20220410; a += 4) mmio_w(a, mmio_r(a) & ~3u);
    mmio_w(INTR_CLR, mmio_r(INTR_CLR) | 3u);
    mmio_w(0x200F00A4, 0);
    mmio_w(GPIO_DIR(VD_GRP), mmio_r(GPIO_DIR(VD_GRP)) | (1u << VD_PIN)); /* VD_FZ output */
    gpio_set(VD_GRP, VD_PIN, false);
    mmio_w(0x200F00E0, 0); mmio_w(0x200F00E4, 0);
    mmio_w(GPIO_DIR(PIF_GRP),
           mmio_r(GPIO_DIR(PIF_GRP)) & ~((1u << PIF_PIN) | (1u << PIZ_PIN))); /* PIs input */
}

// ---- the buses --------------------------------------------------------------
//
// The Hi3516A board reaches the chip-enable, VD_FZ and the done interrupt through
// SoC registers mapped from /dev/mem. On a board with MsBoard.hisilicon clear the
// SPI controller selects the chip, VD_FZ is a sysfs GPIO, and nothing signals the
// end of a burst.

static bool spidev_open(const MsBoard *b) {
    int fd = open(b->spidev, O_RDWR);
    if (fd < 0) return false;   // motion.c owns the rate-limited retry logging
    uint8_t mode = (uint8_t)(b->spi_mode | MS_SPI_FLAGS), bits = 8;
    uint32_t hz = (uint32_t)b->spi_hz;
    // A controller that knows neither flag (MStar's MSPI) refuses the mode. The bit order
    // is then made here. The select level cannot be: a board built on such a controller
    // has to turn it around itself.
    int set = ioctl(fd, SPI_IOC_WR_MODE, &mode);
    s_swap_bits = s_split_read = false;
    if (set < 0 && errno == EINVAL) {
        mode &= (uint8_t)~SPI_LSB_FIRST;
        s_swap_bits = true;
        set = ioctl(fd, SPI_IOC_WR_MODE, &mode);
        if (set < 0 && errno == EINVAL) {
            mode &= (uint8_t)~SPI_CS_HIGH;
            set = ioctl(fd, SPI_IOC_WR_MODE, &mode);
        }
        if (set >= 0)
            log_i("ms41908: %s sends the high bit first%s; bits are reversed here", b->spidev,
                  mode & SPI_CS_HIGH ? "" : " and selects low");
    }
    if (set < 0 ||
        ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
        ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &hz) < 0) {
        log_e("ms41908: SPI config: %s", strerror(errno));
        close(fd);
        return false;
    }
    spi_fd = fd;
    return true;
}

static void spidev_close(void) {
    if (spi_fd >= 0) { close(spi_fd); spi_fd = -1; }
}

static bool spidev_xfer(const unsigned char tx[3], unsigned char rx[3]) {
    unsigned char out[3], in[3] = {0};
    for (int i = 0; i < 3; i++) out[i] = s_swap_bits ? ms_rev8(tx[i]) : tx[i];
    // A write asks for nothing back: a controller that sends first and receives after
    // would clock three more bytes into the chip, which are one more register to it.
    bool read = tx[0] & 0x40;
    struct spi_ioc_transfer tr[2] = {{
        .tx_buf = (unsigned long)out, .rx_buf = read ? (unsigned long)in : 0,
        .len = 3, .speed_hz = (uint32_t)s_board.spi_hz, .bits_per_word = 8,
    }};
    int rc;
    if (read && s_split_read) {
        tr[1] = tr[0];
        tr[0].rx_buf = 0;
        tr[0].len = 1;
        tr[1].tx_buf = 0;
        tr[1].rx_buf = (unsigned long)(in + 1);
        tr[1].len = 2;
        rc = ioctl(spi_fd, SPI_IOC_MESSAGE(2), tr);
    } else {
        rc = ioctl(spi_fd, SPI_IOC_MESSAGE(1), tr);
    }
    for (int i = 0; i < 3; i++) rx[i] = s_swap_bits ? ms_rev8(in[i]) : in[i];
    // SPI_IOC_MESSAGE returns the byte count on success. A short or zero transfer
    // means the command did not fully reach the controller, so it is a failure:
    // returning true here would advance the software position (and publish a
    // magnification) for a move the motor never got.
    if (rc != 3) {
        log_e("ms41908: spi transfer %d of 3: %s", rc,
              rc < 0 ? strerror(errno) : "short");
        return false;
    }
    return true;
}

static long long real_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}

static void real_sleep_us(long us) {
    if (us > 0) usleep((useconds_t)us);
}

static bool hisi_xfer(const unsigned char tx[3], unsigned char rx[3]) {
    gpio_set(EN_GRP, EN_PIN, true);
    bool ok = spidev_xfer(tx, rx);
    gpio_set(EN_GRP, EN_PIN, false);
    return ok;
}

static void hisi_close(void) {
    unmap_pages();
    if (mem_fd >= 0) { close(mem_fd); mem_fd = -1; }
    spidev_close();
}

static bool hisi_open(const MsBoard *b) {
    if (!spidev_open(b)) return false;
    mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (mem_fd < 0) {
        log_e("ms41908: open /dev/mem: %s", strerror(errno));
        spidev_close();
        return false;
    }
    if (!map_required()) {
        // A required register page could not be mapped; without it a GPIO or the
        // VD pulse would silently no-op while moves still reported success.
        hisi_close();
        return false;
    }
    plsintr_init();
    return true;
}

// Channel AB signals done on interrupt bit 1, CD on bit 0.
static void hisi_done_clear(int ch) { clear_isr(ch ? ISR_FOCUS : ISR_ZOOM); }
static bool hisi_done_wait(int ch, long us) { return poll_done(ch ? ISR_FOCUS : ISR_ZOOM, (int)us); }

static const MsIo hisi_io = {
    .open = hisi_open,
    .close = hisi_close,
    .xfer = hisi_xfer,
    .strobe = vd_fz_pulse,
    .done_clear = hisi_done_clear,
    .done_wait = hisi_done_wait,
    .now_us = real_now_us,
    .sleep_us = real_sleep_us,
};

static bool sysfs_write(const char *path, const char *val) {
    int fd = open(path, O_WRONLY);
    if (fd < 0) return false;
    bool ok = write(fd, val, strlen(val)) == (ssize_t)strlen(val);
    close(fd);
    return ok;
}

// Exports a sysfs GPIO if no one has, and makes it an output driven low.
static bool gpio_out_low(int gpio) {
    char path[96], num[16];
    snprintf(path, sizeof path, MS_GPIO_ROOT "/gpio%d/value", gpio);
    if (access(path, F_OK) != 0) {
        snprintf(num, sizeof num, "%d", gpio);
        sysfs_write(MS_GPIO_ROOT "/export", num);
    }
    char dir[96];
    snprintf(dir, sizeof dir, MS_GPIO_ROOT "/gpio%d/direction", gpio);
    if (!sysfs_write(dir, "low")) {
        log_e("ms41908: cannot make GPIO %d an output: %s", gpio, strerror(errno));
        return false;
    }
    return true;
}

// VD_FZ as a sysfs GPIO, driven low between pulses.
static bool strobe_open(int gpio) {
    char path[96];
    if (!gpio_out_low(gpio)) return false;
    snprintf(path, sizeof path, MS_GPIO_ROOT "/gpio%d/value", gpio);
    strobe_fd = open(path, O_WRONLY);
    if (strobe_fd < 0) {
        log_e("ms41908: open %s: %s", path, strerror(errno));
        return false;
    }
    return true;
}

// How long the burst being issued turns, for a timed focus step; 0 for the cadence. Only the
// stepping thread reads or writes it.
static long s_timed_rot_us = 0;
// When the last timed burst has finished turning (s_io->now_us()), 0 when none is. It is
// started and not waited for, and counted as started: a burst written before it is done --
// an operator's move preempting the sweep, the rest pulse after it -- would cut it short and
// lose steps from the count. Only the stepping thread reads or writes it.
static long long s_timed_until_us = 0;

// A failed fall counts as a failed pulse too: the line stays high, and the next
// pulse then has no edge to start a burst with.
static bool gpio_strobe(void) {
    bool ok = write(strobe_fd, "1", 1) == 1;
    if (ok) {
        // A timed burst must not sleep: a sleep ends on a 10 ms tick, a quarter of a frame.
        // The two writes are tens of microseconds apart, which the chip takes as a pulse.
        if (s_timed_rot_us == 0) usleep(1000);
        ok = write(strobe_fd, "0", 1) == 1;
    }
    if (!ok) log_e("ms41908: VD_FZ: %s", strerror(errno));
    return ok;
}

// The chip out of reset: low for as long as the one vendor firmware known to drive the
// pin holds it, then high.
#define MS_RESET_MS 500
static bool reset_pulse(int gpio) {
    char path[96];
    if (!gpio_out_low(gpio)) return false;
    usleep(MS_RESET_MS * 1000);
    // By "direction" too: it sets the level of the pin, "value" goes through active_low.
    snprintf(path, sizeof path, MS_GPIO_ROOT "/gpio%d/direction", gpio);
    if (!sysfs_write(path, "high")) {
        log_e("ms41908: reset GPIO %d: %s", gpio, strerror(errno));
        return false;
    }
    usleep(10000);
    return true;
}

static void sysfs_close(void) {
    if (strobe_fd >= 0) { close(strobe_fd); strobe_fd = -1; }
    spidev_close();
}

static bool sysfs_open(const MsBoard *b) {
    if (b->strobe_gpio < 0) {
        log_e("ms41908: ptz.lensHisilicon is off and ptz.lensStrobeGpio names no GPIO for "
              "VD_FZ");
        return false;
    }
    if (!spidev_open(b)) return false;
    if ((b->reset_gpio >= 0 && !reset_pulse(b->reset_gpio)) || !strobe_open(b->strobe_gpio)) {
        sysfs_close();
        return false;
    }
    return true;
}

static bool sysfs_reset(const MsBoard *b) { return reset_pulse(b->reset_gpio); }

static const MsIo sysfs_io = {
    .open = sysfs_open,
    .close = sysfs_close,
    .xfer = spidev_xfer,
    .strobe = gpio_strobe,
    .now_us = real_now_us,
    .sleep_us = real_sleep_us,
    .reset = sysfs_reset,
};

void ms41908_set_io(const MsIo *io) { s_test_io = io; }

// ---- SPI register access (mirrors xmspi_write) -----------------------------

static bool spi_write(uint8_t addr, uint16_t val) {
    unsigned char tx[3] = {addr, val & 0xff, val >> 8}, rx[3] = {0};
    return s_io->xfer(tx, rx);
}
static uint16_t spi_read(uint8_t addr) {
    unsigned char tx[3] = {addr | 0x40, 0, 0}, rx[3] = {0};
    s_io->xfer(tx, rx);
    return rx[1] | (rx[2] << 8);
}

static bool init_reads_back(uint16_t want20, bool last) {
    uint16_t r21 = spi_read(0x21), r20 = spi_read(0x20);
    bool ok = r21 == 0x0087 && r20 == want20;
    if (ok || last)
        log_i("ms41908: init 0x21=%#06x %s 0x20=%#06x %s", r21, r21 == 0x0087 ? "OK" : "FAIL",
              r20, r20 == want20 ? "OK" : "FAIL");
    return ok;
}

// On an MS41929 (MsBoard.ircut) 0x20 and 0x0B take the values the vendor firmware of
// the one such board gives them: what those of the MS41908M do to the filter's output
// is not known.
static bool ms419_init(void) {
    bool w = true;
    uint16_t pwm = s_board.ircut ? 0x1E03 : 0x5C02;
    w &= spi_write(0x20, pwm); w &= spi_write(0x22, 0x0001); w &= spi_write(0x27, 0x0001);
    w &= spi_write(0x23, DUTY_MOVE); w &= spi_write(0x28, DUTY_MOVE);
    w &= spi_write(0x25, 0x0160); w &= spi_write(0x2A, 0x0160); /* zoom/focus PPS */
    w &= spi_write(0x0B, s_board.ircut ? 0x0000 : 0x8480); w &= spi_write(0x21, 0x0087);
    if (s_board.ircut) w &= spi_write(MS_REG_IRCUT, MS_IRCUT_OFF);
    if (!w) return false;
    if (init_reads_back(pwm, false)) return true;
    // Once more for a controller that receives only after it has sent.
    s_split_read = true;
    if (init_reads_back(pwm, true)) return true;
    if (!s_board.ircut) return false;
    // The vendor firmware of the MS41929 board never reads the chip, so its data line
    // back may not be there.
    log_w("ms41908: the chip does not answer reads; driving it blind");
    return true;
}

#define MS_IRCUT_RETRY_US 500000   // between attempts at a pulse the bus did not take
#define MS_IRCUT_OFF_TRIES 5        // rounds of off writes before the chip is reset

static bool ircut_off(void) {
    for (int i = 0; i < 3; i++)
        if (spi_write(MS_REG_IRCUT, MS_IRCUT_OFF)) return true;
    return false;
}

// The chip's reset puts the filter's output off without the bus. What follows is the
// chip as after open, or silent until the lens is opened again.
static bool ircut_off_by_reset(void) {
    if (!s_io->reset || s_board.reset_gpio < 0 || !s_io->reset(&s_board)) return false;
    log_w("ms41908: reset the chip to put the IR-cut filter's output off");
    return true;
}

// Nothing turns while the chip does not take its orders, so whoever waits for a move or
// for the end of homing is let go: a close waits for them first. Under s_mu.
static void give_up_moves_locked(void) {
    s_focus_dir = s_zoom_dir = 0;
    s_home_phase = 0;
    s_bounce = 0;
    s_req_abort = 1;
    s_req_moved = 0;
    s_req_kind = 0;
    pthread_cond_broadcast(&s_done);
}

static void chip_is_fresh(void);

// The filter's turn on the bus: an output that did not go off first, its coil is not
// made to be driven for longer; then a pulse asked for. The filter is latching, so a
// pulse the bus did not take is tried again until it does or the other one is asked for.
// Under s_mu, released around the bus; true when it was used.
static bool ircut_service_locked(void) {
    uint16_t drive = s_ircut;
    if (s_ircut_hot) {
        bool last = ++s_ircut_tries >= MS_IRCUT_OFF_TRIES;
        pthread_mutex_unlock(&s_mu);
        bool off = ircut_off();
        bool reset = !off && last && ircut_off_by_reset();
        if (!off && !reset) s_io->sleep_us(MS_IRCUT_MS * 1000);
        pthread_mutex_lock(&s_mu);
        if (off || last) s_ircut_tries = 0;
        if (last && !off && !reset) give_up_moves_locked();
        s_ircut_hot = !off && !reset;
        s_setup_owed = reset;
        return true;
    }
    if (s_setup_owed) {
        pthread_mutex_unlock(&s_mu);
        bool ok = ms419_init();
        if (!ok) s_io->sleep_us(MS_IRCUT_MS * 1000);
        pthread_mutex_lock(&s_mu);
        if (ok) chip_is_fresh();
        else give_up_moves_locked();
        s_setup_owed = !ok;
        return true;
    }
    if (!drive || real_now_us() < s_ircut_at) return false;
    bool again = s_ircut_at != 0;
    pthread_mutex_unlock(&s_mu);
    // A write that failed may have reached the chip all the same.
    bool ok = spi_write(MS_REG_IRCUT, drive);
    s_io->sleep_us(MS_IRCUT_MS * 1000);
    bool off = ircut_off();
    if (ok)
        log_i("ms41908: IR-cut filter %s", drive == ms_ircut_drive(true, s_board.ircut_inverted)
                                               ? "in (day)" : "out (night)");
    else if (!again)
        log_e("ms41908: the IR-cut filter's pulse did not reach the chip; trying again");
    pthread_mutex_lock(&s_mu);
    s_ircut_hot = !off;
    if (s_ircut == drive) {
        if (ok) s_ircut = 0;
        s_ircut_at = ok ? 0 : real_now_us() + MS_IRCUT_RETRY_US;
    }
    return true;
}

static long mono_us(void) {
    return (long)(s_io ? s_io->now_us() : real_now_us());
}

// The chip's channel for each axis (0 AB, 1 CD): zoom on AB, unless the lens is
// wired the other way round (s_swap).
static int axis_ch(int axis) { return (axis == MS_ZOOM) != s_swap ? 0 : 1; }
static uint8_t ch_reg(int ch) { return ch ? REG_FOCUS : REG_ZOOM; }

// One motor burst: write ctrl, clear the done ISR, pulse VD_FZ, then hold the
// burst to a FIXED MS_BURST_MS of wall time — wait for the done ISR up to the
// cadence, then sleep out the remainder. The done ISR does not fire on every
// board (the motor still steps), and an unbounded wait for it would make each
// burst take up to ~72 ms instead of the modelled cadence; af2 converts requested
// ms into focus travel with the mechanics derived from MS_BURST_MS, so a variable
// burst time would make its timed cold seek terminate a fraction of the way in and
// anchor a wrong end-stop. A constant cadence keeps steps proportional to time.
//
// VD_FZ starts a burst on BOTH channels, each by what its register last held. So the axis that
// is not moving is set to zero steps first: left alone, it repeated its last burst on every
// pulse. On the OpenIPC/firmware#2385 dome that drove the zoom to the tele end through a whole
// autofocus pass after a TELE press (and to the wide stop after WIDE), with the zoom count
// unchanged because nothing here knew; a zoom dragged focus the same way. Cached, so a run of
// bursts on one axis costs the extra write once.
static uint16_t s_ctrl_zoom = 0xFFFF, s_ctrl_focus = 0xFFFF;   // last written; 0xFFFF = unknown

static bool ctrl_write(uint8_t rgn, uint16_t ctrl) {
    uint16_t *last = rgn == REG_ZOOM ? &s_ctrl_zoom : &s_ctrl_focus;
    if (*last == ctrl) return true;
    if (!spi_write(rgn, ctrl)) { *last = 0xFFFF; return false; }
    *last = ctrl;
    return true;
}

// The step cycle each channel last got (0 = not known), written next to its ctrl register
// (0x25 beside 0x24, 0x2A beside 0x29) and cached like it.
static uint16_t s_intct_zoom = 0, s_intct_focus = 0;

static bool intct_write(uint8_t rgn, uint16_t intct) {
    uint16_t *last = rgn == REG_ZOOM ? &s_intct_zoom : &s_intct_focus;
    if (*last == intct) return true;
    if (!spi_write(rgn + 1, intct)) { *last = 0; return false; }
    *last = intct;
    return true;
}

// The coil duty each channel last got (0 = not known), cached like its ctrl.
static uint16_t s_duty_zoom = 0, s_duty_focus = 0;

static bool duty_write(uint8_t rgn, uint16_t duty) {
    uint16_t *last = rgn == REG_ZOOM ? &s_duty_zoom : &s_duty_focus;
    if (*last == duty) return true;
    if (!spi_write(rgn - 1, duty)) { *last = 0; return false; }
    *last = duty;
    return true;
}

// Whether both channels were last pulsed with no steps at DUTY_REST. Only the
// stepping thread, or ms_close once it has joined it, reads or writes it.
static bool s_resting = false;

// The chip's clock (see MS_ROT_US). init's 0x0087 in 0x21 puts "H during motor rotation"
// on the PLS pins, whose falling edge is the done interrupt, so a burst that sees it has
// timed its own rotation. The first few such timings settle the clock, the lowest of them
// kept: a timing only ever reads long (the VD pulse, the start-point waits, the 2 ms poll),
// and a clock read low gives rotations that end early, never ones the chip cancels.
#define OSCIN_SAMPLES 4
static unsigned s_oscin_hz = MS_OSCIN_MIN_HZ;
static unsigned s_oscin_low = 0;
static int s_oscin_seen = 0;

static void oscin_note(int intct, int psum, long rot_us) {
    if (s_oscin_seen >= OSCIN_SAMPLES) return;
    unsigned hz = ms_oscin_from_rotation(intct, psum, rot_us);
    if (!hz) return;
    if (!s_oscin_low || hz < s_oscin_low) s_oscin_low = hz;
    if (++s_oscin_seen < OSCIN_SAMPLES) return;
    s_oscin_hz = s_oscin_low;
    log_i("ms41908: the chip's clock measures %u.%03u MHz; each burst now turns for %d ms",
          s_oscin_hz / 1000000, s_oscin_hz / 1000 % 1000, MS_ROT_US / 1000);
}

// The focus motor drives FAR at half the rate it drives NEAR, as bursts of at most
// MS_FOCUS_FAR_BURST microsteps, each a whole cadence. At the full MS_STEP_BURST it lost steps
// FAR -- silently, so the count ran ahead of the lens. Measured on the HI3516D_N81820 dome
// (the OpenIPC/firmware#2385 model, x2.6): each 1520-microstep FAR drive left the count ~489
// ahead of the lens (the crest read at 380, then 870, 1358, 1847 after three round trips,
// every one), while at 20 the crest stayed at 384-385 through six 760-microstep round trips,
// and 10 held as well. NEAR lost nothing at full rate. The loss grows with the focus group's
// travel (homing's short FAR return to ~450 came back true), which is why a dome focused far
// out at wide restored its saved focus several microsteps off after a reboot: the passes that
// found it had driven FAR through the lossy range, and the count they saved was ahead.
#ifndef MS_FOCUS_FAR_BURST
#define MS_FOCUS_FAR_BURST 20
#endif
// The largest burst a move of this axis this way may take. Applied where a burst is sized, so
// each one is its own pass of the stepping loop -- counted when it lands, and with a stop or a
// reversal seen before the next.
static int burst_cap(bool is_focus, int dir) {
    int most = ms_burst_steps(s_board.units[is_focus ? MS_FOCUS : MS_ZOOM]);
    return is_focus && dir > 0 && MS_FOCUS_FAR_BURST < most ? MS_FOCUS_FAR_BURST : most;
}

// One burst of step[a] steps toward dir[a] on each axis a, both from the same VD_FZ
// pulse. A channel with no steps is written first, so a single-axis burst writes
// the chip in the order libxmaf does. The done wait follows the longer burst.
static bool move_burst(const int step[MS_AXES], const int dir[MS_AXES]) {
    if (s_timed_until_us) {
        long long left = s_timed_until_us - s_io->now_us();
        if (left > 0) s_io->sleep_us((long)left);
        s_timed_until_us = 0;
    }
    const long rot_us = s_timed_rot_us > 0 ? s_timed_rot_us : MS_ROT_US;
    // A timed burst returns as soon as it is started: its caller waits for the next frame, which
    // is longer than the rotation. Sleeping the rotation out here overran the frame, because a
    // sleep ends on a 10 ms tick, and every other burst then missed its frame.
    const long slot_us = s_timed_rot_us > 0 ? 0 : MS_BURST_MS * 1000L;
    int lead = -1, lead_psum = 0, lead_intct = 0;
    for (int a = 0; a < MS_AXES; a++) {
        uint8_t rgn = ch_reg(axis_ch(a));
        if (step[a] < 1 && (!duty_write(rgn, DUTY_REST) || !ctrl_write(rgn, CTRL_BASE)))
            return false;   // still enabled (holding), no steps
    }
    for (int a = 0; a < MS_AXES; a++) {
        if (step[a] < 1) continue;
        int units = s_board.units[a], n = step[a];
        if (n > MS_PSUM_MAX / units) n = MS_PSUM_MAX / units;
        int psum = units * n;
        bool bit = (dir[a] > 0) != s_board.reverse[a];
        uint16_t ctrl = (uint16_t)(psum | CTRL_BASE | (bit ? CTRL_DIR : 0));
        uint16_t intct = (uint16_t)ms_burst_intct(psum, s_oscin_hz, rot_us);
        uint8_t rgn = ch_reg(axis_ch(a));
        if (!duty_write(rgn, DUTY_MOVE)) return false;
        if (!intct_write(rgn, intct)) return false;
        if (!ctrl_write(rgn, ctrl)) return false;
        if (psum > lead_psum) { lead = a; lead_psum = psum; lead_intct = intct; }
    }
    if (lead < 0) return true;
    s_resting = false;
    int ch = axis_ch(lead);
    if (s_io->done_clear) s_io->done_clear(ch);
    long long t0 = s_io->now_us();
    bool pulsed = s_io->strobe();
    if (pulsed && s_timed_rot_us > 0) s_timed_until_us = t0 + rot_us;
    // The done wait is bounded by the cadence.
    if (pulsed && slot_us > 0 && s_io->done_wait && s_io->done_wait(ch, slot_us - 2000))
        oscin_note(lead_intct, lead_psum, (long)(s_io->now_us() - t0));
    // The cadence is kept after a failed pulse as well, so a held move on a GPIO that
    // keeps failing retries once a burst instead of spinning.
    long long budget = slot_us, spent = s_io->now_us() - t0;
    if (spent < budget) s_io->sleep_us((long)(budget - spent));
    return pulsed;
}

static bool move_axis(int axis, int dir, int step) {
    int n[MS_AXES] = {0}, d[MS_AXES] = {0};
    n[axis] = step;
    d[axis] = dir;
    return move_burst(n, d);
}

// What the chip holds after ms419_init: nothing of what the moves wrote before it.
static void chip_is_fresh(void) {
    s_ctrl_zoom = s_ctrl_focus = 0xFFFF;   // whatever the chip holds now is not known
    s_intct_zoom = s_intct_focus = 0;
    s_duty_zoom = s_duty_focus = DUTY_MOVE;   // as init left them
    s_resting = false;
}

// Both channels to no steps at DUTY_REST. The chip takes the new duty at a VD_FZ
// pulse, so a pulse with no steps follows. The lens stays held, with less current
// through its coils. Tried once per rest: a pulse that failed is not repeated.
static void rest_motors(void) {
    s_resting = true;
    int none[MS_AXES] = {0};
    if (!move_burst(none, none) || !s_io->strobe())
        log_w("ms41908: could not lower the coil current of the lens at rest");
}

// ---- the stepping thread: emulate continuous drive as micro-step bursts -----

// Whether the core was last told the zoom, or the focus, is moving
// (sdk_ptz_motion). Only the step thread reads or writes them. Reported from
// here rather than from the verbs: a zoom held at its soft stop stopped moving
// the picture long before its verb's deadline, and a focus request at its stop
// moves nothing at all. Focus is told too, on its own axis: it does not move
// the view, but a pass blurs and sharpens the whole picture, and the core holds
// motion detection back for it (OpenIPC/majestic#347).
static bool s_told_zoom = false;
static bool s_told_focus = false;

// Tell the core the zoom has stopped, if it was told it moved. Drops s_mu
// around the report, so a caller that gets true reads the state again.
static bool zoom_still_locked(void) {
    if (!s_told_zoom) return false;
    s_told_zoom = false;
    pthread_mutex_unlock(&s_mu);
    ptz_motion_report(0, 2, -1);
    pthread_mutex_lock(&s_mu);
    return true;
}

// The same for focus.
static bool focus_still_locked(void) {
    if (!s_told_focus) return false;
    s_told_focus = false;
    pthread_mutex_unlock(&s_mu);
    ptz_motion_report(0, PTZ_AXIS_FOCUS, -1);
    pthread_mutex_lock(&s_mu);
    return true;
}

// Tell the core focus is moving, just before a burst that moves it. Returns with s_mu dropped,
// as the burst wants it; the caller takes it again after the burst.
static void focus_burst_unlock(void) {
    bool begin = !s_told_focus;
    if (begin) s_told_focus = true;
    pthread_mutex_unlock(&s_mu);
    if (begin) ptz_motion_report(1, PTZ_AXIS_FOCUS, -1);
}

// ---- zoom-to-focus tracking (MsBoard.track_*), all under s_mu ----------------

// The way WIDE drives the zoom count: away from a tele home stop, toward a wide one.
static int zoom_wide_dir(void) { return s_lens.zoom_reversed ? -1 : +1; }

// A zoom-out has ended and nothing else moves: start the bounce. Under s_mu.
static bool bounce_start_locked(void) {
    if (s_bounce || !s_zoom_last_wide) return false;
    s_zoom_last_wide = false;
    if (s_board.zoom_out_overshoot <= 0 || !s_zoom_homed || s_home_phase || s_zoom_dir ||
        s_focus_dir)
        return false;
    s_bounce = 1;
    s_bounce_left = s_board.zoom_out_overshoot;
    s_bounce_taken = 0;
    s_zoom_dir = zoom_wide_dir();
    return true;
}

// A leg has run its count, or the wide leg met the wide end. Under s_mu.
static void bounce_next_locked(void) {
    if (s_bounce == 1 && s_bounce_taken > 0) {
        s_bounce = 2;
        s_bounce_left = s_bounce_taken;
        s_zoom_dir = -zoom_wide_dir();
    } else {
        // A zoom-out that ended at the wide end has nothing to come back to.
        s_bounce = 0;
        s_zoom_dir = 0;
    }
}

static bool track_on_locked(void) {
    return s_board.track_n > 0 && s_track_set && !s_home_phase && s_zoom_homed &&
           s_focus_homed;
}

// Where tracking puts focus for zoom position `zoom`, inside the span the clamp
// allows.
static int track_target_locked(int zoom) {
    int f = ms_track_focus(&s_board, zoom) + s_track_offset;
    int lo = s_board.stop_clear < s_lens.focus_max ? s_board.stop_clear : 0;
    return f < lo ? lo : f > s_lens.focus_max ? s_lens.focus_max : f;
}

// Focus was moved by something other than tracking, or zoom was placed without
// moving: keep focus where it now is against the curve.
static void track_note_locked(void) {
    if (s_board.track_n > 0 && s_zoom_homed && s_focus_homed && !s_home_phase) {
        s_track_offset = s_focus_pos - ms_track_focus(&s_board, s_zoom_pos);
        s_track_set = true;
        s_track_held = true;
    }
}

static bool track_pending_locked(void) {
    return track_on_locked() && !s_track_held &&
           track_target_locked(s_zoom_pos) != s_focus_pos;
}

// The focus burst toward the curve one zoom burst of `zstep` toward `zdir` asks
// for, ridden on the same pulse: its steps and way, 0 steps for none.
static int track_ride_locked(int zstep, int zdir, int *fdir) {
    *fdir = 0;
    if (!track_on_locked()) return 0;
    int left = track_target_locked(s_zoom_pos + zdir * zstep) - s_focus_pos;
    if (!left) return 0;
    *fdir = left > 0 ? 1 : -1;
    int cap = burst_cap(true, *fdir), n = left > 0 ? left : -left;
    return n < cap ? n : cap;
}

// One focus burst toward the curve, when focus is off it and nothing else moves.
// Drops s_mu for the burst; true when it did.
static bool track_burst_locked(void) {
    if (!track_pending_locked()) return false;
    int dir, n = track_ride_locked(0, 0, &dir);
    focus_burst_unlock();
    bool ok = move_axis(MS_FOCUS, dir, n);
    pthread_mutex_lock(&s_mu);
    if (!ok) {
        // The bus failed: stop chasing the curve until focus is moved again.
        s_track_set = false;
        return true;
    }
    s_focus_pos += dir * n;
    s_focus_last_dir = dir;
    s_moved_manual = true;
    return true;
}

// Where the axes stopped, once per stop, at info level: the one way an owner
// measuring a lens's travel (ptz.lensZoomSteps / lensFocusSteps) can read it off
// the camera. Only from a known origin. Under s_mu, on the stepping thread.
static void ms_log_positions(void) {
    // Only once an operator's move has stopped: an autofocus pass is dozens of
    // precise steps, and a line for each would fill the syslog ring.
    if (!s_moved_manual) return;
    s_moved_manual = false;
    int z = s_zoom_homed ? s_zoom_pos : -1, f = s_focus_homed ? s_focus_pos : -1;
    if (z == s_logged_zoom && f == s_logged_focus) return;
    s_logged_zoom = z;
    s_logged_focus = f;
    char zs[16], fs[16];
    if (z >= 0) snprintf(zs, sizeof zs, "%d", z); else snprintf(zs, sizeof zs, "unknown");
    if (f >= 0) snprintf(fs, sizeof fs, "%d", f); else snprintf(fs, sizeof fs, "unknown");
    log_i("ms41908: zoom at %s of %d, focus at %s of %d", zs, s_lens.zoom_max, fs,
          s_lens.focus_max);
}

// The chip steps only on the sensor's frame timing, so a move made before the sensor streams is
// counted and never happens. On the OpenIPC/firmware#2385 dome (32 MB, a reboot) the picture took
// ~40 s to come up and homing ran its whole ram-and-return inside that: the log said "homed ...
// focus at 1658" and the next autofocus started from 204, a lens nowhere near where the count
// put it. So nothing moves until the focus statistic reads: the ISP refuses it until it runs, and
// it reads 0 until frames come. Probed at most every 200 ms; once seen, kept for this open. A
// statistic that reads but stays 0 is let through after STREAM_GRACE_MS: a scene with nothing to
// measure (a cap on the lens, a dark night without IR) is streaming too, and must not hold the
// lens for good.
#define STREAM_GRACE_MS 30000L
static bool s_streaming = false;
static bool s_stream_told = false;
static long s_stream_read_at = -1;   // mono ms of the first statistic that read at all

// Where the lens stands, kept across restarts and reboots so that homing -- driving each
// axis into its stop, which clicks every time, and which the lab dome's microphone heard
// do so on every start -- runs only when the position is genuinely unknown. The
// steppers hold position unpowered, so a record made at rest is where the lens still
// is. It is marked "moving" before the first burst of a move and "rest" a second after
// the last, so a majestic killed, or a camera unplugged, mid-move leaves a record that
// says it cannot be trusted, and the next start homes. Only with ptz.lensHome: a lens
// that does not home never had a position to keep.
#ifndef MS_LENS_STATE
#define MS_LENS_STATE "/etc/majestic-af.lens"
#endif
#define LENS_REST_MS 1000
static bool s_state_rest = false;     // the record on disk says rest, at these positions
static bool s_state_broken = false;   // a write failed: told once, not retried
static int s_state_zoom = -1, s_state_focus = -1;

static bool lens_state_write(int zoom, int focus, bool rest) {
    char line[96], tmp[sizeof MS_LENS_STATE + 8];
    ms_lens_state_format(line, sizeof line, zoom, focus, &s_lens, &s_board, s_swap, rest);
    snprintf(tmp, sizeof tmp, "%s.tmp", MS_LENS_STATE);
    FILE *f = fopen(tmp, "w");
    bool ok = f && fputs(line, f) >= 0;
    if (f && fclose(f) != 0) ok = false;
    ok = ok && rename(tmp, MS_LENS_STATE) == 0;   // whole or not at all
    if (!ok) {
        unlink(tmp);
        log_w("ms41908: cannot write %s; the lens will home on every start", MS_LENS_STATE);
    }
    return ok;
}

static bool lens_state_read(int *zoom, int *focus) {
    char line[96] = "";
    FILE *f = fopen(MS_LENS_STATE, "r");
    if (!f) return false;
    bool got = fgets(line, sizeof line, f) != NULL;
    fclose(f);
    return got && ms_lens_state_parse(line, &s_lens, &s_board, s_swap, zoom, focus);
}

// The record's half of a move starting: "moving", once per run of bursts. Called with
// s_mu held; drops it for the write and returns true when it did, so the caller looks
// at the state again.
static bool lens_state_moving_locked(void) {
    if (!s_lens_home || s_state_broken || !s_state_rest) return false;
    int z = s_zoom_pos, f = s_focus_pos;
    s_state_rest = false;
    pthread_mutex_unlock(&s_mu);
    bool ok = lens_state_write(z, f, false);
    pthread_mutex_lock(&s_mu);
    if (!ok) s_state_broken = true;
    return true;
}

// And at rest: the positions, once both axes have an origin and nothing has moved for
// LENS_REST_MS. Called with s_mu held, idle; waits for the quiet itself.
static void lens_state_rest_locked(void) {
    if (!s_lens_home || s_state_broken || s_home_phase || !s_zoom_homed || !s_focus_homed)
        return;
    if (s_state_rest && s_state_zoom == s_zoom_pos && s_state_focus == s_focus_pos) return;
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += LENS_REST_MS / 1000;
    if (pthread_cond_timedwait(&s_cv, &s_mu, &ts) != ETIMEDOUT) return;   // work came
    if (s_focus_dir || s_zoom_dir || s_req_kind || !s_run) return;
    int z = s_zoom_pos, f = s_focus_pos;
    pthread_mutex_unlock(&s_mu);
    bool ok = lens_state_write(z, f, true);
    pthread_mutex_lock(&s_mu);
    if (!ok) { s_state_broken = true; return; }
    s_state_rest = true;
    s_state_zoom = z;
    s_state_focus = f;
}

// Where phase 4 takes focus: the target, or -- for a target reached moving NEAR --
// MS_FOCUS_OVERSHOOT past it, for phase 5 to come back onto it moving NEAR.
static int focus_leg_target(void) {
    if (s_focus_target_dir >= 0) return s_focus_target;
    int t = s_focus_target + MS_FOCUS_OVERSHOOT;
    return t > s_lens.focus_max ? s_lens.focus_max : t;
}

// How far this axis's toward-0 sweep runs before it is taken as on its stop. The
// seek at open (phases 1 and 2) knows where the last run left the axis -- the
// target it goes back to afterwards -- and stops a margin past that instead of
// holding a lens that was already near its stop against it for most of a travel
// (OpenIPC/firmware#2385). Any other sweep, with no figure, runs the full travel.
static int home_seek_locked(bool is_zoom) {
    if (is_zoom)
        return ms_home_seek(s_home_phase == 1 ? s_zoom_target : -1, s_lens.zoom_max);
    return ms_home_seek(s_home_phase == 2 ? s_focus_target : -1, s_lens.focus_max);
}

static bool streaming_locked(void) {
    if (s_streaming) return true;
    pthread_mutex_unlock(&s_mu);
    unsigned fv = 0;
    bool read = sdk_get_focus_value(&fv);
    long now = mono_us() / 1000;
    pthread_mutex_lock(&s_mu);
    if (read && s_stream_read_at < 0) s_stream_read_at = now;
    bool live = read && (fv > 0 || now - s_stream_read_at >= STREAM_GRACE_MS);
    if (live) {
        s_streaming = true;
        if (s_stream_told) log_i("ms41908: the sensor is streaming, the lens moves now");
        return true;
    }
    if (!s_stream_told) {
        s_stream_told = true;
        log_i("ms41908: waiting for the sensor to stream before moving the lens");
    }
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += 200 * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
    pthread_cond_timedwait(&s_cv, &s_mu, &ts);
    return false;
}

static void *step_thread(void *arg) {
    (void)arg;
    pthread_mutex_lock(&s_mu);
    while (s_run) {
        if (ircut_service_locked()) continue;
        // Before anything else can report the zoom still, so the zoom-out and its bounce
        // are one move to the core.
        if (!s_zoom_dir && !s_focus_dir && bounce_start_locked()) continue;
        // Any move waits for the stream (streaming_locked) -- except a precise request already
        // aborted, which only has to be answered, so a caller blocked on it is let go.
        bool work = s_req_kind != 0 || s_focus_dir != 0 || s_zoom_dir != 0 ||
                    track_pending_locked();
        if (work && !(s_req_kind != 0 && s_req_abort) && !streaming_locked()) continue;
        if (work && lens_state_moving_locked()) continue;
        // A synchronous precise-move / home request (af3's focus search) takes priority and runs
        // right here on this thread, so the bus stays single-owner and emit() never blocks. s_mu
        // is released around each SPI burst; abort (set by any emit) stops it between bursts.
        // A pass's step waits for a bounce, which ends within a few bursts: the pass
        // measures the zoom where it comes to rest.
        if (s_req_kind != 0 && !s_bounce) {
            if (zoom_still_locked()) continue;
            int kind = s_req_kind, dir = s_req_dir, want = s_req_n, moved = 0;
            long timed = kind == 1 ? s_req_rot_us : 0;
            // Do NOT clear s_req_abort here: the submitter (ms_focus_step/home) already cleared it,
            // and a stop/manual that raced in AFTER that, but before we picked the request up, has
            // set it again to preempt us -- clearing it here would drop that preemption. The loop
            // also yields the moment a manual command has ARMED a direction (s_focus_dir/s_zoom_dir),
            // so a manual that claimed the lens between the caller's gate check and this point wins.
            const int max = s_lens.focus_max;
            while (!s_req_abort && s_focus_dir == 0 && s_zoom_dir == 0 && s_run) {
                if (ircut_service_locked()) continue;
                int req, burst;
                if (kind == 2) {                         // HOME: ram to the near stop
                    if (s_focus_homed) break;
                    dir = -1; req = burst = burst_cap(true, -1);
                } else {                                 // STEP: n microsteps, clamped when homed
                    req = want - moved;
                    if (req <= 0) break;
                    if (req > burst_cap(true, dir)) req = burst_cap(true, dir);
                    burst = !s_focus_homed ? ms_unhomed_step(dir, req)
                                           : ms_clamp_span(s_focus_pos, dir, req,
                                                           s_board.stop_clear, max);
                    if (burst == 0) break;               // at the soft stop this way
                }
                focus_burst_unlock();
                s_timed_rot_us = timed;
                bool ok = move_axis(MS_FOCUS, dir, burst);
                s_timed_rot_us = 0;
                if (ok) s_focus_last_dir = dir > 0 ? 1 : -1;
                pthread_mutex_lock(&s_mu);
                if (!ok) break;
                if (s_focus_homed) {
                    s_focus_pos += dir * burst;
                } else if (dir < 0) {
                    s_focus_run += burst;
                    if (s_focus_run >= max) { s_focus_homed = true; s_focus_pos = 0; s_focus_run = 0; }
                }
                track_note_locked();
                moved += burst;
                if (kind == 1 && burst < req) break;     // clamp gave less than asked → hit the stop
            }
            s_req_moved = moved;
            s_req_kind = 0;
            pthread_cond_broadcast(&s_done);
            continue;
        }
        int fdir = s_focus_dir, zdir = s_zoom_dir;
        if (fdir == 0 && zdir == 0) {
            if (zoom_still_locked()) continue;
            if (track_burst_locked()) continue;
            if (focus_still_locked()) continue;
            ms_log_positions();
            if (!s_resting) {
                // A lens still for REST_AFTER_MS is at rest, which includes the wait
                // between the measured steps of an autofocus pass. The outputs stay
                // enabled at DUTY_REST, so the position holds.
                struct timespec ts;
                clock_gettime(CLOCK_REALTIME, &ts);
                ts.tv_nsec += REST_AFTER_MS * 1000000L;
                if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
                if (pthread_cond_timedwait(&s_cv, &s_mu, &ts) != ETIMEDOUT) continue;
                if (s_focus_dir || s_zoom_dir || s_req_kind || !s_run) continue;
                pthread_mutex_unlock(&s_mu);
                rest_motors();
                pthread_mutex_lock(&s_mu);
                continue;
            }
            if (s_lens_home && !s_state_broken && !s_home_phase && s_zoom_homed &&
                s_focus_homed && !(s_state_rest && s_state_zoom == s_zoom_pos &&
                                   s_state_focus == s_focus_pos)) {
                lens_state_rest_locked();
                continue;
            }
            if (s_ircut) {   // a pulse to try again
                struct timespec ts;
                clock_gettime(CLOCK_REALTIME, &ts);
                ts.tv_nsec += 100000000L;
                if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
                pthread_cond_timedwait(&s_cv, &s_mu, &ts);
                continue;
            }
            pthread_cond_wait(&s_cv, &s_mu);
            continue;
        }
        // Focus takes priority; emit() only ever leaves one axis armed anyway.
        bool is_zoom = (fdir == 0);
        int dir = is_zoom ? zdir : fdir;
        int *pos = is_zoom ? &s_zoom_pos : &s_focus_pos;
        bool *homed = is_zoom ? &s_zoom_homed : &s_focus_homed;
        int *run = is_zoom ? &s_zoom_run : &s_focus_run;
        int max = is_zoom ? s_lens.zoom_max : s_lens.focus_max;

        // Unhomed, the software position is not a physical reference: the toward-0
        // soft limit must not block the seek that homes the axis, and nothing at
        // all bounds the other way -- a count from wherever the lens sat at load
        // let FAR run on into the far stop -- so an unhomed axis moves toward its
        // home stop only. Homed, the clamp applies both ways from a known 0.
        int step = !*homed ? ms_unhomed_step(dir, burst_cap(!is_zoom, dir))
                           : ms_clamp_span(*pos, dir, burst_cap(!is_zoom, dir),
                                           s_board.stop_clear, max);
        if ((is_zoom && s_home_phase == 3) || (!is_zoom && (s_home_phase == 4 || s_home_phase == 5))) {
            // Back to where the last run left it, whichever way that now is (a seed
            // that arrives during this leg moves the target). Phase 4 stops short of
            // a NEAR-side target's overshoot point; phase 5 finishes on it.
            int target = is_zoom ? s_zoom_target : s_home_phase == 4 ? focus_leg_target()
                                                                     : s_focus_target;
            int left = dir > 0 ? target - *pos : *pos - target;
            if (left < step) step = left > 0 ? left : 0;
        }
        if (is_zoom && s_bounce) {
            if (step > s_bounce_left) step = s_bounce_left;
            if (step == 0) {
                bounce_next_locked();
                continue;
            }
        }
        if (step == 0 && s_home_phase && *homed) {
            // A homing phase has reached its stop (or its target): the next one.
            if (s_home_phase == 1) {
                s_zoom_dir = 0;
                s_focus_dir = -1;
                s_home_phase = 2;
            } else if (s_home_phase == 2 && s_zoom_target > 0) {
                s_focus_dir = 0;
                s_zoom_dir = +1;
                s_home_phase = 3;
            } else if (s_home_phase <= 3 && s_focus_target > 0) {
                s_zoom_dir = 0;
                s_focus_dir = +1;   // focus is at its near stop (0): the target is FAR of it
                s_home_phase = 4;
            } else if (s_home_phase == 4 && s_focus_target_dir < 0 && s_focus_pos > s_focus_target) {
                s_focus_dir = -1;   // overshot: come back onto it the way it was reached
                s_home_phase = 5;
            } else {
                s_zoom_dir = s_focus_dir = 0;
                s_home_phase = 0;
            }
            if (!s_home_phase) {
                // Tracking keeps a focus that homing took back to; with none to take
                // it back to, it puts focus on the curve.
                if (s_focus_target >= 0) {
                    track_note_locked();
                } else {
                    s_track_offset = 0;
                    s_track_set = true;
                    s_track_held = false;
                }
                log_i("ms41908: homed, zoom at %d of %d, focus at %d of %d", s_zoom_pos,
                      s_lens.zoom_max, s_focus_pos, s_lens.focus_max);
                // Nothing was reported while homing (see below); now the zoom is
                // somewhere known, say where, and let an af3 caller that waited go.
                float hmag = ms_lens_zoom_mag(&s_lens, s_zoom_pos);
                pthread_cond_broadcast(&s_done);
                pthread_mutex_unlock(&s_mu);
                af_zoom_report(hmag);
                pthread_mutex_lock(&s_mu);
            }
            continue;
        }
        if (step == 0) {
            if (zoom_still_locked()) continue;
            // A zoom held at its stop lets focus catch up with the curve. A focus held at
            // its stop is the operator's: it stays where it is, and tracking counts from
            // there.
            if (is_zoom) {
                if (track_burst_locked()) continue;
            } else {
                track_note_locked();
            }
            if (focus_still_locked()) continue;
            // At the stop in the commanded direction (e.g. af2's cold near-stop
            // seek once focus is homed): idle without spinning, staying responsive
            // to a stop or a teardown. af2's timed seek still elapses and re-anchors.
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 10 * 1000000L;
            if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
            pthread_cond_timedwait(&s_cv, &s_mu, &ts);
            continue;
        }
        if (!is_zoom && zoom_still_locked()) continue;   // focus took over
        if (is_zoom && focus_still_locked()) continue;   // zoom took over
        if (is_zoom) {
            // Before the burst, so a verb that arrives during it has the last word.
            s_zoom_last_wide = dir == zoom_wide_dir();
            bool begin = !s_told_zoom;
            if (begin) s_told_zoom = true;
            pthread_mutex_unlock(&s_mu);
            if (begin) ptz_motion_report(1, 2, -1);   // just before the first burst
        } else {
            focus_burst_unlock();
        }
        bool ok;
        if (is_zoom) {
            // Focus moves on the same pulse, toward the tracking curve.
            int n[MS_AXES] = {step, 0}, d[MS_AXES] = {dir, 0};
            pthread_mutex_lock(&s_mu);
            n[MS_FOCUS] = track_ride_locked(step, dir, &d[MS_FOCUS]);
            pthread_mutex_unlock(&s_mu);
            ok = move_burst(n, d);
            if (ok && n[MS_FOCUS]) {
                pthread_mutex_lock(&s_mu);
                s_focus_pos += d[MS_FOCUS] * n[MS_FOCUS];
                s_focus_last_dir = d[MS_FOCUS];
                pthread_mutex_unlock(&s_mu);
            }
        } else {
            ok = move_axis(MS_FOCUS, dir, step);
        }
        if (ok && !is_zoom) s_focus_last_dir = dir > 0 ? 1 : -1;
        float mag = 0.0f;
        bool report = false;
        pthread_mutex_lock(&s_mu);
        if (ok) {
            // Only this thread writes these, so the values are still current.
            if (is_zoom && s_bounce) {
                s_bounce_left -= step;
                if (s_bounce == 1) s_bounce_taken += step;
            }
            if (*homed) {
                *pos += dir * step;   // ms_clamp_span kept it inside [0, max]
                if (is_zoom) s_track_held = false;
            } else if (dir < 0) {
                *run += step;
                if (*run >= home_seek_locked(is_zoom)) {   // reached the stop
                    *homed = true; *pos = 0; *run = 0;
                }
            }
            if (!is_zoom) track_note_locked();
            // Only from a verified origin, and not while homing: the engine reads the
            // saved magnification after the lens opens to set where homing returns to,
            // and a report from the home stop would overwrite it first.
            if (is_zoom && s_zoom_homed && s_home_phase == 0) {
                mag = ms_lens_zoom_mag(&s_lens, s_zoom_pos);
                report = true;
            }
            if (s_home_phase == 0) s_moved_manual = true;
        } else if (is_zoom && s_bounce) {
            // Nobody holds a bounce, so no stop or deadline comes to end it, and an af3
            // pass waits for it. On a bus or strobe that keeps failing it would retry
            // for ever.
            s_bounce = 0;
            s_zoom_dir = 0;
            s_zoom_last_wide = false;
        }
        pthread_mutex_unlock(&s_mu);
        if (report) {
            af_zoom_report(mag);   // never holds s_mu — af_zoom_report takes its own
        }
        pthread_mutex_lock(&s_mu);
    }
    bool was_zooming = s_told_zoom, was_focusing = s_told_focus;
    s_told_zoom = false;
    s_told_focus = false;
    pthread_mutex_unlock(&s_mu);
    if (was_zooming) ptz_motion_report(0, 2, -1);   // shut down mid-zoom
    if (was_focusing) ptz_motion_report(0, PTZ_AXIS_FOCUS, -1);
    return NULL;
}

// ---- vtable ops ------------------------------------------------------------

// The lens, from ptz.lens*.
static void ms_lens_from_config(void) {
    MsLens l = MS_LENS_DEFAULT;
    l.zoom_max = setting_int(&SET_LENS_ZOOM_STEPS);
    l.focus_max = setting_int(&SET_LENS_FOCUS_STEPS);
    l.mag_max = setting_number(&SET_LENS_ZOOM_MAX);
    // 1x is no zoom at all, and the curve from MS_MAG_MIN to it would divide by nothing.
    if (!(l.mag_max > MS_MAG_MIN)) {
        log_w("ms41908: ptz.%s=%.2f is no zoom; using %d", SET_LENS_ZOOM_MAX.key,
              (double)l.mag_max, SET_LENS_ZOOM_MAX.def);
        l.mag_max = (float)SET_LENS_ZOOM_MAX.def;
    }
    l.zoom_reversed = setting_bool(&SET_LENS_ZOOM_REVERSED);
    l.focus_reversed = setting_bool(&SET_LENS_FOCUS_REVERSED);
    s_lens = l;
    s_swap = setting_bool(&SET_LENS_SWAP);
    s_lens_home = setting_bool(&SET_LENS_HOME);
    // af3 sizes its search from the focus travel: the vtable carries this lens's. Not the
    // backlash, though: gear slack is the gear's, a fixed number of steps whatever the travel, and
    // scaling it with a longer lensFocusSteps made af3 overshoot the crest by that much more.
    act_ms41908.focus_steps = l.focus_max;
    int most = ms_burst_steps(s_board.units[MS_FOCUS]);
    act_ms41908.focus_step_timed_max = most < MS_FOCUS_FAR_BURST ? most : MS_FOCUS_FAR_BURST;
    int backlash = setting_int(&SET_LENS_FOCUS_BACKLASH);
    act_ms41908.focus_backlash_steps = backlash > 0 ? backlash : MS_FOCUS_BACKLASH;
    act_ms41908.focus_sweep_lag_x100 = setting_int(&SET_LENS_SWEEP_LAG);
    act_ms41908.own_focus = !s_board.autofocus;
    act_ms41908.ircut_follows_night = act_ms41908.ircut_one_shot = s_board.ircut;
}

void ms_board_read(MsBoard *b) {
    ms_board_defaults(b);
    const char *dev = setting_string(&SET_LENS_SPIDEV);
    size_t n = strlen(dev);
    if (n < 2 || n >= sizeof b->spidev || dev[0] != '/')
        log_w("ms41908: ptz.%s='%s' is not an absolute path; using %s", SET_LENS_SPIDEV.key, dev,
              b->spidev);
    else
        snprintf(b->spidev, sizeof b->spidev, "%s", dev);
    b->spi_mode = setting_int(&SET_LENS_SPI_MODE);
    b->spi_hz = setting_int(&SET_LENS_SPI_HZ);
    b->hisilicon = setting_bool(&SET_LENS_HISILICON);
    b->strobe_gpio = setting_int(&SET_LENS_STROBE_GPIO);
    b->reset_gpio = setting_int(&SET_LENS_RESET_GPIO);
    b->ircut = setting_bool(&SET_LENS_IRCUT);
    b->ircut_inverted = setting_bool(&SET_LENS_IRCUT_INVERTED);
    b->units[MS_ZOOM] = setting_int(&SET_LENS_ZOOM_UNITS);
    b->units[MS_FOCUS] = setting_int(&SET_LENS_FOCUS_UNITS);
    b->reverse[MS_ZOOM] = setting_bool(&SET_LENS_ZOOM_INVERTED);
    b->reverse[MS_FOCUS] = setting_bool(&SET_LENS_FOCUS_INVERTED);
    b->stop_clear = setting_int(&SET_LENS_STOP_CLEAR);
    b->wait_stream = setting_bool(&SET_LENS_WAIT_STREAM);
    b->autofocus = setting_bool(&SET_LENS_AUTOFOCUS);
    b->zoom_out_overshoot = setting_int(&SET_LENS_ZOOM_OVERSHOOT);
    const char *track = setting_string(&SET_LENS_TRACK);
    if (*track && !ms_board_track(b, track))
        log_w("ms41908: ptz.%s='%s' is not a table of zoom:focus, zoom ascending; no tracking",
              SET_LENS_TRACK.key, track);
}

// Reports of the zoom a lens holds from its own record (at open, and in answer to
// the engine's restored figure), one at a time and in order: each is taken under
// s_mu and made outside it, as the step thread reports, and without this an
// answer taken before a close could land after a newer open's report.
static pthread_mutex_t s_report_mu = PTHREAD_MUTEX_INITIALIZER;

// Says the zoom of a lens at rest from its own record; false when the lens holds no
// such position (closed, homing, or no record taken). The record supersedes any
// figure an earlier seed left for an open to home back to: it goes.
static bool report_rest_zoom(void) {
    pthread_mutex_lock(&s_report_mu);
    pthread_mutex_lock(&s_mu);
    const bool rest = s_run && s_state_rest && !s_home_phase;
    const float mag = rest ? ms_lens_zoom_mag(&s_lens, s_zoom_pos) : -1.0f;
    if (rest) s_zoom_seed_mag = -1.0f;
    pthread_mutex_unlock(&s_mu);
    if (rest) af_zoom_report(mag);
    pthread_mutex_unlock(&s_report_mu);
    return rest;
}

static bool ms_open(void) {
    pthread_mutex_lock(&s_mu);
    if (s_io) {
        pthread_mutex_unlock(&s_mu);
        return true;
    }
    ms_board_read(&s_board);
    const MsIo *io = s_test_io ? s_test_io : s_board.hisilicon ? &hisi_io : &sysfs_io;
    if (!io->open(&s_board)) {
        pthread_mutex_unlock(&s_mu);
        return false;
    }
    s_io = io;
    if (!ms419_init()) {
        // The chip is not answering on the SPI bus (pinmux/wiring, not a missing
        // stream — register reads need no VD). Report no motor and let motion.c
        // retry; a stepping thread that could never move is worse than none.
        s_io->close();
        s_io = NULL;
        pthread_mutex_unlock(&s_mu);
        return false;
    }
    ms_lens_from_config();
    s_focus_dir = s_zoom_dir = 0;
    s_ircut = 0;
    s_ircut_at = 0;
    s_ircut_hot = false;
    s_ircut_tries = 0;
    s_setup_owed = false;
    s_timed_until_us = 0;
    s_focus_pos = s_zoom_pos = 0;
    s_focus_last_dir = 0;
    s_focus_run = s_zoom_run = 0;
    s_focus_homed = s_zoom_homed = false;   // no absolute reference until a home seek
    s_logged_zoom = s_logged_focus = -1;
    s_home_phase = 0;
    s_unhomed_told = false;
    s_zoom_target = -1;
    s_focus_target = -1;
    s_focus_target_dir = 0;
    // A restored magnification re-anchors zoom without a physical seek: the lens
    // did not move while the transport was down. Focus has no such restore here --
    // af2 re-homes it -- so only zoom is seeded.
    chip_is_fresh();
    s_streaming = false;   // a restarted majestic brings the sensor up again
    s_stream_told = false;
    s_stream_read_at = -1;
    s_track_offset = 0;
    s_track_set = false;
    s_track_held = false;
    s_bounce = 0;
    s_zoom_last_wide = false;
    if (!s_board.wait_stream) s_streaming = true;   // the lens steps without the sensor
    int rec_zoom = -1, rec_focus = -1;
    s_state_broken = false;
    s_state_rest = false;
    if (s_lens_home && lens_state_read(&rec_zoom, &rec_focus)) {
        // The lens has not moved since it was left at rest: no stop to find.
        s_zoom_pos = rec_zoom;
        s_focus_pos = rec_focus;
        s_zoom_homed = s_focus_homed = true;
        s_state_rest = true;
        s_state_zoom = rec_zoom;
        s_state_focus = rec_focus;
        track_note_locked();
        log_i("ms41908: the lens is where the last run left it at rest (zoom %d, focus %d); "
              "no homing", rec_zoom, rec_focus);
    } else if (s_lens_home) {
        // Ram both axes into their home stops before trusting any position, then
        // take the zoom back to where the last run left it. The seed below is then
        // only a target, not an origin: a lens that slipped since, or was never
        // where the saved figure said, comes out right either way.
        if (s_zoom_seed_mag >= MS_MAG_MIN)
            s_zoom_target = ms_lens_zoom_pos_for_mag(&s_lens, s_zoom_seed_mag);
        if (s_focus_seed >= 0 && s_focus_seed <= s_lens.focus_max) {
            s_focus_target = (int)s_focus_seed;
            s_focus_target_dir = s_focus_seed_dir;
        }
        s_zoom_dir = -1;
        s_home_phase = 1;
        log_i("ms41908: homing the lens (zoom %d, focus %d steps)", s_lens.zoom_max,
              s_lens.focus_max);
    } else if (s_zoom_seed_mag >= MS_MAG_MIN) {
        s_zoom_pos = ms_lens_zoom_pos_for_mag(&s_lens, s_zoom_seed_mag);
        s_zoom_homed = true;
    }
    s_run = 1;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 0x10000);
    int rc = pthread_create(&s_thread, &attr, step_thread, NULL);
    pthread_attr_destroy(&attr);
    if (rc) {
        // No stepping thread means no motion; give the transport back so a later
        // retry does not take the already-open fast path and inherit a dead lens.
        log_e("ms41908: cannot start the stepping thread: %s", strerror(rc));
        s_run = 0;
        s_io->close();
        s_io = NULL;
        pthread_mutex_unlock(&s_mu);
        return false;
    }
    s_thread_valid = true;   // JOINABLE: ms_close joins before dlclose
    pthread_mutex_unlock(&s_mu);
    // A lens that took its position from its own record knows its zoom now, and says
    // so: the engine's figure is from its own file, written on another schedule, and
    // went on standing for the lens's until the next zoom (x1.4 reported at the wide
    // stop).
    report_rest_zoom();
    return true;
}

static bool ms_emit(enum PtzVerb v, int speed) {
    (void)speed;   // the MS41908M runs zoom/focus at its own rate
    bool is_zoom;
    int dir;
    pthread_mutex_lock(&s_mu);
    if (v == PTZ_DAY || v == PTZ_NIGHT) {
        // The filter's output is its own: no motor is stopped for it, and it does not
        // wait for homing or for the sensor.
        bool ok = s_run && s_board.ircut;
        if (ok) {
            s_ircut = ms_ircut_drive(v == PTZ_DAY, s_board.ircut_inverted);
            s_ircut_at = 0;
            pthread_cond_signal(&s_cv);
        }
        pthread_mutex_unlock(&s_mu);
        return ok;
    }
    if (s_home_phase) {
        // Homing: a stop is not the operator's to give this lens -- on a dome it is
        // the end of a pan, sent to both motors -- and stopping the seek would leave
        // the zoom with no origin for the rest of the run. A move waits until homing
        // is done: answered "unavailable", for the seconds it takes.
        pthread_mutex_unlock(&s_mu);
        return v == PTZ_STOP;
    }
    if (s_bounce) {
        // Any verb, a stop included, ends a bounce where it is. The count stays
        // true; only the slack it was taking up is left as it was.
        s_bounce = 0;
        s_zoom_dir = 0;
        s_zoom_last_wide = false;
    }
    if (v != PTZ_STOP && v != PTZ_WIDE) {
        // A zoom-out followed by a focus or tele move is not bounced: the focus is
        // the operator's to set from there, and a tele move ends approached from wide.
        s_zoom_last_wide = false;
    }
    if (v == PTZ_STOP) {
        s_req_abort = 1;   // a manual/zoom command preempts any precise af3 move in flight
        s_focus_dir = 0;
        s_zoom_dir = 0;
    } else if (ms_lens_verb_axis(&s_lens, v, &is_zoom, &dir)) {
        if (!ms_unhomed_step(dir, 1) && !(is_zoom ? s_zoom_homed : s_focus_homed)) {
            // Away from the home stop on an axis with no origin: nothing bounds the
            // travel that way, so it is refused until a seek toward the stop (or
            // ptz.lensHome) has found one. Before the preempt below, so a refused
            // move leaves whatever is running alone.
            bool tell = !s_unhomed_told;
            s_unhomed_told = true;   // a held button repeats: once per open
            pthread_mutex_unlock(&s_mu);
            if (tell)
                log_w("ms41908: %s has no origin yet, so it moves toward its home stop only",
                      is_zoom ? "zoom" : "focus");
            return false;
        }
        s_req_abort = 1;
        // One axis at a time: arm this one, disarm the other.
        if (is_zoom) { s_zoom_dir = dir; s_focus_dir = 0; }
        else { s_focus_dir = dir; s_zoom_dir = 0; }
    } else {
        s_req_abort = 1;
        pthread_mutex_unlock(&s_mu);
        return false;   // a verb this lens does not carry
    }
    pthread_cond_signal(&s_cv);   // wake the stepping thread; never blocks
    pthread_mutex_unlock(&s_mu);
    return true;
}

// What ms_emit() would refuse for a move, asked before the move cancels autofocus
// (Actuator.admits): anything while homing, and an away move on an axis with no origin.
static bool ms_admits(enum PtzVerb v) {
    bool is_zoom;
    int dir;
    if (v == PTZ_STOP || v == PTZ_DAY || v == PTZ_NIGHT) return true;
    pthread_mutex_lock(&s_mu);
    bool ok = !s_home_phase;
    if (ok && ms_lens_verb_axis(&s_lens, v, &is_zoom, &dir))
        ok = ms_unhomed_step(dir, 1) || (is_zoom ? s_zoom_homed : s_focus_homed);
    pthread_mutex_unlock(&s_mu);
    return ok;
}

static bool ms_has(enum PtzVerb v) {
    if (v == PTZ_DAY || v == PTZ_NIGHT) return act_ms41908.ircut_follows_night;
    return v == PTZ_STOP || v == PTZ_NEAR || v == PTZ_FAR || v == PTZ_TELE || v == PTZ_WIDE;
}

static const char *ms_proto_name(void) { return "ms41908"; }
static bool ms_wake_noop(void) { return true; }   // no MCU handshake on a stepper
static int ms_fd(void) { return -1; }             // no UART: engine's reader stays off

// Seed the zoom origin from a restored magnification (see s_zoom_seed_mag and the
// seed_mag vtable note). Remembered so every open re-anchors, and applied at once
// when the thread is already running so a seed that arrives after open still takes.
static bool ms_seed_zoom(float mag) {
    if (mag < MS_MAG_MIN) return false;
    // The lens took its position from its own record, which it writes at every rest:
    // that, not the engine's figure, is where the zoom is. Answer with it.
    if (report_rest_zoom()) return true;
    pthread_mutex_lock(&s_mu);
    s_zoom_seed_mag = mag;
    if (s_run && s_lens_home) {
        // Homing finds the origin itself: a saved figure is only where to take the
        // zoom back to afterwards, and anchoring on it mid-seek would stop the ram
        // short of the stop it is looking for.
        if (s_home_phase == 1 || s_home_phase == 2) {
            s_zoom_target = ms_lens_zoom_pos_for_mag(&s_lens, mag);
        } else if (s_home_phase == 3) {
            s_zoom_target = ms_lens_zoom_pos_for_mag(&s_lens, mag);
            s_zoom_dir = s_zoom_target > s_zoom_pos ? +1 : s_zoom_target < s_zoom_pos ? -1 : 0;
            pthread_cond_signal(&s_cv);
        }
    } else if (s_run) {   // already open: re-anchor now; only this and the step thread write these
        s_zoom_pos = ms_lens_zoom_pos_for_mag(&s_lens, mag);
        s_zoom_homed = true;
        s_zoom_run = 0;
        track_note_locked();
    }
    pthread_mutex_unlock(&s_mu);
    return true;
}

// The focus position the engine restored for this boot (Actuator.seed_focus).
// Only a lens that homes at open has a use for it: homing leaves focus on its near
// stop, and this is where to take it afterwards. Without homing the backend never
// anchored focus on a saved figure, and does not start now.
static bool ms_seed_focus(long pos, int dir) {
    if (pos < 0) return false;
    pthread_mutex_lock(&s_mu);
    s_focus_seed = pos;   // for an open still to come (ms_open applies it)
    s_focus_seed_dir = dir < 0 ? -1 : dir > 0 ? 1 : 0;
    bool used = false;
    if (s_run && s_lens_home && pos <= s_lens.focus_max) {
        if (s_home_phase >= 1 && s_home_phase <= 3) {
            s_focus_target = (int)pos;
            s_focus_target_dir = s_focus_seed_dir;
            used = true;
        } else if (s_home_phase == 0 && s_focus_homed && s_focus_pos == pos) {
            used = true;   // already there: homing at open took it back (an earlier seed)
        } else if (s_home_phase == 4 || s_home_phase == 5 ||
                   (s_home_phase == 0 && s_focus_homed && s_focus_pos == 0 &&
                    s_focus_dir == 0 && s_zoom_dir == 0 && s_req_kind == 0)) {
            // Mid-return, or homing already over with focus still on the near stop it
            // left it at (nothing has moved it since): go there now, by phase 4's leg
            // (and phase 5's, for a target reached moving NEAR).
            s_focus_target = (int)pos;
            s_focus_target_dir = s_focus_seed_dir;
            int leg = focus_leg_target();
            s_focus_dir = leg > s_focus_pos ? +1 : leg < s_focus_pos ? -1 : 0;
            if (s_focus_dir) s_home_phase = 4;
            pthread_cond_signal(&s_cv);
            used = true;
        }
    }
    pthread_mutex_unlock(&s_mu);
    return used;
}

// Homing at every open (ptz.lensHome) makes focus positions boot-independent: each is
// a step count from a near stop this backend has just found again (Actuator.homes_focus).
static bool ms_homes_focus(void) {
    pthread_mutex_lock(&s_mu);
    bool h = s_run && s_lens_home;
    pthread_mutex_unlock(&s_mu);
    return h;
}

// --- af3's step-based focus interface (synchronous; runs on the stepping thread) ----------

// Move up to n focus microsteps in dir; returns the microsteps the dead reckoning advanced
// (less at a soft stop). Blocks the CALLER on s_done while the stepping thread does the SPI —
// emit() and motion.c never wait on this.
static int focus_step_request(int dir, int n, long rot_us);
static int ms_focus_step(int dir, int n) { return focus_step_request(dir, n, 0); }
static int ms_focus_expected(void) {
    pthread_mutex_lock(&s_mu);
    int f = s_zoom_homed ? ms_track_focus(&s_board, s_zoom_pos) : -1;
    pthread_mutex_unlock(&s_mu);
    return f;
}
static int ms_focus_step_timed(int dir, int n, long rot_us) {
    if (n > act_ms41908.focus_step_timed_max) n = act_ms41908.focus_step_timed_max;
    return focus_step_request(dir, n, rot_us);
}

static int focus_step_request(int dir, int n, long rot_us) {
    if (n <= 0) return 0;
    pthread_mutex_lock(&s_mu);
    while (s_home_phase && s_run) pthread_cond_wait(&s_done, &s_mu);   // homing first
    if (!s_io || !s_run) { pthread_mutex_unlock(&s_mu); return 0; }
    s_req_dir = dir < 0 ? -1 : 1;
    s_req_n = n;
    s_req_rot_us = rot_us;
    s_req_abort = 0;
    s_req_kind = 1;
    pthread_cond_signal(&s_cv);
    while (s_req_kind != 0 && s_run) pthread_cond_wait(&s_done, &s_mu);
    int moved = s_req_moved;
    pthread_mutex_unlock(&s_mu);
    return moved;
}

// Ram focus to the near stop and take it as 0 (no working PI on these units). One-time reference
// for a cold af3 pass; a no-op once homed. Blocks the caller until the axis is homed.
static bool ms_focus_home(void) {
    pthread_mutex_lock(&s_mu);
    while (s_home_phase && s_run) pthread_cond_wait(&s_done, &s_mu);   // homing first
    if (!s_io || !s_run) { pthread_mutex_unlock(&s_mu); return false; }
    if (!s_focus_homed) {
        s_req_abort = 0;
        s_req_kind = 2;
        pthread_cond_signal(&s_cv);
        while (s_req_kind != 0 && s_run) pthread_cond_wait(&s_done, &s_mu);
    }
    bool homed = s_focus_homed;
    pthread_mutex_unlock(&s_mu);
    return homed;
}

// Current dead-reckoned focus position in microsteps, or -1 if not homed (unknown origin).
static int ms_focus_position(void) {
    pthread_mutex_lock(&s_mu);
    int p = s_focus_homed ? s_focus_pos : -1;
    pthread_mutex_unlock(&s_mu);
    return p;
}

// The way the last focus burst went (Actuator.focus_last_dir).
static int ms_focus_last_dir(void) {
    pthread_mutex_lock(&s_mu);
    int d = s_focus_last_dir;
    pthread_mutex_unlock(&s_mu);
    return d;
}

static void ms_close(void) {
    pthread_mutex_lock(&s_mu);
    // Stopped here and now, so the positions are final -- unless homing was under way,
    // when they are not positions at all and the record stays as it is.
    bool record = s_run && s_lens_home && !s_state_broken && !s_home_phase && s_zoom_homed &&
                  s_focus_homed;
    s_focus_dir = s_zoom_dir = 0;
    s_run = 0;
    s_home_phase = 0;
    pthread_cond_signal(&s_cv);
    pthread_cond_broadcast(&s_done);   // an af3 caller waiting out homing goes too
    bool join = s_thread_valid;
    pthread_t t = s_thread;
    s_thread_valid = false;
    pthread_mutex_unlock(&s_mu);
    if (join) {
        pthread_join(t, NULL);   // no hardware access after this
    }
    pthread_mutex_lock(&s_mu);
    if (record && !(s_state_rest && s_state_zoom == s_zoom_pos && s_state_focus == s_focus_pos)) {
        if (lens_state_write(s_zoom_pos, s_focus_pos, true)) {
            s_state_rest = true;
            s_state_zoom = s_zoom_pos;
            s_state_focus = s_focus_pos;
        }
    }
    if (s_io) {
        if (s_ircut_hot && !ircut_off() && !ircut_off_by_reset())
            log_e("ms41908: the IR-cut filter's output may still be on");
        s_ircut_hot = false;
        // A close during a move leaves the coils at DUTY_MOVE with nothing to lower it.
        if (join && !s_resting) rest_motors();
        s_io->close();
        s_io = NULL;
    }
    pthread_mutex_unlock(&s_mu);
}

// Not const: focus_steps is this lens's, set at open
// (ms_lens_from_config) under motion.c's lock, which is where they are read.
Actuator act_ms41908 = {
    .name = "ms41908",
    .reports_motion = true,
    .proto_name = ms_proto_name,
    .open = ms_open,
    .close = ms_close,
    .emit = ms_emit,
    .has = ms_has,
    .admits = ms_admits,
    .wake_blob = ms_wake_noop,
    .wake = ms_wake_noop,
    .fd = ms_fd,
    .derives_mag = true,   // pushed from the stepping thread via af_zoom_report
    .seed_mag = ms_seed_zoom,   // restore the zoom origin without a physical seek
    .seed_focus = ms_seed_focus,   // with lensHome: where focus goes back to after homing
    .homes_focus = ms_homes_focus,   // with lensHome: a saved focus outlives a reboot
    .backlash_ms = MS_BACKLASH_MS,
    .zoom_settle_ms = 0,   // the SoC drives both steppers itself: nothing moves after a stop
    .zoom_late_ms = 0,
    // Step-based focus for af3. focus_steps > 0 selects af3 over af2. The backlash estimate is
    // the timed placeholder converted to steps (MS_BACKLASH_MS of the MS_TRAVEL_MS travel); it
    // only sizes af3's slack-priming move, and af3's landing is FV-guided, so a rough value is fine.
    .focus_steps = MS_FOCUS_MAX,
    .focus_backlash_steps = MS_FOCUS_BACKLASH,
    .focus_step = ms_focus_step,
    .focus_step_timed = ms_focus_step_timed,
    .focus_expected = ms_focus_expected,
    .focus_home = ms_focus_home,
    .focus_pos = ms_focus_position,
    .focus_last_dir = ms_focus_last_dir,
};
