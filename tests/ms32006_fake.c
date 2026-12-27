// See ms32006_fake.h.

#include "ms32006_fake.h"

#include <limits.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

#define XFER_US 250
#define LOG_MAX 65536
#define HOOKS 4

static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static unsigned char regs[16];
static long long now_us;
static bool clock_on, device_ok, is_open, in_reset, hot;
static int stuck = -1;   // the axis whose counts do not end
static unsigned char status_base;
static char device[64];
static int address;
static int fail_in;
static bool fail_running;
static int fail_arm_clears;
static int late_pct;

static struct {
    bool running;
    int dir_bit, count;
    long long start_us, end_us, step_us;
    int run;             // index in run_log, or -1 when the log is full
    unsigned char counter;
    long long last_end_us;
    int last_hz;
    int stall_hz;
    int head, stops;
    bool holding;
    bool queued;         // a GO given while a count ran: its registers, kept
    unsigned char next_arm, next_count, next_lo, next_hi;
} ax[MS6_AXES];

static FakeWrite write_log[LOG_MAX];
static int write_n;
static FakeRun run_log[LOG_MAX];
static int run_n;
static FakePulse pulse_log[64];
static int pulse_n;
static bool coil_both, coil_running, go_full, arm_running;

static struct {
    long long at_us;
    void (*fn)(void);
} hooks[HOOKS];

static void start_run(int a, unsigned char arm, unsigned char lo, unsigned char plo,
                      unsigned char phi, long long at_us);

static void end_run(int a) {
    if (!ax[a].running) {
        return;
    }
    ax[a].running = false;
    ax[a].counter = (unsigned char)(ax[a].count & 0xFF);
    ax[a].last_end_us = ax[a].end_us;
    regs[MS6_REG_CTRL] &= (unsigned char)~MS6_GO(a);
    bool stalled = ax[a].run >= 0 && run_log[ax[a].run].stalled;
    if (!stalled && !hot) {
        // Pan steps toward 0 with its direction bit set, tilt away from it.
        int sign = (a == MS6_PAN) == (ax[a].dir_bit != 0) ? -1 : 1;
        int to = ax[a].head + sign * ax[a].count;
        if (ax[a].stops > 0) {
            to = to < 0 ? 0 : to > ax[a].stops ? ax[a].stops : to;
        }
        ax[a].head = to;
    }
}

// Bring the model up to its clock. Under mu.
static void settle(void) {
    for (int a = 0; a < MS6_AXES; a++) {
        while (ax[a].running && a != stuck && now_us >= ax[a].end_us) {
            long long at = ax[a].end_us;
            end_run(a);
            if (ax[a].queued) {
                ax[a].queued = false;
                start_run(a, ax[a].next_arm, ax[a].next_count, ax[a].next_lo, ax[a].next_hi, at);
            }
        }
    }
}

// Move the clock, then run the hooks it passed with mu released: a hook calls
// back into the backend, which may come straight back here.
static void tick(long long us) {
    void (*due[HOOKS])(void);
    int n = 0;
    pthread_mutex_lock(&mu);
    now_us += us;
    settle();
    for (int i = 0; i < HOOKS; i++) {
        if (hooks[i].fn && now_us >= hooks[i].at_us) {
            due[n++] = hooks[i].fn;
            hooks[i].fn = NULL;
        }
    }
    pthread_mutex_unlock(&mu);
    for (int i = 0; i < n; i++) {
        due[i]();
    }
}

static bool any_running(void) { return ax[MS6_PAN].running || ax[MS6_TILT].running; }

static void start_run(int a, unsigned char arm, unsigned char lo, unsigned char plo,
                      unsigned char phi, long long at_us) {
    int count = ((arm & 0x0F) << 8) | lo;
    int period = ((phi & 0x3F) << 8) | plo;
    if (clock_on && count == 0) {
        ax[a].counter = 0;
    }
    if (!clock_on || !(arm & MS6_ARM) || count == 0) {
        return;   // the GO bit does not stay set
    }
    if (period == 0) {
        period = 1;
    }
    ax[a].running = true;
    ax[a].dir_bit = (arm & MS6_DIR) != 0;
    ax[a].count = count;
    ax[a].step_us = (long long)period * 128 * 1000000 / MS6_CLOCK_HZ;
    ax[a].start_us = at_us;
    ax[a].end_us = at_us + (long long)count * period * 128 * 1000000 / MS6_CLOCK_HZ *
                                late_pct / 100;
    ax[a].counter = 0;
    regs[MS6_REG_CTRL] |= MS6_GO(a);
    if (regs[MS6_REG_CTRL] & MS6_ICR_BITS) {
        coil_running = true;
    }
    int hz = (int)(MS6_CLOCK_HZ / ((long)period * 128));
    bool rest = at_us - ax[a].last_end_us > 100;
    bool stalled = ax[a].stall_hz > 0 &&
                   (rest ? hz > ax[a].stall_hz : hz > ax[a].last_hz + 175);
    ax[a].last_hz = hz;
    ax[a].run = -1;
    if (run_n < LOG_MAX) {
        FakeRun r = {a, ax[a].dir_bit, count, period, at_us, ax[a].end_us, stalled};
        ax[a].run = run_n;
        run_log[run_n++] = r;
    }
}

static void write_ctrl(unsigned char val) {
    unsigned char old_coil = regs[MS6_REG_CTRL] & MS6_ICR_BITS;
    unsigned char coil = val & MS6_ICR_BITS;
    if (coil == MS6_ICR_BITS) {
        coil_both = true;
    }
    if (coil && any_running()) {
        coil_running = true;
    }
    for (unsigned char bit = MS6_ICR_NIGHT; bit <= MS6_ICR_DAY; bit <<= 1) {
        if ((coil & bit) && !(old_coil & bit) && pulse_n < 64) {
            FakePulse p = {bit, now_us, -1};
            pulse_log[pulse_n++] = p;
        }
        if (!(coil & bit) && (old_coil & bit)) {
            for (int i = pulse_n - 1; i >= 0; i--) {
                if (pulse_log[i].bit == bit && pulse_log[i].off_us < 0) {
                    pulse_log[i].off_us = now_us;
                    break;
                }
            }
        }
    }
    regs[MS6_REG_CTRL] = (unsigned char)((regs[MS6_REG_CTRL] & ~MS6_ICR_BITS) | coil);
    for (int a = 0; a < MS6_AXES; a++) {
        if (!(val & MS6_GO(a))) {
            continue;
        }
        unsigned char arm = regs[MS6_REG_ARM(a)], lo = regs[MS6_REG_COUNT_LO(a)];
        unsigned char plo = regs[MS6_REG_PERIOD_LO(a)], phi = regs[MS6_REG_PERIOD_HI(a)];
        if (ax[a].running) {
            go_full = go_full || ax[a].queued;
            ax[a].queued = true;
            ax[a].next_arm = arm;
            ax[a].next_count = lo;
            ax[a].next_lo = plo;
            ax[a].next_hi = phi;
        } else {
            ax[a].holding = (arm & MS6_ARM) != 0;
            start_run(a, arm, lo, plo, phi, now_us);
        }
    }
}

static void write_mode(unsigned char val) {
    if (!(val & MS6_MODE_ON)) {
        // The reset: counts are dropped where they are and the motor
        // registers go back to their defaults. The control register is left
        // alone, so nothing here may count on a reset to clear a coil bit.
        in_reset = true;
        status_base = 0;
        for (int a = 0; a < MS6_AXES; a++) {
            ax[a].running = ax[a].queued = false;
            ax[a].counter = 0;
            regs[MS6_REG_PERIOD_LO(a)] = 0;
            regs[MS6_REG_PERIOD_HI(a)] = MS6_PERIOD_INIT;
            regs[MS6_REG_COUNT_LO(a)] = 0;
            regs[MS6_REG_ARM(a)] = 0;
        }
        regs[MS6_REG_CTRL] &= MS6_ICR_BITS;
    } else if (in_reset) {
        in_reset = false;
        status_base = clock_on ? MS6_ST_ALIVE : 0;
    }
    regs[MS6_REG_MODE] = val;
}

static bool failing(void) {
    if (fail_running && any_running()) {
        fail_running = false;
        return true;
    }
    if (fail_in < 0) {
        return false;
    }
    if (fail_in > 0) {
        fail_in--;
        return false;
    }
    return true;
}

static bool f_open(const char *dev, int addr) {
    pthread_mutex_lock(&mu);
    bool ok = device_ok;
    if (ok) {
        snprintf(device, sizeof device, "%s", dev);
        address = addr;
        is_open = true;
    }
    pthread_mutex_unlock(&mu);
    return ok;
}

static void f_close(void) {
    pthread_mutex_lock(&mu);
    is_open = false;
    pthread_mutex_unlock(&mu);
}

static int f_read(unsigned char reg) {
    tick(XFER_US);
    pthread_mutex_lock(&mu);
    int v = -1;
    if (is_open && !failing() && reg < 16) {
        v = regs[reg];
        for (int a = 0; a < MS6_AXES; a++) {
            if (reg == MS6_REG_STATUS(a)) {
                v = status_base | (ax[a].running ? MS6_ST_RUNNING : 0) |
                    (ax[a].queued ? MS6_ST_QUEUED : 0) | (hot ? MS6_ST_HOT : 0);
            } else if (reg == MS6_REG_COUNTER(a)) {
                v = ax[a].counter;
                if (ax[a].running && ax[a].step_us > 0) {
                    v = (int)(((now_us - ax[a].start_us) / ax[a].step_us) & 0xFF);
                }
            }
        }
    }
    pthread_mutex_unlock(&mu);
    return v;
}

static bool f_write(unsigned char reg, unsigned char val) {
    tick(XFER_US);
    pthread_mutex_lock(&mu);
    bool ok = is_open && !failing() && reg < 16;
    for (int a = 0; a < MS6_AXES && ok; a++) {
        if (reg == MS6_REG_ARM(a) && val == 0 && fail_arm_clears > 0) {
            fail_arm_clears--;
            ok = false;
        } else if (reg == MS6_REG_ARM(a) && val == 0 && ax[a].running) {
            arm_running = true;
        }
    }
    if (ok) {
        if (write_n < LOG_MAX) {
            FakeWrite w = {reg, val, now_us};
            write_log[write_n++] = w;
        }
        if (reg == MS6_REG_MODE) {
            write_mode(val);
        } else if (reg == MS6_REG_CTRL) {
            write_ctrl(val);
        } else if (reg < MS6_REG_CTRL) {
            regs[reg] = val;
        }   // the status and counter registers are the chip's own
    }
    pthread_mutex_unlock(&mu);
    return ok;
}

static long long f_now_ms(void) { return fake_now_us() / 1000; }
static void f_sleep_ms(long ms) { tick(ms * 1000LL); }

const Ms6Io fake_io = {
    .open = f_open,
    .close = f_close,
    .read = f_read,
    .write = f_write,
    .now_ms = f_now_ms,
    .sleep_ms = f_sleep_ms,
};

void fake_reset(void) {
    pthread_mutex_lock(&mu);
    memset(regs, 0, sizeof regs);
    memset(ax, 0, sizeof ax);
    memset(hooks, 0, sizeof hooks);
    now_us = 0;
    clock_on = device_ok = true;
    is_open = in_reset = hot = false;
    stuck = -1;
    status_base = MS6_ST_ALIVE;
    fail_in = -1;
    late_pct = 100;
    write_n = run_n = pulse_n = 0;
    coil_both = coil_running = go_full = arm_running = false;
    fail_running = false;
    fail_arm_clears = 0;
    for (int a = 0; a < MS6_AXES; a++) {
        ax[a].last_end_us = LLONG_MIN / 2;
    }
    pthread_mutex_unlock(&mu);
}

void fake_clock(bool present) {
    pthread_mutex_lock(&mu);
    clock_on = present;
    pthread_mutex_unlock(&mu);
}

void fake_device_present(bool present) {
    pthread_mutex_lock(&mu);
    device_ok = present;
    pthread_mutex_unlock(&mu);
}

bool fake_is_open(void) {
    pthread_mutex_lock(&mu);
    bool o = is_open;
    pthread_mutex_unlock(&mu);
    return o;
}

const char *fake_device(void) { return device; }
int fake_address(void) { return address; }

long long fake_now_us(void) {
    pthread_mutex_lock(&mu);
    long long t = now_us;
    pthread_mutex_unlock(&mu);
    return t;
}

long long fake_now_ms(void) { return fake_now_us() / 1000; }
void fake_advance_ms(long ms) { tick(ms * 1000LL); }

void fake_at_ms(long long ms, void (*fn)(void)) {
    pthread_mutex_lock(&mu);
    for (int i = 0; i < HOOKS; i++) {
        if (!hooks[i].fn) {
            hooks[i].at_us = ms * 1000;
            hooks[i].fn = fn;
            break;
        }
    }
    pthread_mutex_unlock(&mu);
}

unsigned char fake_reg(int reg) {
    pthread_mutex_lock(&mu);
    settle();
    unsigned char v = regs[reg & 15];
    pthread_mutex_unlock(&mu);
    return v;
}

void fake_poke(int reg, unsigned char val) {
    pthread_mutex_lock(&mu);
    regs[reg & 15] = val;
    pthread_mutex_unlock(&mu);
}

int fake_writes(void) {
    pthread_mutex_lock(&mu);
    int n = write_n;
    pthread_mutex_unlock(&mu);
    return n;
}

FakeWrite fake_write_at(int i) {
    pthread_mutex_lock(&mu);
    FakeWrite w = write_log[i];
    pthread_mutex_unlock(&mu);
    return w;
}

void fake_forget(void) {
    pthread_mutex_lock(&mu);
    write_n = run_n = pulse_n = 0;
    for (int a = 0; a < MS6_AXES; a++) {
        ax[a].run = -1;
    }
    pthread_mutex_unlock(&mu);
}

int fake_runs(void) {
    pthread_mutex_lock(&mu);
    int n = run_n;
    pthread_mutex_unlock(&mu);
    return n;
}

FakeRun fake_run_at(int i) {
    pthread_mutex_lock(&mu);
    FakeRun r = run_log[i];
    pthread_mutex_unlock(&mu);
    return r;
}

int fake_run_hz(FakeRun r) { return (int)(MS6_CLOCK_HZ / ((long)r.period * 128)); }

int fake_pulses(void) {
    pthread_mutex_lock(&mu);
    int n = pulse_n;
    pthread_mutex_unlock(&mu);
    return n;
}

FakePulse fake_pulse_at(int i) {
    pthread_mutex_lock(&mu);
    FakePulse p = pulse_log[i];
    pthread_mutex_unlock(&mu);
    return p;
}

bool fake_coil_both(void) { return coil_both; }
bool fake_coil_while_running(void) { return coil_running; }
bool fake_go_while_full(void) { return go_full; }
bool fake_off_while_running(void) { return arm_running; }

bool fake_holding(int axis) {
    pthread_mutex_lock(&mu);
    bool h = ax[axis].holding;
    pthread_mutex_unlock(&mu);
    return h;
}

void fake_energise(int axis) {
    pthread_mutex_lock(&mu);
    regs[MS6_REG_ARM(axis)] = MS6_ARM;
    ax[axis].holding = true;
    pthread_mutex_unlock(&mu);
}

void fake_place(int pan, int tilt) {
    pthread_mutex_lock(&mu);
    ax[MS6_PAN].head = pan;
    ax[MS6_TILT].head = tilt;
    pthread_mutex_unlock(&mu);
}

void fake_stops(int pan_travel, int tilt_travel) {
    pthread_mutex_lock(&mu);
    ax[MS6_PAN].stops = pan_travel;
    ax[MS6_TILT].stops = tilt_travel;
    pthread_mutex_unlock(&mu);
}

int fake_head(int axis) {
    pthread_mutex_lock(&mu);
    settle();
    int h = ax[axis].head;
    pthread_mutex_unlock(&mu);
    return h;
}

void fake_stall_above(int axis, int hz) {
    pthread_mutex_lock(&mu);
    ax[axis].stall_hz = hz;
    pthread_mutex_unlock(&mu);
}

void fake_fail_after(int transfers) {
    pthread_mutex_lock(&mu);
    fail_in = transfers;
    pthread_mutex_unlock(&mu);
}

void fake_fail_once_running(void) {
    pthread_mutex_lock(&mu);
    fail_running = true;
    pthread_mutex_unlock(&mu);
}

void fake_fail_arm_clears(int n) {
    pthread_mutex_lock(&mu);
    fail_arm_clears = n;
    pthread_mutex_unlock(&mu);
}

void fake_late(int pct) {
    pthread_mutex_lock(&mu);
    late_pct = pct;
    pthread_mutex_unlock(&mu);
}

void fake_heat(bool on) {
    pthread_mutex_lock(&mu);
    hot = on;
    pthread_mutex_unlock(&mu);
}

void fake_stick(int axis) {
    pthread_mutex_lock(&mu);
    stuck = axis;
    pthread_mutex_unlock(&mu);
}
