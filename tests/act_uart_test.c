// The UART backend's open, against a pseudo-terminal standing in for the lens
// board's port: what it reports as the line (Actuator.line) is what the tty
// was really set to, and a port whose line cannot be set is not opened.
//
// Links the real src/act_uart.c and src/proto.c; the core's config and log
// seams are stubbed, the config pointing at whatever port a test chooses.

#define _XOPEN_SOURCE 600
#include <greatest.h>

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include "actuator.h"
#include <majestic/af_plugin_abi.h>
#include <majestic/log.h>

extern const Actuator act_uart;
extern const Actuator act_anjoy;
// src/actuator.c's table names the other backends; this test links the table
// for actuator_names_other(), not those drivers.
Actuator act_ms41908 = {.name = "ms41908"};
const Actuator act_gpiostep = {.name = "gpiostep"};
const Actuator act_kmotor = {.name = "kmotor"};
const Actuator act_visca = {.name = "visca"};
#ifdef HAVE_ACT_MOTORSD
const Actuator act_motorsd = {.name = "motorsd"};
#endif
const Actuator act_ms32006 = {.name = "ms32006"};

// ---- the core, stubbed ---------------------------------------------------

static volatile bool zones_given;   // set only while no stream runs

bool sdk_get_focus_zones(unsigned short *out, unsigned cap, unsigned *rows, unsigned *cols) {
    if (!zones_given || cap < 16 * AF_ZONE_FIELDS) {
        return false;
    }
    for (unsigned i = 0; i < 16 * AF_ZONE_FIELDS; i++) {
        out[i] = (unsigned short)(i * 37);
    }
    *rows = 4;
    *cols = 4;
    return true;
}

static const char *cfg_port = "/dev/null";
static int cfg_speed = 115200;
static int cfg_addr = PTZ_ADDR_DEFAULT;
static const char *cfg_actuator = "pelco-xm";
static const char *cfg_head = NULL;
static const char *cfg_head_port = NULL;
static int cfg_rs485 = INT_MIN;   // what the core gives for a key nobody set
static int cfg_head_baud = INT_MIN;

const char *config_get_string(const char *path, const char *param) {
    if (strcmp(path, "ptz")) {
        return NULL;
    }
    if (!strcmp(param, "port")) {
        return cfg_port;
    }
    if (!strcmp(param, "head")) {
        return cfg_head;
    }
    if (!strcmp(param, "headPort")) {
        return cfg_head_port;
    }
    // A number majestic.yaml holds reads as text too, and one it does not as NULL.
    if (!strcmp(param, "rs485Pin")) {
        return cfg_rs485 != INT_MIN ? "set" : NULL;
    }
    if (!strcmp(param, "headBaud")) {
        return cfg_head_baud != INT_MIN ? "set" : NULL;
    }
    return !strcmp(param, "actuator") ? cfg_actuator : NULL;
}
int config_get_int(const char *path, const char *param) {
    if (strcmp(path, "ptz")) {
        return INT_MIN;
    }
    if (!strcmp(param, "baud")) {
        return cfg_speed;
    }
    if (!strcmp(param, "rs485Pin")) {
        return cfg_rs485;
    }
    if (!strcmp(param, "headBaud")) {
        return cfg_head_baud;
    }
    return !strcmp(param, "address") ? cfg_addr : INT_MIN;
}
bool config_get_boolean(const char *path, const char *param) {
    (void)path; (void)param;
    return false;
}
// How many times each hangup line was logged: a port that stays unopenable
// must not log once per watchdog tick.
static int logs_hung, logs_cannot_reopen;
void log_log(enum LogType level, const char *file, int line, const char *func,
             const char *fmt, ...) {
    (void)level; (void)file; (void)line; (void)func;
    if (strstr(fmt, "was hung up under us")) {
        logs_hung++;
    }
    if (strstr(fmt, "cannot reopen")) {
        logs_cannot_reopen++;
    }
}

// ---- a pseudo-terminal for a port ----------------------------------------

static int master = -1;
static char slave[64];

static bool pty_up(void) {
    master = posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || grantpt(master) || unlockpt(master)) {
        return false;
    }
    snprintf(slave, sizeof slave, "%s", ptsname(master));
    return true;
}

static void pty_down(void) {
    act_uart.close();
    if (master >= 0) {
        close(master);
        master = -1;
    }
}

// The rate the tty itself is set to, read back through the backend's own fd.
static speed_t tty_speed(void) {
    struct termios t;
    return tcgetattr(act_uart.fd(), &t) == 0 ? cfgetospeed(&t) : (speed_t)-1;
}

TEST the_line_is_the_port_and_rate_the_tty_was_set_to(void) {
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_speed = 9600;
    ASSERT(act_uart.open());
    char port[128];
    int baud = 0, addr = 0;
    ASSERT(act_uart.line(port, sizeof port, &baud, &addr));
    ASSERT_STR_EQ(slave, port);
    ASSERT_EQ(9600, baud);
    ASSERT_EQ(B9600, tty_speed());
    pty_down();
    PASS();
}

// 1500 is inside the range the config accepts and has no termios constant,
// so the line runs at 115200 -- and must say so.
TEST a_rate_with_no_constant_is_reported_as_the_one_set(void) {
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_speed = 1500;
    ASSERT(act_uart.open());
    char port[128];
    int baud = 0, addr = 0;
    ASSERT(act_uart.line(port, sizeof port, &baud, &addr));
    ASSERT_EQ(115200, baud);
    ASSERT_EQ(B115200, tty_speed());
    pty_down();
    PASS();
}

// /dev/null opens, but it has no line to set: not an open port, and no line.
TEST a_port_that_is_not_a_tty_is_not_opened(void) {
    cfg_port = "/dev/null";
    cfg_speed = 9600;
    ASSERT_FALSE(act_uart.open());
    ASSERT_EQ(-1, act_uart.fd());
    char port[128];
    int baud = 0, addr = 0;
    ASSERT_FALSE(act_uart.line(port, sizeof port, &baud, &addr));
    PASS();
}

TEST a_closed_port_reports_no_line(void) {
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_speed = 9600;
    ASSERT(act_uart.open());
    act_uart.close();
    char port[128];
    int baud = 0, addr = 0;
    ASSERT_FALSE(act_uart.line(port, sizeof port, &baud, &addr));
    pty_down();
    PASS();
}

// What the lens board would read: everything the backend has written so far.
static int pty_read(unsigned char *buf, int n) {
    usleep(20000);
    // Bounded: a frame that never went out is a failed assertion, not a test
    // that hangs on a blocking read.
    struct pollfd p = {.fd = master, .events = POLLIN};
    if (master < 0 || poll(&p, 1, 500) <= 0) {
        return 0;
    }
    int got = (int)read(master, buf, (size_t)n);
    return got < 0 ? 0 : got;
}

static void reset_cfg(void) {
    cfg_speed = 9600;
    cfg_addr = PTZ_ADDR_DEFAULT;
}

// A stand-in for /sys/class/gpio. value is a FIFO, so a test reads every level
// the pin was set to in order, where a file would only keep the last.
#define GPIO_47 "act_uart_gpio/gpio47/"

static int gpio_up(void) {
    mkdir("act_uart_gpio", 0755);
    mkdir(GPIO_47, 0755);
    FILE *f = fopen("act_uart_gpio/export", "w");
    if (f) {
        fclose(f);
    }
    f = fopen("act_uart_gpio/unexport", "w");
    if (f) {
        fclose(f);
    }
    f = fopen(GPIO_47 "direction", "w");
    if (f) {
        fclose(f);
    }
    unlink(GPIO_47 "value");
    mkfifo(GPIO_47 "value", 0644);
    return open(GPIO_47 "value", O_RDONLY | O_NONBLOCK);
}

static void gpio_down(void) {
    unlink(GPIO_47 "value");
    unlink(GPIO_47 "direction");
    rmdir(GPIO_47);
    unlink("act_uart_gpio/export");
    unlink("act_uart_gpio/unexport");
    rmdir("act_uart_gpio");
}

static bool file_is(const char *path, const char *want) {
    char text[8] = "";
    FILE *f = fopen(path, "r");
    if (!f) {
        return false;
    }
    bool got = fgets(text, sizeof text, f) != NULL;
    fclose(f);
    return got ? !strcmp(text, want) : !*want;
}

// The pin goes up for the frame and back down after it, once per frame, and it
// starts as an output driven low.
TEST the_direction_pin_brackets_every_frame(void) {
    reset_cfg();
    int value = gpio_up();
    ASSERT(value >= 0);
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_actuator = "pelco-d";
    cfg_rs485 = 47;
    ASSERT(act_uart.open());

    char text[8] = "";
    FILE *f = fopen(GPIO_47 "direction", "r");
    ASSERT(f);
    ASSERT(fgets(text, sizeof text, f));
    fclose(f);
    ASSERT_STR_EQ("low", text);
    f = fopen("act_uart_gpio/export", "r");
    ASSERT(f);
    ASSERT(fgets(text, sizeof text, f));
    fclose(f);
    ASSERT_STR_EQ("47", text);

    ASSERT(act_uart.emit(PTZ_LEFT, 32));
    ASSERT(act_uart.emit(PTZ_STOP, 0));
    unsigned char frames[32];
    ASSERT_EQ(14, pty_read(frames, sizeof frames));
    char levels[8] = "";
    ASSERT_EQ(4, (int)read(value, levels, sizeof levels - 1));
    ASSERT_STR_EQ("1010", levels);

    pty_down();
    ASSERT(file_is("act_uart_gpio/unexport", "47"));
    close(value);
    gpio_down();
    cfg_rs485 = INT_MIN;
    cfg_actuator = "pelco-xm";
    PASS();
}

// With no reader on the FIFO the first write to the pin fails: the transceiver
// never left listen, so the frame is not sent and not reported as sent.
TEST a_pin_that_will_not_rise_stops_the_frame(void) {
    reset_cfg();
    int value = gpio_up();
    ASSERT(value >= 0);
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_actuator = "pelco-d";
    cfg_rs485 = 47;
    ASSERT(act_uart.open());
    close(value);
    signal(SIGPIPE, SIG_IGN);
    ASSERT_FALSE(act_uart.emit(PTZ_LEFT, 32));
    signal(SIGPIPE, SIG_DFL);
    unsigned char frames[16];
    fcntl(master, F_SETFL, O_NONBLOCK);   // nothing to read, which is the point
    ASSERT_EQ(0, pty_read(frames, sizeof frames));
    pty_down();
    gpio_down();
    cfg_rs485 = INT_MIN;
    cfg_actuator = "pelco-xm";
    PASS();
}

// A pin a board script exported first stays exported when the port closes. A
// stand-in with no export file makes the export fail, as EBUSY does.
TEST a_pin_someone_else_exported_is_left_alone(void) {
    reset_cfg();
    int value = gpio_up();
    ASSERT(value >= 0);
    unlink("act_uart_gpio/export");
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_rs485 = 47;
    ASSERT(act_uart.open());
    pty_down();
    ASSERT(file_is("act_uart_gpio/unexport", ""));
    close(value);
    gpio_down();
    cfg_rs485 = INT_MIN;
    PASS();
}

// A camera that asked for a pin and cannot have it: a port that reported open
// would send every frame into a transceiver still listening.
TEST a_direction_pin_that_cannot_be_driven_leaves_the_port_closed(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_rs485 = 47;
    ASSERT_FALSE(act_uart.open());
    ASSERT_EQ(-1, act_uart.fd());
    pty_down();
    cfg_rs485 = INT_MIN;
    PASS();
}

// ptz.address is the address on the wire, and the line reports it.
TEST the_configured_address_goes_on_the_wire(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_addr = 9;
    ASSERT(act_uart.open());
    ASSERT(act_uart.emit(PTZ_TELE, 0));
    unsigned char f[16];
    ASSERT_EQ(8, pty_read(f, sizeof f));
    ASSERT_MEM_EQ(((unsigned char[]){0xc5, 0x09, 0x00, 0x20, 0x00, 0x00, 0x29,
                                     0x5c}),
                  f, 8);
    char port[128];
    int baud = 0, addr = 0;
    ASSERT(act_uart.line(port, sizeof port, &baud, &addr));
    ASSERT_EQ(9, addr);
    pty_down();
    reset_cfg();
    PASS();
}

// A descriptor in the state a hung-up tty is left in: writes answer EIO, and
// poll says POLLHUP. A pty slave whose master has gone is exactly that, and
// needs no privilege (vhangup() does).
static int dead_tty(void) {
    int m = posix_openpt(O_RDWR | O_NOCTTY);
    if (m < 0 || grantpt(m) || unlockpt(m)) {
        return -1;
    }
    int s = open(ptsname(m), O_RDWR | O_NOCTTY | O_NONBLOCK);
    close(m);
    return s;
}

// Put a dead descriptor where the backend's is, as a getty restarting on the
// console does to the port under majestic (OpenIPC/majestic-webui#783).
static bool hang_up_port(void) {
    int fd = act_uart.fd();
    int dead = dead_tty();
    if (fd < 0 || dead < 0) {
        return false;
    }
    bool ok = dup2(dead, fd) == fd;
    close(dead);
    unsigned char b = 0;
    return ok && write(fd, &b, 1) < 0 && errno == EIO;
}

static short port_revents(void) {
    struct pollfd p = {.fd = act_uart.fd(), .events = POLLIN};
    return poll(&p, 1, 0) > 0 ? p.revents : 0;
}

// What a getty leaves the line at: another rate, canonical, echoing.
static bool dirty_the_line(void) {
    int fd = open(slave, O_RDWR | O_NOCTTY | O_NONBLOCK);
    struct termios t;
    bool ok = fd >= 0 && tcgetattr(fd, &t) == 0;
    if (ok) {
        t.c_lflag |= ICANON | ECHO;
        ok = cfsetispeed(&t, B38400) == 0 && cfsetospeed(&t, B38400) == 0 &&
             tcsetattr(fd, TCSANOW, &t) == 0;
    }
    if (fd >= 0) {
        close(fd);
    }
    return ok;
}

static tcflag_t tty_lflag(void) {
    struct termios t;
    return tcgetattr(act_uart.fd(), &t) == 0 ? t.c_lflag : (tcflag_t)-1;
}

TEST a_port_hung_up_under_us_is_reopened_for_the_frame(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    ASSERT(act_uart.open());
    int fd = act_uart.fd();
    ASSERT(dirty_the_line());
    ASSERT(hang_up_port());
    logs_hung = 0;
    ASSERT(act_uart.emit(PTZ_TELE, 0));
    unsigned char f[16];
    ASSERT_EQ(8, pty_read(f, sizeof f));
    ASSERT_MEM_EQ(((unsigned char[]){0xc5, 0x01, 0x00, 0x20, 0x00, 0x00, 0x21,
                                     0x5c}),
                  f, 8);
    // The same descriptor number, the reader's copy included, and the line set
    // up again rather than left as whoever hung it up had it.
    ASSERT_EQ(fd, act_uart.fd());
    ASSERT_EQ(B9600, tty_speed());
    ASSERT_EQ(0, tty_lflag() & (ICANON | ECHO));
    ASSERT_EQ(1, logs_hung);
    pty_down();
    PASS();
}

TEST the_reader_has_a_hung_up_port_opened_again(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    ASSERT(act_uart.open());
    ASSERT(hang_up_port());
    ASSERT(port_revents() & POLLHUP);
    ASSERT(act_uart.revive());
    ASSERT_FALSE(port_revents() & POLLHUP);
    ASSERT(act_uart.emit(PTZ_STOP, 0));
    unsigned char f[16];
    ASSERT_EQ(8, pty_read(f, sizeof f));
    pty_down();
    PASS();
}

// The reader acts on a hangup it polled a moment ago; a frame has reopened the
// port since and the lens has answered it. The revive must leave that answer
// where the reader will read it, not open the port again over it.
TEST a_revive_after_a_frame_reopened_the_port_keeps_the_lens_answer(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    ASSERT(act_uart.open());
    ASSERT(hang_up_port());
    ASSERT(act_uart.emit(PTZ_TELE, 0));        // the writer repairs it
    unsigned char f[16];
    ASSERT_EQ(8, pty_read(f, sizeof f));
    ASSERT_EQ(5, (int)write(master, "X3.2 ", 5));   // the lens reports
    usleep(20000);
    logs_hung = 0;
    ASSERT(act_uart.revive());                  // the reader, late
    ASSERT_EQ(0, logs_hung);
    char got[8] = {0};
    ASSERT_EQ(5, (int)read(act_uart.fd(), got, sizeof got));
    ASSERT_STR_EQ("X3.2 ", got);
    pty_down();
    PASS();
}

// The configured path is the one reopened, however long: the capability line's
// copy of it is cut at 127 bytes.
TEST a_long_port_path_is_reopened_whole(void) {
    reset_cfg();
    ASSERT(pty_up());
    char link[200];
    memset(link, 'p', sizeof link - 1);
    link[sizeof link - 1] = 0;
    unlink(link);
    ASSERT_EQ(0, symlink(slave, link));
    cfg_port = link;
    ASSERT(act_uart.open());
    ASSERT(hang_up_port());
    ASSERT(act_uart.emit(PTZ_TELE, 0));
    unsigned char f[16];
    ASSERT_EQ(8, pty_read(f, sizeof f));
    pty_down();
    unlink(link);
    PASS();
}

// The port itself has gone (here its master end): nothing to reopen, so the
// frame is reported unsent, which is what motion.c answers `unavailable` for.
// The watchdog then retries the stop every tick: one warning, one failure, and
// no open(2) per tick until the back-off has passed.
TEST a_hung_up_port_that_cannot_be_reopened_reports_the_frame_unsent(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    ASSERT(act_uart.open());
    ASSERT(hang_up_port());
    close(master);
    master = -1;
    logs_hung = logs_cannot_reopen = 0;
    for (int i = 0; i < 20; i++) {
        ASSERT_FALSE(act_uart.emit(PTZ_STOP, 0));
    }
    ASSERT_FALSE(act_uart.revive());
    ASSERT_EQ(1, logs_hung);
    ASSERT_EQ(1, logs_cannot_reopen);
    pty_down();
    PASS();
}

// A value the schema should have refused is not put on the wire as a byte it
// would wrap to: the frames go to the default address instead.
TEST an_address_out_of_range_is_the_default(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_addr = 300;
    ASSERT(act_uart.open());
    char port[128];
    int baud = 0, addr = 0;
    ASSERT(act_uart.line(port, sizeof port, &baud, &addr));
    ASSERT_EQ(PTZ_ADDR_DEFAULT, addr);
    pty_down();
    reset_cfg();
    PASS();
}

// The tty as the pan/tilt head beside a lens on another wire: ptz.actuator
// names the lens (no protocol of this tty's), so the protocol is ptz.head's,
// and a pan goes out as a Pelco-D frame at half speed.
TEST as_the_head_it_speaks_the_heads_protocol(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_actuator = "ms41908";
    cfg_head = "pelco-d";
    ASSERT(act_uart.open());
    ASSERT_STR_EQ("pelco-d", act_uart.proto_name());
    ASSERT(act_uart.emit(PTZ_LEFT, 0));
    unsigned char f[16];
    ASSERT_EQ(7, pty_read(f, sizeof f));
    ASSERT_MEM_EQ(((unsigned char[]){0xff, 0x01, 0x00, 0x04, 0x20, 0x00, 0x25}), f, 7);
    pty_down();
    cfg_actuator = "pelco-xm";
    cfg_head = NULL;
    PASS();
}

// An actuator name nobody knows is this tty's lens (actuator_select falls back
// to the UART family): it keeps the fallback protocol, and a ptz.head beside it
// -- refused, since one tty cannot be both -- does not change it.
TEST an_unknown_lens_name_keeps_the_fallback_whatever_the_head(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_actuator = "pelco";   // a legacy name
    cfg_head = "pelco-d";
    ASSERT(act_uart.open());
    ASSERT_STR_EQ("pelco-xm", act_uart.proto_name());
    pty_down();
    cfg_actuator = "pelco-xm";
    cfg_head = NULL;
    PASS();
}

// Where ptz.actuator names a protocol of this tty's, it is the lens, and a
// ptz.head left in the file changes nothing.
TEST a_uart_lens_keeps_its_own_protocol(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_actuator = "pelco-xm";
    cfg_head = "pelco-d";
    ASSERT(act_uart.open());
    ASSERT_STR_EQ("pelco-xm", act_uart.proto_name());
    pty_down();
    cfg_head = NULL;
    PASS();
}

// A stored position goes out on the head's own address, as opened; the XiongMai
// lens wire has none and says so.
TEST presets_go_out_on_the_opened_address(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_actuator = "pelco-d";
    cfg_addr = 3;
    ASSERT(act_uart.open());
    ASSERT(act_uart.has_presets());
    ASSERT(act_uart.preset(PTZ_PRESET_GO, 2));
    unsigned char f[16];
    ASSERT_EQ(7, pty_read(f, sizeof f));
    ASSERT_MEM_EQ(((unsigned char[]){0xff, 0x03, 0x00, 0x07, 0x00, 0x02, 0x0c}), f, 7);
    pty_down();
    ASSERT(pty_up());
    cfg_actuator = "pelco-xm";
    cfg_port = slave;
    ASSERT(act_uart.open());
    ASSERT_FALSE(act_uart.has_presets());
    ASSERT_FALSE(act_uart.preset(PTZ_PRESET_GO, 2));
    pty_down();
    reset_cfg();
    PASS();
}

// ---- a head on its own port (ptz.headPort) -------------------------------

// The lens keeps ptz.port (a pty nothing must reach); the head's frames go to
// the second tty named by headPort.
TEST a_head_port_tty_takes_the_heads_frames(void) {
    reset_cfg();
    ASSERT(pty_up());
    int lens = master;
    char lens_path[64];
    snprintf(lens_path, sizeof lens_path, "%s", slave);
    master = -1;
    ASSERT(pty_up());
    cfg_port = lens_path;
    cfg_head_port = slave;
    cfg_actuator = "visca";
    cfg_head = "pelco-d";
    ASSERT(act_uart.open());
    char port[128];
    int baud = 0, addr = 0;
    ASSERT(act_uart.line(port, sizeof port, &baud, &addr));
    ASSERT_STR_EQ(slave, port);
    ASSERT_EQ(9600, baud);   // no headBaud: ptz.baud
    ASSERT_EQ(B9600, tty_speed());
    ASSERT(act_uart.emit(PTZ_LEFT, 0));
    unsigned char f[16];
    ASSERT_EQ(7, pty_read(f, sizeof f));
    ASSERT_MEM_EQ(((unsigned char[]){0xff, 0x01, 0x00, 0x04, 0x20, 0x00, 0x25}), f, 7);
    struct pollfd p = {.fd = lens, .events = POLLIN};
    ASSERT_EQ(0, poll(&p, 1, 20));   // the lens's wire heard nothing
    pty_down();
    close(lens);
    cfg_actuator = "pelco-xm";
    cfg_head = NULL;
    cfg_head_port = NULL;
    PASS();
}

// A head tty of its own runs at headBaud where it is set: the lens keeps
// ptz.baud. The UART lens itself never takes headBaud.
TEST a_head_tty_runs_at_its_own_speed(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = "/dev/null";
    cfg_head_port = slave;
    cfg_actuator = "visca";
    cfg_head = "pelco-d";
    cfg_head_baud = 2400;
    ASSERT(act_uart.open());
    char port[128];
    int baud = 0, addr = 0;
    ASSERT(act_uart.line(port, sizeof port, &baud, &addr));
    ASSERT_EQ(2400, baud);
    ASSERT_EQ(B2400, tty_speed());
    pty_down();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_head_port = NULL;
    cfg_actuator = "pelco-xm";
    ASSERT(act_uart.open());
    ASSERT_EQ(B9600, tty_speed());
    pty_down();
    cfg_head = NULL;
    cfg_head_baud = INT_MIN;
    PASS();
}

// headPort is the head's: a UART lens on ptz.port ignores it.
TEST a_uart_lens_ignores_the_head_port(void) {
    reset_cfg();
    ASSERT(pty_up());
    cfg_port = slave;
    cfg_head_port = "/nonexistent/tty";
    cfg_actuator = "pelco-xm";
    ASSERT(act_uart.open());
    pty_down();
    cfg_head_port = NULL;
    PASS();
}

// A gateway on loopback standing in for the SBC beside the base.
static int gw = -1;
static char gw_url[64];

static unsigned gw_port;

// Listening on `port`, or on any free one for 0.
static bool gw_up(unsigned port) {
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(port),
                            .sin_addr.s_addr = htonl(INADDR_LOOPBACK)};
    socklen_t len = sizeof a;
    int one = 1;
    gw = socket(AF_INET, SOCK_STREAM, 0);
    if (gw < 0 || setsockopt(gw, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one) ||
        bind(gw, (struct sockaddr *)&a, sizeof a) || listen(gw, 4) ||
        getsockname(gw, (struct sockaddr *)&a, &len)) {
        return false;
    }
    gw_port = ntohs(a.sin_port);
    snprintf(gw_url, sizeof gw_url, "tcp://127.0.0.1:%u", gw_port);
    return true;
}

// The next connection the backend made, or -1 after a second.
static int gw_accept(void) {
    struct pollfd p = {.fd = gw, .events = POLLIN};
    return poll(&p, 1, 1000) == 1 ? accept(gw, NULL, NULL) : -1;
}

static int gw_read(int c, unsigned char *buf, size_t n) {
    struct pollfd p = {.fd = c, .events = POLLIN};
    return poll(&p, 1, 1000) == 1 ? (int)read(c, buf, n) : -1;
}

static void head_on_gateway(void) {
    reset_cfg();
    cfg_port = "/dev/null";
    cfg_head_port = gw_url;
    cfg_actuator = "visca";
    cfg_head = "pelco-d";
}

static void head_off_gateway(void) {
    act_uart.close();
    if (gw >= 0) {
        close(gw);
        gw = -1;
    }
    cfg_actuator = "pelco-xm";
    cfg_head = NULL;
    cfg_head_port = NULL;
}

TEST a_head_on_a_gateway_gets_its_frames_over_tcp(void) {
    ASSERT(gw_up(0));
    head_on_gateway();
    cfg_addr = 2;
    ASSERT(act_uart.open());
    int c = gw_accept();
    ASSERT(c >= 0);
    char port[128];
    int baud = -1, addr = 0;
    ASSERT(act_uart.line(port, sizeof port, &baud, &addr));
    ASSERT_STR_EQ(gw_url, port);
    ASSERT_EQ(0, baud);   // no line was set to a rate
    ASSERT_EQ(2, addr);
    ASSERT(act_uart.emit(PTZ_RIGHT, 0));
    unsigned char f[16];
    ASSERT_EQ(7, gw_read(c, f, sizeof f));
    ASSERT_MEM_EQ(((unsigned char[]){0xff, 0x02, 0x00, 0x02, 0x20, 0x00, 0x24}), f, 7);
    close(c);
    head_off_gateway();
    PASS();
}

// The gateway restarted: the frame after it is sent on a new connection, not
// lost down the closed one.
TEST a_gateway_that_went_away_is_redialled(void) {
    ASSERT(gw_up(0));
    head_on_gateway();
    ASSERT(act_uart.open());
    int c = gw_accept();
    ASSERT(c >= 0);
    close(c);
    usleep(20000);   // the FIN reaches the backend's socket
    ASSERT(act_uart.emit(PTZ_STOP, 0));
    c = gw_accept();
    ASSERT(c >= 0);
    unsigned char f[16];
    ASSERT_EQ(7, gw_read(c, f, sizeof f));
    ASSERT_MEM_EQ(((unsigned char[]){0xff, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01}), f, 7);
    close(c);
    head_off_gateway();
    PASS();
}

// No gateway listening: not open. One that comes up within the back-off is
// not dialled until it ends -- motion.c retries an open on every frame -- but a
// reload (close, open) dials at once.
TEST no_gateway_is_no_head_and_is_not_redialled_at_once(void) {
    ASSERT(gw_up(0));
    head_on_gateway();
    close(gw);   // the port is now refused
    gw = -1;
    ASSERT_FALSE(act_uart.open());
    ASSERT_EQ(-1, act_uart.fd());
    ASSERT(gw_up(gw_port));
    ASSERT_FALSE(act_uart.open());
    act_uart.close();
    ASSERT(act_uart.open());
    int c = gw_accept();
    ASSERT(c >= 0);
    close(c);
    head_off_gateway();
    PASS();
}

// A name would need a lookup nothing can bound, under the lock motion.c's
// stop waits on: refused without one.
TEST a_gateway_named_not_numbered_is_refused(void) {
    head_on_gateway();
    cfg_head_port = "tcp://localhost:4001";
    ASSERT_FALSE(act_uart.open());
    cfg_head_port = "tcp://127.0.0.1";   // no port
    act_uart.close();
    ASSERT_FALSE(act_uart.open());
    head_off_gateway();
    PASS();
}

static void anjoy_down(void) {
    act_anjoy.close();
    if (master >= 0) {
        close(master);
        master = -1;
    }
    cfg_actuator = "pelco-xm";
    zones_given = false;
}

// With no grid nothing is streamed, so the board cannot focus itself: the engine
// must, and the fixed wake frame is what unlocks it.
TEST an_anjoy_board_with_no_statistics_does_not_focus_itself(void) {
    reset_cfg();
    cfg_actuator = "anjoy";
    zones_given = false;
    ASSERT(pty_up());
    cfg_port = slave;
    ASSERT(act_anjoy.open());
    usleep(100000);
    ASSERT_FALSE(act_anjoy.own_focus_now());
    unsigned char buf[256];
    ASSERT(act_anjoy.wake_blob());
    ASSERT_EQ_FMT(PTZ_ANJOY_STATS_LEN, pty_read(buf, sizeof buf), "%d");
    anjoy_down();
    PASS();
}

TEST an_anjoy_board_focuses_itself_only_while_the_stream_runs(void) {
    reset_cfg();
    cfg_actuator = "anjoy";
    zones_given = true;
    ASSERT(pty_up());
    cfg_port = slave;
    ASSERT(act_anjoy.open());
    usleep(150000);
    ASSERT(act_anjoy.own_focus_now());
    act_anjoy.close();
    ASSERT_FALSE(act_anjoy.own_focus_now());
    anjoy_down();
    PASS();
}

SUITE(act_uart_suite) {
    RUN_TEST(the_line_is_the_port_and_rate_the_tty_was_set_to);
    RUN_TEST(a_rate_with_no_constant_is_reported_as_the_one_set);
    RUN_TEST(a_port_that_is_not_a_tty_is_not_opened);
    RUN_TEST(a_closed_port_reports_no_line);
    RUN_TEST(the_direction_pin_brackets_every_frame);
    RUN_TEST(a_direction_pin_that_cannot_be_driven_leaves_the_port_closed);
    RUN_TEST(a_pin_that_will_not_rise_stops_the_frame);
    RUN_TEST(a_pin_someone_else_exported_is_left_alone);
    RUN_TEST(the_configured_address_goes_on_the_wire);
    RUN_TEST(an_address_out_of_range_is_the_default);
    RUN_TEST(as_the_head_it_speaks_the_heads_protocol);
    RUN_TEST(a_uart_lens_keeps_its_own_protocol);
    RUN_TEST(an_unknown_lens_name_keeps_the_fallback_whatever_the_head);
    RUN_TEST(presets_go_out_on_the_opened_address);
    RUN_TEST(a_head_port_tty_takes_the_heads_frames);
    RUN_TEST(a_head_tty_runs_at_its_own_speed);
    RUN_TEST(a_uart_lens_ignores_the_head_port);
    RUN_TEST(a_gateway_named_not_numbered_is_refused);
    RUN_TEST(a_head_on_a_gateway_gets_its_frames_over_tcp);
    RUN_TEST(a_gateway_that_went_away_is_redialled);
    RUN_TEST(no_gateway_is_no_head_and_is_not_redialled_at_once);
    RUN_TEST(an_anjoy_board_with_no_statistics_does_not_focus_itself);
    RUN_TEST(an_anjoy_board_focuses_itself_only_while_the_stream_runs);
    RUN_TEST(a_port_hung_up_under_us_is_reopened_for_the_frame);
    RUN_TEST(the_reader_has_a_hung_up_port_opened_again);
    RUN_TEST(a_revive_after_a_frame_reopened_the_port_keeps_the_lens_answer);
    RUN_TEST(a_long_port_path_is_reopened_whole);
    RUN_TEST(a_hung_up_port_that_cannot_be_reopened_reports_the_frame_unsent);
}

GREATEST_MAIN_DEFS();

int main(int argc, char **argv) {
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(act_uart_suite);
    GREATEST_MAIN_END();
}
