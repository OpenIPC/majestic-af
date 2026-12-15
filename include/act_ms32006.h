// The ms32006 backend's register arithmetic, board description and bus seam,
// exposed so the unit test (tests/ms32006_test.c) can pin every byte the
// backend writes and run it against a model of the chip without a camera.
// The stepping thread stays private to src/act_ms32006.c.
//
// The register map is the one the Reolink E340's vendor firmware uses, read
// from that firmware and from captures on the camera.

#ifndef MAJESTIC_AF_ACT_MS32006_H
#define MAJESTIC_AF_ACT_MS32006_H

#include <limits.h>
#include <stdbool.h>

#include "proto.h"

// The board description, read from MS6_CONF_PATH. Everything in it is a
// property of the camera: where the chip is, how far each axis turns, which
// direction bit turns the head left and which up, and how fast the motors may
// be started and run. A board that ships no file gets the defaults, which
// drive the motors at the vendor rate and know no limits.
#ifndef MS6_CONF_PATH
#define MS6_CONF_PATH "/etc/ms32006.conf"
#endif
// Where the counted position survives a majestic restart, unless the board
// names another file (pos_file). tmpfs, so by default it dies with the boot.
#ifndef MS6_POS_PATH
#define MS6_POS_PATH "/tmp/ms32006.pos"
#endif
// Where the stored positions (presets) are kept, unless the board names
// another file (preset_file). Persistent, since an operator sets them once.
#ifndef MS6_PRESET_PATH
#define MS6_PRESET_PATH "/etc/ms32006.presets"
#endif
// Presets 1..MS6_PRESETS, the range of Pelco-D's. Preset 1 is home: where
// calibration leaves the head, and the middle of the travel until an operator
// stores it.
#define MS6_PRESETS 255
#define MS6_HOME_PRESET 1

enum { MS6_PAN = 0, MS6_TILT = 1, MS6_AXES = 2 };

// ---- the chip ---------------------------------------------------------------
//
// One register address byte, then one data byte; a read returns the one
// register addressed and does not move on to the next. Pan has registers 1 to
// 4, tilt 5 to 8, in the same layout.
#define MS6_REG_MODE 0x00                          // reset and run mode
#define MS6_REG_PERIOD_LO(a) ((a) ? 0x05 : 0x01)   // step period, low byte
#define MS6_REG_PERIOD_HI(a) ((a) ? 0x06 : 0x02)   // period bits 13..8; bits 7..6 kept
#define MS6_REG_COUNT_LO(a) ((a) ? 0x07 : 0x03)    // step count, low byte
#define MS6_REG_ARM(a) ((a) ? 0x08 : 0x04)         // arm, direction, count bits 11..8; bits 5..4 kept
#define MS6_REG_CTRL 0x09                          // GO bits and the filter coil
#define MS6_REG_STATUS(a) ((a) ? 0x0D : 0x0B)      // 0x80 idle, 0x90 running
#define MS6_REG_COUNTER(a) ((a) ? 0x0E : 0x0C)     // steps done, low byte

#define MS6_MODE_RESET 0x00
#define MS6_MODE_ON 0x01
#define MS6_MODE_RUN 0x80    // set over MS6_MODE_ON after the reset, and before every GO
#define MS6_PERIOD_KEEP 0xC0 // the bits of the period-high register that are not period
#define MS6_PERIOD_INIT 0x80 // set in the period-high register once, at start
#define MS6_ARM 0x80
#define MS6_DIR 0x40
#define MS6_GO(a) ((a) ? 0x40 : 0x80)   // clears itself when the count is done
// The two ends of the IR-cut filter coil. A bit carries current for as long
// as it is set, so one of them is set for MS6_ICR_PULSE_MS and then cleared.
#define MS6_ICR_DAY 0x08
#define MS6_ICR_NIGHT 0x04
#define MS6_ICR_BITS (MS6_ICR_DAY | MS6_ICR_NIGHT)
#define MS6_ICR_PULSE_MS 300
#define MS6_ST_ALIVE 0x80
#define MS6_ST_RUNNING 0x10

// The chip divides its 15 MHz reference clock by 128 and by the period to
// time a step, so a rate in steps per second is this clock over 128 periods.
#define MS6_CLOCK_HZ 15000000L
#define MS6_PERIOD_MAX 0x3FFF
#define MS6_COUNT_MAX 0x0FFF
#define MS6_ARM_KEEP 0x30   // the bits of the arm register that are not arm, direction or count
// The longest ramp a board file may ask for, in steps.
#define MS6_RAMP_MAX 0x3FFF
// The rates a board file may ask for. The one head this was written against
// lost steps when started above about 1200 and has not been run below 100.
#define MS6_SPEED_MIN 100
#define MS6_SPEED_MAX 1200
// The wait between releasing the reset and the first write after it.
#define MS6_RESET_MS 50

typedef struct Ms6Config {
    // The I2C character device and the chip's 7-bit address on it.
    char device[64];
    int address;
    // Full travel stop to stop, in steps; 0 = unknown, so no soft limit, no
    // position and no calibration on that axis.
    int travel[MS6_AXES];
    // The value of the direction bit that turns the head left (pan) and up
    // (tilt): 0 or 1. Wiring decides it.
    int left_bit;
    int up_bit;
    // The top rate of each axis, in steps per second: what a move runs at
    // when no speed is asked for, and what speed 63 means.
    int speed[MS6_AXES];
    // The rate a move starts at, and the steps over which it reaches the rate
    // asked for. A stepper started at its running rate can stall, a tilt motor
    // lifting the head first of all. ramp_steps 0 starts every move at speed.
    int start_speed[MS6_AXES];
    int ramp_steps;
    // Calibration drives each axis into its mechanical stop, which is the only
    // reference this head has. 0 is a board that set no rate (ms6_calibrate_hz()).
    int calibrate_speed[MS6_AXES];
    // Steps the seek runs past the travel, all of them against the stop when
    // the head lost none on the way. -1 is a board that set none.
    int calibrate_over;
    // Calibrate at open when no position could be restored. Off unless the board
    // asks: nothing drives the head into its stops unprompted.
    bool calibrate;
    // Calibrate an axis again once it has turned this many steps since it
    // was last calibrated (0: never), as soon as the head has stood still
    // for calibrate_after_idle_ms. The count only drifts with missed steps,
    // which add up with travel.
    int calibrate_after_steps;
    int calibrate_after_idle_ms;
    // Take the position the last run saved in pos_file, when it has one.
    bool restore;
    char pos_file[PATH_MAX];
    char preset_file[PATH_MAX];
} Ms6Config;

void ms6_config_defaults(Ms6Config *c);

// Apply one `key=value` line. Blank lines and `#` comments are accepted and
// change nothing. Returns false for a line that is neither, or for a value out
// of range, leaving the config as it was.
bool ms6_config_line(Ms6Config *c, const char *line);

// The 14-bit step period for a rate in steps per second, as the vendor
// firmware computes it: (15000000 / hz) >> 7, kept inside 1..MS6_PERIOD_MAX.
int ms6_period(int hz);

// The two period bytes for `hz`. `old_hi` is the period-high register as
// read: its top two bits are kept as found.
void ms6_period_bytes(int hz, unsigned char old_hi, unsigned char *lo, unsigned char *hi);

// How long `count` steps take at `hz`, in microseconds, from the period the
// chip is really given (the shift in ms6_period() rounds the rate up a little).
long long ms6_run_us(int count, int hz);

// The arm register for a move of `count` steps (0..MS6_COUNT_MAX) with the
// direction bit `dir_bit`, and the count's low byte beside it. `old` is the
// arm register as read: its bits 5..4 are kept as found, as the vendor
// firmware keeps them.
unsigned char ms6_arm_byte(unsigned char old, int dir_bit, int count);
unsigned char ms6_count_lo(int count);

// The control register with the GO bit of `axis` added to what was read, and
// with one coil bit (or none: 0) in place of whatever coil bits it had; asked
// for both, it clears both. A GO never touches the coil bits and a coil write
// never touches a GO bit.
unsigned char ms6_ctrl_go(unsigned char ctrl, int axis);
unsigned char ms6_ctrl_coil(unsigned char ctrl, unsigned char coil);

// What a status register says. A chip with no reference clock answers on the
// bus and keeps what is written to it, but reads 0x00 here after a reset and
// never runs a move.
enum Ms6Health {
    MS6_HEALTHY = 0,
    MS6_DORMANT,   // answers, does not run: no reference clock
    MS6_SILENT,    // does not answer on the bus
    MS6_STUCK,     // a move did not end
};
enum Ms6Health ms6_probe(int status_pan, int status_tilt);   // each a byte, or -1 unread
bool ms6_status_running(int status);
// What the chip's state means for the head, for the log.
const char *ms6_health_text(enum Ms6Health h);

// verb -> the axis it turns and which way in position terms: -1 left or
// down, +1 right or up. False for stop, for the diagonals (the head runs one
// axis at a time) and for every verb a pan/tilt head does not carry.
bool ms6_verb_axis(enum PtzVerb v, int *axis, int *dir);

// The direction bit for a move of `axis` toward `dir` (as above) on this board.
int ms6_dir_bit(const Ms6Config *c, int axis, int dir);

// The rate of `axis` for a move at `speed` (motion.c's 1..63, 63 the board's
// top rate; 0 also the top rate): the top rate scaled by speed/63, and never
// under MS6_SPEED_MIN.
int ms6_speed_hz(const Ms6Config *c, int axis, int speed);

// The rate the calibration seek runs an axis at: calibrate_speed as the board
// set it. A board that set none gets 600 on pan and 400 on tilt, and no more
// than the axis's top rate, so lowering that slows the seek too.
int ms6_calibrate_hz(const Ms6Config *c, int axis);

// A move is a chain of counted segments: the chip is given a count and runs
// it to the end, and nothing is known that stops it sooner. So a segment is
// kept to about MS6_SEGMENT_MS, which is how long a stop can take to land, and
// each one is given the rate the ramp has reached.
#define MS6_SEGMENT_MS 250
// A segment shorter than this could be over before the first read after its
// GO, and would then look like one the chip never ran. Its rate is lowered
// until it lasts this long.
#define MS6_SEEN_MS 10

typedef struct Ms6Segment {
    int count;   // steps, 0 when there is nothing left to do
    int hz;      // steps per second
} Ms6Segment;

// The next segment of a move on `axis` toward `top_hz`, `done` steps into it,
// with `left` steps still to go (< 0: until stopped). The rate climbs from
// start_speed to top_hz over ramp_steps, and a counted move comes back down
// the same slope before its end.
Ms6Segment ms6_plan(const Ms6Config *c, int axis, int top_hz, int done, int left);

// How long one step of `axis` takes at `speed`, in whole ms, at the slowest
// rate the ramp gives the move: what the motion layer sizes a counted move's
// deadline with.
long ms6_step_ms(const Ms6Config *c, int axis, int speed);

// Clamp a move of `want` (>= 0) steps in direction `dir` from `pos` to
// [0, travel]. Returns the allowed magnitude: 0 at the stop in that direction.
// A travel of 0 (unknown) allows the whole move.
int ms6_clamp(int pos, int dir, int want, int travel);

// The steps of the calibration seek on an axis: its travel and an eighth more, so
// the head reaches the stop wherever it was left.
int ms6_calibrate_steps(int travel);

// The same for a board: its travel and calibrate_over where the board set one.
int ms6_seek_steps(const Ms6Config *c, int axis);

// How long a segment may run before the chip is taken for stuck: this many
// times the time its count takes, and MS6_STUCK_MS more. A segment also waits
// up to MS6_STUCK_MS for the indexer to read idle before it is started.
#define MS6_STUCK_TIMES 4
#define MS6_STUCK_MS 1000
// What one segment may take beyond those: the transfers that start it, and
// the last look at the chip once a wait is over.
#define MS6_SEGMENT_SLACK_MS 50

// The longest one segment can take before the stepping thread either sees it
// done or gives up on the chip, in microseconds.
long long ms6_segment_max_us(Ms6Segment s);

// The longest a calibration of `axis` can take, in ms: the seek into its stop
// at the calibration rate and the whole travel back at the axis's top rate,
// segment by segment as ms6_plan() gives them, each as long as
// ms6_segment_max_us() allows. 0 on an axis with no travel.
long ms6_calibrate_ms(const Ms6Config *c, int axis);

// Position `pos` (0..travel: 0 the left stop for pan and the bottom stop for
// tilt) as -1..1 across the travel of `axis`, right and up positive.
double ms6_norm_pos(const Ms6Config *c, int axis, int pos);

// Read a saved position, "pan tilt", into `pos`, marking in `known` the axes
// it can vouch for: an axis with a travel and a value inside [0, travel].
// Returns how many axes are known.
int ms6_parse_pos(const Ms6Config *c, const char *line, int pos[MS6_AXES],
                  bool known[MS6_AXES]);

// Read one line of the preset file, "n pan tilt", into its number and
// position, with the axes it vouches for as ms6_parse_pos() does. False for a
// number outside 1..MS6_PRESETS or a line that vouches for no axis.
bool ms6_parse_preset(const Ms6Config *c, const char *line, int *n, int pos[MS6_AXES],
                      bool known[MS6_AXES]);

// ---- the bus seam -----------------------------------------------------------
//
// The chip is reached through these six functions and nothing else, the clock
// included, so the test can put a register-level model in place of the bus
// and run the backend on that model's own time.
typedef struct Ms6Io {
    bool (*open)(const char *device, int address);
    void (*close)(void);
    int (*read)(unsigned char reg);                       // the byte, or -1
    bool (*write)(unsigned char reg, unsigned char val);
    long long (*now_ms)(void);                            // monotonic
    void (*sleep_ms)(long ms);
} Ms6Io;

// Put `io` in place of the I2C device; NULL puts the device back. Only while
// the backend is closed.
void ms32006_set_io(const Ms6Io *io);

#endif
