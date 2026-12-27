// A register-level model of the MS32006 for tests/ms32006_test.c, in place of
// the I2C device (Ms6Io). It keeps its own clock: a transfer costs a quarter
// of a millisecond, a sleep advances the clock and returns at once, and a
// count takes the time its period says. So the backend's stepping thread runs
// a move of seconds in microseconds of real time, and every write carries the
// model time it was made at.
//
// What it models is what was seen on a camera: one register per transfer, the
// reset, the GO bits that clear themselves, the one count an indexer queues
// behind the one it runs, the status and counter registers,
// the coil bits, and a chip with no reference clock that keeps what is written
// and runs nothing. What it adds for the tests is said where it is added.

#ifndef MAJESTIC_AF_MS32006_FAKE_H
#define MAJESTIC_AF_MS32006_FAKE_H

#include <stdbool.h>

#include "act_ms32006.h"

extern const Ms6Io fake_io;

// A chip just powered, its clock present, the model time at 0, nothing logged.
void fake_reset(void);
// The reference clock. Without it a GO bit reads back clear and nothing runs;
// the status registers read 0x00 from the next reset on.
void fake_clock(bool present);
// Whether the I2C device can be opened at all.
void fake_device_present(bool present);
bool fake_is_open(void);
const char *fake_device(void);
int fake_address(void);

long long fake_now_us(void);
long long fake_now_ms(void);
void fake_advance_ms(long ms);
// Call `fn` once, from whichever thread moves the clock past `ms`.
void fake_at_ms(long long ms, void (*fn)(void));

unsigned char fake_reg(int reg);
void fake_poke(int reg, unsigned char val);

// Every register write, in order.
typedef struct FakeWrite {
    unsigned char reg, val;
    long long us;
} FakeWrite;
int fake_writes(void);
FakeWrite fake_write_at(int i);
void fake_forget(void);   // the writes, runs and pulses logged so far

// Every count the chip ran (a GO with a count of zero is not one).
typedef struct FakeRun {
    int axis, dir_bit, count, period;
    long long start_us, end_us;
    bool stalled;
} FakeRun;
int fake_runs(void);
FakeRun fake_run_at(int i);
int fake_run_hz(FakeRun r);

// Every time a coil bit was set, and when it was cleared (-1: still set).
typedef struct FakePulse {
    unsigned char bit;
    long long on_us, off_us;
} FakePulse;
int fake_pulses(void);
FakePulse fake_pulse_at(int i);

// Things that must never happen: both coil bits at once, a coil bit set while
// a motor runs, a GO for an indexer that already has a count queued (it would
// replace that one), an indexer switched off while it is stepping.
bool fake_coil_both(void);
bool fake_coil_while_running(void);
bool fake_go_while_full(void);
bool fake_off_while_running(void);

// Whether the outputs of `axis` carry current. A GO energises them when the
// arm register has its arm bit set, with a count or without one, and switches
// them off when it is clear. A reset leaves them as they were, since nothing
// seen on a camera says what it does to them. fake_energise() leaves an axis
// armed and its outputs on, as a run killed mid-move would.
bool fake_holding(int axis);
void fake_energise(int axis);

// The head behind the chip, for the tests alone: where it is (pan 0 the left
// stop, tilt 0 the bottom), and the stops it cannot pass (0: none).
void fake_place(int pan, int tilt);
void fake_stops(int pan_travel, int tilt_travel);
int fake_head(int axis);
// A motor that stalls when started from rest above `hz`, or pushed more than
// 175 steps per second faster than its last segment: it then runs its count
// in the registers and the head stays where it is.
void fake_stall_above(int axis, int hz);

// Faults. The bus fails every transfer after `transfers` more (-1: never). A
// stuck chip never ends a count.
void fake_fail_after(int transfers);
// One transfer fails and the bus works again: the next one made while a count
// runs. And the next `n` writes of 0 to an arm register fail.
void fake_fail_once_running(void);
void fake_fail_arm_clears(int n);
void fake_stick(int axis);
// Over temperature: the status says so, and counts run with the head standing.
void fake_heat(bool on);
// Every count takes `pct` percent of the time its period says (100: as it
// says), as a chip whose clock runs slow would.
void fake_late(int pct);

#endif
