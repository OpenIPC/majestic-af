// A register-level model of the AN41908A-family lens chip for
// tests/ms41908_test.c, in place of the bus (MsIo). It keeps its own
// clock: a sleep advances it and returns at once, so the stepping thread runs a
// travel of seconds in microseconds of real time.
//
// What it models: three-byte register frames, registers that read back what was
// written, and a VD_FZ pulse that starts a burst on each channel from what its
// motor register holds (PSUM units, the direction bit, the outputs bit) and its
// duty register gives the coils their current. Behind
// each channel is a motor position in PSUM units with hard stops at 0 and at the
// channel's travel; units driven into a stop are lost. A burst is taken as done
// at once.

#ifndef MAJESTIC_AF_MS41908_FAKE_H
#define MAJESTIC_AF_MS41908_FAKE_H

#include <stdbool.h>

#include "act_ms41908.h"

extern const MsIo fake_io;

// A chip with its registers cleared, the clock at 0, nothing logged, both motors
// at their positions and stops as last set.
void fake_reset(void);
void fake_device_present(bool present);
void fake_deaf(bool deaf);   // every read answers 0, as with no data line back
const char *fake_device(void);   // the spidev the backend opened

long long fake_now_us(void);

unsigned fake_reg(int reg);

// Every register write, in order.
typedef struct FakeWrite {
    unsigned char reg;
    unsigned val;
} FakeWrite;
int fake_writes(void);
FakeWrite fake_write_at(int i);

// Every VD_FZ pulse, with the units each channel was given and their way as the
// motor turned (+1 up, -1 down, 0 no burst), and the coil duty each channel took
// at it (0: outputs off).
typedef struct FakeBurst {
    int units[2];
    int dir[2];
    int duty[2];
} FakeBurst;
int fake_bursts(void);
FakeBurst fake_burst_at(int i);
void fake_forget(void);   // the writes and pulses logged so far

// The coil duty a channel carries, taken from its duty register (0x23, 0x28) at
// the last pulse: 0 while its outputs are off, or before any pulse.
int fake_duty(int ch);

// The lens behind the chip, per channel (0 AB, 1 CD): where the motor is, its
// travel (0: no stops), and whether its direction bit is wired the other way.
void fake_place(int ch, int pos);
void fake_motor(int ch, int travel, bool invert);
int fake_pos(int ch);
// Gear slack of `units` on a channel: a turn the other way moves nothing until
// that many units have turned. Starts as if the last turn was down.
void fake_backlash(int ch, int units);
int fake_lost(int ch);

// Call `fn` from inside pulse number `n` (1 = the next), after it has moved the
// motors. Used to stop a held move after a known number of bursts.
void fake_at_burst(int n, void (*fn)(void));

// Every VD_FZ pulse from now on fails: no motor turns, nothing is logged.
void fake_strobe_fails(bool fails);

// The next `skip` writes of `reg` arrive, the `n` after them fail; n < 0: all of them,
// reg < 0: of any register.
void fake_write_fails(int reg, int skip, int n);

int fake_resets(void);   // times the chip's reset was pulled

#endif
