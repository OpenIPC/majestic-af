// kmotor backend — the pure, hardware-free helpers, exposed so the unit test
// (tests/kmotor_test.c) can pin the verb and speed mapping and the position
// arithmetic without a camera. The transport (/dev/motor) stays private to
// src/act_kmotor.c, which starts no thread: the driver steps the coils itself.
//
// The device is the Xiongmai V200 series' pan/tilt motor driver: the vendor's
// kmotor.ko, or OpenIPC/openxiongmai's open_motor.ko (drivers/xm_v200_motor),
// which keeps its ioctls, its text commands and its module parameters. The
// driver steps the coils itself from a hardware timer; one ioctl starts a
// move that runs until a stop or the end of the travel.

#ifndef MAJESTIC_AF_ACT_KMOTOR_H
#define MAJESTIC_AF_ACT_KMOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "proto.h"

#define KM_DEV "/dev/motor"

// The driver's ABI, restated from drivers/xm_v200_motor: commands go in as
// {cmd, a1..a5}; status and info come back as six words.
struct km_cmd {
    uint32_t c;
    uint32_t a[5];
};
#define KM_IOC_CMD 0x40184d01u     // struct km_cmd in
#define KM_IOC_STATUS 0x80184d02u  // {action, x pos, y pos, x flags, y flags, 0} out
#define KM_IOC_INFO 0x80184d03u    // {action, x max, y max, degrees, 0, 0} out

// Command codes: the four directions are bits, a diagonal is two of them.
enum {
    KM_LEFT = 1,
    KM_RIGHT = 2,
    KM_UP = 4,
    KM_DOWN = 8,
    KM_STOP = 0x12,
    KM_TEST = 0x13,  // the end-to-end sweep: both axes into their low ends, then
                     // the middle. Blocks until it is over.
};
#define KM_IDLE 0xffffu  // the action while nothing moves

// The driver's own speed scale, 0..17 per axis, and the rate a verb with no
// speed asks for (xm-kmotor's default).
#define KM_SPEED_MAX 17
#define KM_SPEED_DEFAULT 5

// The command for a motion verb, or 0 for one the head does not carry.
// PTZ_STOP is KM_STOP.
uint32_t km_verb_cmd(enum PtzVerb v);

// A motion.c speed (1..63, 63 the head's top rate; 0 its default) on the
// driver's 0..17 scale.
uint32_t km_speed(int speed);

// The command a verb at a speed becomes: both axes get the same speed, which
// the driver ignores on an axis the command does not move. False for a verb
// the head does not carry.
bool km_make_cmd(enum PtzVerb v, int speed, struct km_cmd *out);

// One axis's position from the driver's count (0 at the left or bottom end,
// `max` at the right or top) as -1..1, right and up positive. False when the
// travel is not known (max 0) or the count is outside it.
bool km_norm_pos(uint32_t pos, uint32_t max, double *out);

#endif
