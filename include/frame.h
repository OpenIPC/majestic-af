#pragma once
#include <stdbool.h>

// The sensor's frame clock and a focus statistic read once per frame, for a search that reads
// while the lens moves (afsweep): the core's sdk_wait_frame() and sdk_get_focus_zones().
// Available only where the core offers both.

// Whether the frame clock and the statistic can be read now. Forgets the last frame period.
bool frame_ready(void);
// Block until the next frame starts. false when the wait failed or timed out.
bool frame_wait(void);
// Microseconds between the last two frames waited for one after the other, or 0 before two
// such waits.
long frame_period_us(void);
// The focus statistic of the last finished frame: the sum of the zone grid's filter banks over
// the middle half of the grid each way, the window sdk_get_focus_value() reduces, with more of
// its low bits. False, and 0 in *v, when it cannot be read.
bool frame_fv(unsigned *v);
