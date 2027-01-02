// The lens chip model behind tests/ms41908_test.c; see ms41908_fake.h.

#include "ms41908_fake.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>

#define NREGS 64
#define MAX_WRITES 8192
#define MAX_BURSTS 4096

static pthread_mutex_t f_mu = PTHREAD_MUTEX_INITIALIZER;
static unsigned f_regs[NREGS];
static long long f_now;
static bool f_present = true;
static bool f_deaf;
static bool f_open;
static char f_dev[64];
static FakeWrite f_writes[MAX_WRITES];
static int f_nwrites;
static FakeBurst f_bursts[MAX_BURSTS];
static int f_nbursts;
static int f_pos[2], f_travel[2], f_lost[2];
static int f_duty[2];
// Gear slack per channel, in units, and how much of it the motor has taken up
// turning up (f_slack units: the last turn was up; 0: it was down).
static int f_slack[2], f_taken[2];
static bool f_invert[2];
static int f_hook_at;
static bool f_strobe_fails;
static int f_bad_reg, f_bad_skip, f_bad_n;
static int f_resets;
static void (*f_hook)(void);

void fake_reset(void) {
    pthread_mutex_lock(&f_mu);
    memset(f_regs, 0, sizeof f_regs);
    f_now = 0;
    f_nwrites = f_nbursts = 0;
    f_lost[0] = f_lost[1] = 0;
    f_duty[0] = f_duty[1] = 0;
    f_hook = NULL;
    f_hook_at = 0;
    f_strobe_fails = false;
    f_bad_n = f_resets = 0;
    f_slack[0] = f_slack[1] = f_taken[0] = f_taken[1] = 0;
    pthread_mutex_unlock(&f_mu);
}

void fake_device_present(bool present) { f_present = present; }
void fake_deaf(bool deaf) { f_deaf = deaf; }
const char *fake_device(void) { return f_dev; }

static bool fk_open(const MsBoard *b) {
    if (!f_present) return false;
    snprintf(f_dev, sizeof f_dev, "%s", b->spidev);
    f_open = true;
    return true;
}

static void fk_close(void) { f_open = false; }

static bool fk_xfer(const unsigned char tx[3], unsigned char rx[3]) {
    pthread_mutex_lock(&f_mu);
    int a = tx[0] & 0x3f;
    if (tx[0] & 0x40) {
        rx[1] = f_deaf ? 0 : f_regs[a] & 0xff;
        rx[2] = f_deaf ? 0 : f_regs[a] >> 8;
    } else if ((a == f_bad_reg || f_bad_reg < 0) && f_bad_n && f_bad_skip-- <= 0) {
        if (f_bad_n > 0) f_bad_n--;
        f_now += 50;
        pthread_mutex_unlock(&f_mu);
        return false;
    } else {
        f_regs[a] = tx[1] | tx[2] << 8;
        if (f_nwrites < MAX_WRITES) {
            f_writes[f_nwrites].reg = (unsigned char)a;
            f_writes[f_nwrites].val = f_regs[a];
            f_nwrites++;
        }
    }
    f_now += 50;
    pthread_mutex_unlock(&f_mu);
    return true;
}

static bool fk_strobe(void) {
    void (*hook)(void) = NULL;
    pthread_mutex_lock(&f_mu);
    if (f_strobe_fails) {
        f_now += 1000;
        pthread_mutex_unlock(&f_mu);
        return false;
    }
    FakeBurst b = {{0, 0}, {0, 0}, {0, 0}};
    for (int ch = 0; ch < 2; ch++) {
        unsigned v = f_regs[ch ? 0x29 : 0x24];
        int units = v & 0xff;
        f_duty[ch] = v & 0x0400 ? (int)(f_regs[ch ? 0x28 : 0x23] & 0xff) : 0;
        b.duty[ch] = f_duty[ch];
        if (!(v & 0x0400) || !units) continue;
        int dir = (!!(v & 0x0100) != f_invert[ch]) ? 1 : -1;
        // A turn the other way first takes up the slack, moving nothing.
        int eat = dir > 0 ? f_slack[ch] - f_taken[ch] : f_taken[ch];
        if (eat > units) eat = units;
        f_taken[ch] += dir * eat;
        int moved = units - eat;
        if (f_travel[ch]) {
            int room = dir > 0 ? f_travel[ch] - f_pos[ch] : f_pos[ch];
            if (room < 0) room = 0;
            if (moved > room) moved = room;
            f_lost[ch] += units - eat - moved;
        }
        f_pos[ch] += dir * moved;
        b.units[ch] = units;
        b.dir[ch] = dir;
    }
    if (f_nbursts < MAX_BURSTS) f_bursts[f_nbursts] = b;
    f_nbursts++;
    f_now += 1000;
    if (f_hook && --f_hook_at <= 0) {
        hook = f_hook;
        f_hook = NULL;
    }
    pthread_mutex_unlock(&f_mu);
    if (hook) hook();
    return true;
}

static long long fk_now_us(void) {
    pthread_mutex_lock(&f_mu);
    long long t = f_now;
    pthread_mutex_unlock(&f_mu);
    return t;
}

static void fk_sleep_us(long us) {
    pthread_mutex_lock(&f_mu);
    if (us > 0) f_now += us;
    pthread_mutex_unlock(&f_mu);
}

static bool fk_reset(const MsBoard *b) {
    (void)b;
    pthread_mutex_lock(&f_mu);
    memset(f_regs, 0, sizeof f_regs);
    f_duty[0] = f_duty[1] = 0;
    f_resets++;
    pthread_mutex_unlock(&f_mu);
    return true;
}

const MsIo fake_io = {
    .open = fk_open,
    .close = fk_close,
    .xfer = fk_xfer,
    .strobe = fk_strobe,
    .now_us = fk_now_us,
    .sleep_us = fk_sleep_us,
    .reset = fk_reset,
};

long long fake_now_us(void) { return fk_now_us(); }

unsigned fake_reg(int reg) {
    pthread_mutex_lock(&f_mu);
    unsigned v = f_regs[reg & 0x3f];
    pthread_mutex_unlock(&f_mu);
    return v;
}

int fake_writes(void) {
    pthread_mutex_lock(&f_mu);
    int n = f_nwrites;
    pthread_mutex_unlock(&f_mu);
    return n;
}

FakeWrite fake_write_at(int i) {
    pthread_mutex_lock(&f_mu);
    FakeWrite w = i >= 0 && i < f_nwrites ? f_writes[i] : (FakeWrite){0xff, 0};
    pthread_mutex_unlock(&f_mu);
    return w;
}

int fake_bursts(void) {
    pthread_mutex_lock(&f_mu);
    int n = f_nbursts;
    pthread_mutex_unlock(&f_mu);
    return n;
}

FakeBurst fake_burst_at(int i) {
    pthread_mutex_lock(&f_mu);
    FakeBurst b = i >= 0 && i < f_nbursts && i < MAX_BURSTS ? f_bursts[i]
                                                           : (FakeBurst){{0, 0}, {0, 0}, {0, 0}};
    pthread_mutex_unlock(&f_mu);
    return b;
}

void fake_forget(void) {
    pthread_mutex_lock(&f_mu);
    f_nwrites = f_nbursts = 0;
    pthread_mutex_unlock(&f_mu);
}

int fake_duty(int ch) {
    pthread_mutex_lock(&f_mu);
    int d = f_duty[ch];
    pthread_mutex_unlock(&f_mu);
    return d;
}

void fake_place(int ch, int pos) {
    pthread_mutex_lock(&f_mu);
    f_pos[ch] = pos;
    f_lost[ch] = 0;
    pthread_mutex_unlock(&f_mu);
}

void fake_backlash(int ch, int units) {
    pthread_mutex_lock(&f_mu);
    f_slack[ch] = units;
    f_taken[ch] = 0;
    pthread_mutex_unlock(&f_mu);
}

void fake_motor(int ch, int travel, bool invert) {
    pthread_mutex_lock(&f_mu);
    f_travel[ch] = travel;
    f_invert[ch] = invert;
    pthread_mutex_unlock(&f_mu);
}

int fake_pos(int ch) {
    pthread_mutex_lock(&f_mu);
    int p = f_pos[ch];
    pthread_mutex_unlock(&f_mu);
    return p;
}

int fake_lost(int ch) {
    pthread_mutex_lock(&f_mu);
    int n = f_lost[ch];
    pthread_mutex_unlock(&f_mu);
    return n;
}

void fake_write_fails(int reg, int skip, int n) {
    pthread_mutex_lock(&f_mu);
    f_bad_reg = reg;
    f_bad_skip = skip;
    f_bad_n = n;
    pthread_mutex_unlock(&f_mu);
}

int fake_resets(void) {
    pthread_mutex_lock(&f_mu);
    int n = f_resets;
    pthread_mutex_unlock(&f_mu);
    return n;
}

void fake_strobe_fails(bool fails) {
    pthread_mutex_lock(&f_mu);
    f_strobe_fails = fails;
    pthread_mutex_unlock(&f_mu);
}

void fake_at_burst(int n, void (*fn)(void)) {
    pthread_mutex_lock(&f_mu);
    f_hook_at = n;
    f_hook = fn;
    pthread_mutex_unlock(&f_mu);
}
