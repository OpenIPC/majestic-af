// The actuator registry: map ptz.actuator to a backend.

#include "actuator.h"

#include <stddef.h>
#include <string.h>

extern const Actuator act_uart;      // src/act_uart.c — Pelco / XiongMai over a tty
extern const Actuator act_anjoy;     // src/act_uart.c — the same tty, plus the board's statistics
extern Actuator act_ms41908;         // src/act_ms41908.c — MS41908M SPI stepper (its focus travel is set at open)
extern const Actuator act_gpiostep;  // src/act_gpiostep.c — GPIO pan/tilt steppers
extern const Actuator act_kmotor;    // src/act_kmotor.c — Xiongmai V200 /dev/motor heads
extern const Actuator act_visca;     // src/act_visca.c — Sony VISCA lens MCU over a tty
#ifdef HAVE_ACT_MOTORSD
extern const Actuator act_motorsd;   // src/act_motorsd.c — motorsd Unix socket daemon
#endif
extern const Actuator act_ms32006;   // src/act_ms32006.c, MS32006 pan/tilt steppers and IR-cut coil on I2C

// Every value the key may take, the backend that serves it, and its word on
// the settings page. Adding a driver is a row here: the core asks for this
// list ("schema") and offers what it is told, so nothing in majestic changes.
// The first three rows are one transport; it picks the exact protocol at open().
static const struct {
    ActuatorChoice choice;
    const Actuator *act;
} choices[] = {
    {{"pelco-xm", "XiongMai lens MCU (UART)"}, &act_uart},
    {{"pelco-d", "Pelco-D (UART)"}, &act_uart},
    {{"anjoy", "Anjoy MC800S lens board (UART)"}, &act_anjoy},
    {{"ms41908", "MS41908 lens stepper (SPI)"}, &act_ms41908},
    {{"gpiostep", "GPIO pan/tilt steppers"}, &act_gpiostep},
    {{"kmotor", "Xiongmai V200 pan/tilt motor driver"}, &act_kmotor},
    {{"visca", "Sony VISCA lens MCU (UART)"}, &act_visca},
#ifdef HAVE_ACT_MOTORSD
    {{"motorsd", "Shared motor daemon (motorsd)"}, &act_motorsd},
#endif
    {{"ms32006", "MS32006 pan/tilt and IR-cut (I2C)"}, &act_ms32006},
};

const ActuatorChoice *actuator_choice(unsigned i) {
    return i < sizeof choices / sizeof *choices ? &choices[i].choice : NULL;
}

const Actuator *actuator_select(const char *name) {
    for (size_t i = 0; name && i < sizeof choices / sizeof *choices; i++) {
        if (!strcmp(name, choices[i].choice.name)) {
            return choices[i].act;
        }
    }
    // Empty and anything unknown resolve to the UART family (what the key has
    // always meant); the exact protocol is picked inside that backend at open().
    return &act_uart;
}

bool actuator_names_other(const char *name) {
    for (size_t i = 0; name && i < sizeof choices / sizeof *choices; i++) {
        if (!strcmp(name, choices[i].choice.name)) {
            return choices[i].act != &act_uart && choices[i].act != &act_anjoy;
        }
    }
    return false;   // unknown resolves to the UART family (actuator_select)
}

// The heads: only backends that carry pan/tilt. pelco-xm is not one -- it is
// the XiongMai zoom block's wire. The UART backend picks pelco-d from ptz.head
// itself at open() when ptz.actuator names no UART protocol (act_uart.c). Day
// and night go to a head only where it declares ircut_follows_night (motion.c,
// head_carries()): the MS32006 does, a Pelco-D base does not.
static const struct {
    ActuatorChoice choice;
    const Actuator *act;
} heads[] = {
    {{"none", "No pan/tilt head"}, NULL},
    {{"pelco-d", "Pelco-D (UART)"}, &act_uart},
    {{"ms32006", "MS32006 pan/tilt and IR-cut (I2C)"}, &act_ms32006},
    // a Xiongmai V200 head on /dev/motor, beside a lens on its own wire
    {{"kmotor", "Xiongmai V200 pan/tilt motor driver"}, &act_kmotor},
};

const ActuatorChoice *actuator_head_choice(unsigned i) {
    return i < sizeof heads / sizeof *heads ? &heads[i].choice : NULL;
}

bool actuator_head_own_port(const char *head_port, const char *port) {
    if (!head_port || !*head_port) {
        return false;
    }
    return strcmp(head_port, port && *port ? port : "/dev/ttyAMA0") != 0;
}

const Actuator *actuator_select_head(const char *name, const Actuator *lens,
                                     bool own_port, const char **why) {
    if (why) {
        *why = NULL;
    }
    const Actuator *head = NULL;
    for (size_t i = 0; name && i < sizeof heads / sizeof *heads; i++) {
        if (!strcmp(name, heads[i].choice.name)) {
            head = heads[i].act;
        }
    }
    if (!head) {
        return NULL;   // none, empty or unknown: no head, as before ptz.head existed
    }
    if (head == lens) {
        if (why) {
            *why = "it is the lens's own transport";
        }
        return NULL;
    }
    if (head == &act_uart && lens && lens->line && !own_port) {
        // Both would open ptz.port and speak two protocols down one wire. A
        // head on another bus (I2C) shares nothing with a serial lens.
        if (why) {
            *why = "the lens is on ptz.port itself";
        }
        return NULL;
    }
    if (lens && lens->has(PTZ_LEFT)) {
        if (why) {
            *why = "the lens already pans";
        }
        return NULL;
    }
    return head;
}
