/* What the proofs check about the whole firmware, in one place. Read this with contracts.h:
 * every claim the proofs make is a line in one of the two.
 *
 * The proofs are inductive. Each harness starts from ANY state for which app_ok() holds (CBMC
 * tries every value at once), takes ONE step with ANY input, and checks app_ok() again.
 * app_init.c shows app_ok() holds after power-up. Together that covers every run of any
 * length, not only the short runs a test can try.
 *
 * Included after ../params.c, so its static parameter table is in scope. */
#ifndef PROOF_INVARIANTS_H
#define PROOF_INVARIANTS_H

#include <stdint.h>

#include "../app.h"
#include "../protocol.h"
#include "../safety.h"
#include "contracts.h"

/* ---- A message the parser can produce (proved in parser_step.c, assumed by app_message.c) ---- */

static int name_ok(const char *name)
{
    for (int i = 0; i < PARAM_NAME_MAX; i++) {
        char c = name[i];
        if (c == '\0') {
            return i >= 1;
        }
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) {
            return 0;
        }
    }
    return 0; /* no NUL inside the buffer */
}

static int message_ok(const message *m)
{
    switch (m->kind) {
    case MSG_DRIVE:
        return within(m->v_mps, MESSAGE_SPEED_MAX) && within(m->w_radps, MESSAGE_SPEED_MAX);
    case MSG_MAX_SPEED:
        return between(m->max_speed_mps, 0.0f, MESSAGE_SPEED_MAX);
    case MSG_PARAM_GET:
        return name_ok(m->name);
    case MSG_PARAM_SET:
        /* at most 9 digits, so the value is a number below 1e9 */
        return name_ok(m->name) && within(m->value, 1e9f);
    case MSG_STOP:
    case MSG_ODOM:
    case MSG_POSE:
    case MSG_RESET:
    case MSG_ENCODERS:
    case MSG_BOOTLOADER:
    case MSG_BOOTLOADER_FORCE:
    case MSG_VERSION:
    case MSG_DIAG:
    case MSG_PARAM_BAD:
        return 1;
    }
    return 0;
}

static int parser_ok(const parser *p)
{
    return p->length >= 0 && p->length <= PROTOCOL_MAX_MESSAGE && flag(p->broken);
}

/* ---- The firmware's state between two steps ---- */

/* Every tuning value inside its bounds in params.c's table, and the switch 0 or 1. */
static int params_ok(const params *p)
{
    for (unsigned i = 0; i < sizeof TABLE / sizeof TABLE[0]; i++) {
        float v = *(const float *)((const char *)p + TABLE[i].offset);
        if (!between(v, TABLE[i].low, TABLE[i].high)) {
            return 0;
        }
    }
    return p->brake_at_zero == 0.0f || p->brake_at_zero == 1.0f;
}

static int app_ok(const app *a)
{
    const safety_state *s = &a->safety;
    int ok = parser_ok(&a->rx) && params_ok(&a->p);
    ok = ok && within(a->cmd_v, MESSAGE_SPEED_MAX) && within(a->cmd_w, MESSAGE_SPEED_MAX);
    ok = ok && between(a->max_speed, 0.0f, MESSAGE_SPEED_MAX);
    /* The requirement: the wheel targets never pass the safe speed (plus float rounding). */
    ok = ok && within(a->ramped.left, SAFE_LIMIT_MPS) && within(a->ramped.right, SAFE_LIMIT_MPS);
    for (int i = 0; i < 2; i++) {
        ok = ok && within(a->pwm[i], PWM_MAX_PCT) && within(a->pi[i].integral, INTEGRAL_MAX_M);
        ok = ok && speed_window_ok(&a->speed[i]) && a->speed[i].filled >= 1;
        ok = ok && flag(s->suspect[i]);
    }
    ok = ok && flag(s->driven_since_boot) && (s->faults & ~FAULT_FLAGS) == 0u;
    /* A fault holds both motors at zero, at once (no ramp). */
    ok = ok && (s->faults == 0u || (a->pwm[0] == 0.0f && a->pwm[1] == 0.0f && a->ramped.left == 0.0f &&
                                    a->ramped.right == 0.0f));
    return ok;
}

#endif
