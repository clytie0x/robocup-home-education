/* Proof: handling ONE message keeps every rule, from ANY state for which app_ok() holds, for
 * ANY message the parser can produce (parser_step.c proves which ones those are), at ANY
 * clock value. app_poll_uart is exactly a loop of parser_feed and this step. */
#include "../params.c"
#include "../app.c"
#include "harness.h"

int main(void)
{
    static app state;
    app *a = &state;
    g_app = a;
    any_state(a);
    g_ms = nondet_u32();
    message m;
    any_message(&m);
    const app before = *a;

    handle(a, &m);

    __CPROVER_assert(app_ok(a), "a message keeps the invariant");
    __CPROVER_assert(g_pwm_calls == 0, "a message never drives the motors itself (only a tick does)");
    __CPROVER_assert(a->ramped.left == before.ramped.left && a->ramped.right == before.ramped.right &&
                     a->pwm[0] == before.pwm[0] && a->pwm[1] == before.pwm[1],
                     "a message never jumps the wheel targets or the PWM (changes go through the ramp)");
    if (m.kind != MSG_STOP) {
        __CPROVER_assert((a->safety.faults & before.safety.faults) == before.safety.faults,
                         "only S# clears an encoder fault");
    }
    if (m.kind == MSG_DRIVE && before.safety.faults) {
        __CPROVER_assert(a->cmd_v == before.cmd_v && a->cmd_w == before.cmd_w &&
                         a->safety.last_drive_ms == before.safety.last_drive_ms,
                         "a drive command is ignored while a fault holds the motors");
    }
    if (m.kind != MSG_DRIVE) {
        __CPROVER_assert(a->safety.last_drive_ms == before.safety.last_drive_ms &&
                         a->safety.driven_since_boot == before.safety.driven_since_boot,
                         "only F or B keeps the command alive (O#, E#, K#, junk do not)");
    }
    if (m.kind == MSG_STOP) {
        __CPROVER_assert(a->cmd_v == 0.0f && a->cmd_w == 0.0f && a->safety.faults == 0u, "S# zeroes the command");
    }
    if (m.kind == MSG_MAX_SPEED) {
        __CPROVER_assert(memcmp(&a->p, &before.p, sizeof a->p) == 0, "M# never changes a tuning value");
    }
    if (m.kind == MSG_PARAM_SET && memcmp(&a->p, &before.p, sizeof a->p) != 0) {
        param_result again = params_set(&state.p, m.name, m.value); /* idempotent: the same value */
        __CPROVER_assert(again == PARAM_OK, "K# changes a value only when it is accepted");
    }
    if (m.kind != MSG_PARAM_SET) {
        __CPROVER_assert(memcmp(&a->p, &before.p, sizeof a->p) == 0, "only K# changes a tuning value");
    }
    if (g_bootloader_calls) {
        __CPROVER_assert(m.kind == MSG_BOOTLOADER || m.kind == MSG_BOOTLOADER_FORCE, "only U# starts the bootloader");
        __CPROVER_assert(m.kind == MSG_BOOTLOADER_FORCE || (abs_f(a->measured[0]) < FAULT_MIN_SPEED_MPS &&
                                                           abs_f(a->measured[1]) < FAULT_MIN_SPEED_MPS),
                         "U# (not forced) starts the bootloader only with both wheels still");
    }
    REACHED_THE_END();
    return 0;
}
