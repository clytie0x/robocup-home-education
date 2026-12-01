/* Proof: right after power-up the invariant holds and the motors are at zero, for ANY clock and
 * ANY encoder counts. With app_message.c and app_tick.c this is the base of the induction. */
#include "../params.c"
#include "../app.c"
#include "harness.h"

int main(void)
{
    static app state;
    app *a = &state;
    g_app = a;
    __CPROVER_havoc_object(a); /* RAM holds anything at power-up */
    g_ms = nondet_u32();
    g_counts[0] = nondet_i32();
    g_counts[1] = nondet_i32();

    app_init(a);

    __CPROVER_assert(app_ok(a), "the invariant holds after power-up");
    __CPROVER_assert(a->pwm[0] == 0.0f && a->pwm[1] == 0.0f && a->ramped.left == 0.0f && a->ramped.right == 0.0f,
                     "power-up starts at zero PWM and zero target");
    __CPROVER_assert(safety_command_expired(&a->safety, nondet_u32()),
                     "no drive command is in force until the first F or B, at any time");
    REACHED_THE_END();
    return 0;
}
