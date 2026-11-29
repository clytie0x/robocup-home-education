/* Proof: ONE control tick keeps every rule, from ANY state for which app_ok() holds, with ANY
 * encoder counts and ANY clock value.
 *
 * control.c's functions are replaced here by their contracts (contracts.h): each stand-in
 * checks the function's _pre on the real arguments, then returns any result its _post allows.
 * control_lemmas.c proves the real functions keep those contracts, so this is sound, and it
 * keeps the float arithmetic out of this proof. odom_update writes only the pose, which no
 * rule depends on, so its stand-in changes the pose to anything. safety.c is the real one. */
#include "../params.c"
#include "../app.c"
#include "harness.h"

/* ---- control.c and odom.c as contracts ---- */

wheel_pair body_to_wheels(float v, float w, float track, float max_wheel)
{
    __CPROVER_assert(body_to_wheels_pre(v, w, track, max_wheel), "body_to_wheels gets what its contract needs");
    wheel_pair out = {nondet_float(), nondet_float()};
    __CPROVER_assume(body_to_wheels_post(v, w, max_wheel, out));
    return out;
}

wheel_pair ramp_wheels(wheel_pair current, wheel_pair target, float accel, float brake, float dt)
{
    __CPROVER_assert(ramp_wheels_pre(current, target, accel, brake) && dt == CONTROL_DT,
                     "ramp_wheels gets what its contract needs");
    wheel_pair out = {nondet_float(), nondet_float()};
    __CPROVER_assume(ramp_wheels_post(current, target, brake, out));
    return out;
}

float wheel_pi(pi_state *s, const pi_gains *g, float target, float measured, float dt)
{
    __CPROVER_assert(wheel_pi_pre(s, g, target, measured) && dt == CONTROL_DT, "wheel_pi gets what its contract needs");
    s->integral = nondet_float();
    float pwm = nondet_float();
    __CPROVER_assume(wheel_pi_post(s, target, pwm));
    return pwm;
}

void speed_init(speed_window *w)
{
    w->newest = 0;
    w->filled = 0;
}

float speed_update(speed_window *w, int32_t counts, float meters_per_count, float dt)
{
    (void)counts;
    __CPROVER_assert(speed_update_pre(w, meters_per_count) && dt == CONTROL_DT,
                     "speed_update gets what its contract needs");
    /* not __CPROVER_havoc_object(w): that would change the whole app that w lies in */
    for (int i = 0; i < SPEED_WINDOW_TICKS + 1; i++) {
        w->counts[i] = nondet_i32();
    }
    w->newest = nondet_int();
    w->filled = nondet_int();
    float speed = nondet_float();
    __CPROVER_assume(speed_update_post(w, speed));
    return speed;
}

void odom_reset(odom_pose *p)
{
    p->x = p->y = p->th = 0.0f;
}

void odom_update(odom_pose *p, int32_t d_left, int32_t d_right, float mpc_left, float mpc_right, float track,
                 uint32_t t_ms)
{
    (void)d_left, (void)d_right, (void)mpc_left, (void)mpc_right, (void)track;
    p->x = nondet_float();
    p->y = nondet_float();
    p->th = nondet_float();
    p->t_ms = t_ms;
}

int main(void)
{
    static app state;
    app *a = &state;
    g_app = a;
    any_state(a);
    g_ms = nondet_u32();
    g_counts[0] = nondet_i32();
    g_counts[1] = nondet_i32();
    const app before = *a;
    int stopping = safety_command_expired(&before.safety, g_ms) || (before.cmd_v == 0.0f && before.cmd_w == 0.0f);

    app_tick(a);

    __CPROVER_assert(app_ok(a), "a tick keeps the invariant");
    __CPROVER_assert(g_pwm_calls == 1, "every tick sends the PWM once");
    __CPROVER_assert(g_pwm_out[0] == LEFT_MOTOR_SIGN * a->pwm[0] && g_pwm_out[1] == RIGHT_MOTOR_SIGN * a->pwm[1],
                     "the PWM sent is the PWM recorded");
    __CPROVER_assert(a->cmd_v == before.cmd_v && a->cmd_w == before.cmd_w && memcmp(&a->p, &before.p, sizeof a->p) == 0,
                     "a tick never changes the command or a tuning value");
    if (a->safety.faults) {
        __CPROVER_assert(a->pwm[0] == 0.0f && a->pwm[1] == 0.0f, "a fault found in this tick stops both motors in it");
    }
    if (stopping) {
        /* The Pi silent for COMMAND_TIMEOUT_MS, or S#: the ramp heads for zero. With
         * ramp_wheels_post this means neither target speeds up, the faster one drops by at least
         * SLOWEST_BRAKE_MPS2 * CONTROL_DT per tick and lands on exactly zero, and then: */
        __CPROVER_assert(abs_f(a->ramped.left) <= abs_f(before.ramped.left) &&
                         abs_f(a->ramped.right) <= abs_f(before.ramped.right),
                         "stopping, neither wheel target ever speeds up");
        if (a->ramped.left == 0.0f && a->ramped.right == 0.0f) {
            __CPROVER_assert(a->pwm[0] == 0.0f && a->pwm[1] == 0.0f, "stopped, the PWM is exactly zero");
        }
    }
    REACHED_THE_END();
    return 0;
}
