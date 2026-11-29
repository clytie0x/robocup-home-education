/* Proofs about control.c, one function at a time. app_tick.c then uses these results as
 * contracts (contracts.h), which keeps each proof small enough for the solver.
 *
 * Each lemma_* is its own proof: cbmc --function lemma_body_to_wheels ... (see the Makefile).
 * Floats are checked bit for bit, IEEE 754 single precision, round to nearest, as on the
 * STM32's software float library. */
#include "../control.h"
#include "contracts.h"

float nondet_float(void);
int32_t nondet_i32(void);
int nondet_int(void);

void lemma_body_to_wheels(void)
{
    float v = nondet_float(), w = nondet_float(), track = nondet_float(), max_wheel = nondet_float();
    __CPROVER_assume(body_to_wheels_pre(v, w, track, max_wheel));
    wheel_pair out = body_to_wheels(v, w, track, max_wheel);
    __CPROVER_assert(body_to_wheels_post(v, w, max_wheel, out), "body_to_wheels keeps its contract");
    REACHED_THE_END();
}

void lemma_ramp_wheels(void)
{
    wheel_pair current = {nondet_float(), nondet_float()};
    wheel_pair target = {nondet_float(), nondet_float()};
    float accel = nondet_float(), brake = nondet_float();
    __CPROVER_assume(ramp_wheels_pre(current, target, accel, brake));
    wheel_pair out = ramp_wheels(current, target, accel, brake, CONTROL_DT);
    __CPROVER_assert(ramp_wheels_post(current, target, brake, out), "ramp_wheels keeps its contract");
    REACHED_THE_END();
}

void lemma_wheel_pi(void)
{
    pi_state s = {nondet_float()};
    pi_gains g = {nondet_float(), nondet_float(), nondet_float(), INTEGRAL_MAX_M, PWM_MAX_PCT};
    float target = nondet_float(), measured = nondet_float();
    __CPROVER_assume(wheel_pi_pre(&s, &g, target, measured));
    float pwm = wheel_pi(&s, &g, target, measured, CONTROL_DT);
    __CPROVER_assert(wheel_pi_post(&s, target, pwm), "wheel_pi keeps its contract");
    REACHED_THE_END();
}

void lemma_speed_update(void)
{
    speed_window w;
    __CPROVER_havoc_object(&w);
    float mpc = nondet_float();
    __CPROVER_assume(speed_update_pre(&w, mpc));
    float speed = speed_update(&w, nondet_i32(), mpc, CONTROL_DT);
    __CPROVER_assert(speed_update_post(&w, speed), "speed_update keeps its contract");
    REACHED_THE_END();
}
