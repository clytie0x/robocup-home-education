/* The requirements as numbers, and a contract for each control.c function: what it needs
 * (_pre) and what it promises (_post).
 *
 * control_lemmas.c proves each function keeps its contract. app_tick.c then proves the
 * whole tick with the functions replaced by their contracts, which is sound because the
 * contracts are proved, and app_tick.c checks every _pre it relies on. */
#ifndef PROOF_CONTRACTS_H
#define PROOF_CONTRACTS_H

#include <stdint.h>

#include "../config.h"
#include "../control.h"

/* ---- The requirements. Change one only on purpose. ----
 *
 * The fastest wheel speed the firmware may ever ask for, whatever the Pi sends. Written as
 * a number, not read from params.c, so raising Kvmax's bound there makes the proof fail
 * until someone decides to raise this too. */
#define SAFE_WHEEL_SPEED_MPS 0.20f
/* The slowest stop the firmware may make: Kbrake's lower bound in params.c. */
#define SLOWEST_BRAKE_MPS2 0.25f
/* The largest number a drive or M message can carry: three digits over 100. */
#define MESSAGE_SPEED_MAX 9.99f
/* Float rounding: body_to_wheels scales both wheels by max_wheel / biggest, and that can land
 * one float step (ulp) above max_wheel. A check of all 3 996 001 drive messages the protocol
 * can carry found it for 12 % of them at a 0.12 m/s cap, never more than 1 ulp (1.5e-8 m/s
 * at 0.20). So the proven cap is "max_wheel plus at most 2 ulps": 1 + 2.5e-7 covers 2 ulps
 * (one ulp is at most 2^-23 = 1.2e-7 of the value). */
#define CAP_SLACK (1.0f + 2.5e-7f)
/* Below 1e-38 floats are subnormal and one ulp is no longer a share of the value. No message
 * can set a cap that small (the smallest is 1e-9), but the proof tries every float, so it
 * also allows this absolute step; at any real cap it vanishes in the rounding. */
#define TINY_SLACK 1e-30f
/* The speed the wheel targets are proven to stay within: 0.20 m/s plus 2 ulps. */
#define SAFE_LIMIT_MPS (SAFE_WHEEL_SPEED_MPS * CAP_SLACK)
/* A measured wheel speed is bounded: a 32-bit count change, at most 30 um per count
 * (params.c), over one tick. Anything an encoder can report, glitches included. */
#define MEASURED_SPEED_MAX 2e7f

/* Built with -DCANARY, every proof must FAIL at this line: it shows the end of the harness is
 * reachable, so the assumptions above are not contradictory (a proof under contradictory
 * assumptions passes for nothing). make proofs-canary checks it. */
#ifdef CANARY
#define REACHED_THE_END() __CPROVER_assert(0, "canary: the end of the proof is reachable")
#else
#define REACHED_THE_END() ((void)0)
#endif

static inline float abs_f(float x)
{
    return x < 0.0f ? -x : x;
}

/* |x| <= limit; false for NaN, so "within" also means "is a number". */
static inline int within(float x, float limit)
{
    return x >= -limit && x <= limit;
}

static inline int between(float x, float low, float high)
{
    return x >= low && x <= high;
}

static inline int flag(int x)
{
    return x == 0 || x == 1;
}

/* ---- body_to_wheels ---- */

static inline int body_to_wheels_pre(float v, float w, float track, float max_wheel)
{
    return within(v, MESSAGE_SPEED_MAX) && within(w, MESSAGE_SPEED_MAX) && between(track, 0.20f, 0.40f) &&
           between(max_wheel, 0.0f, SAFE_WHEEL_SPEED_MPS);
}

/* Neither wheel passes max_wheel (plus the rounding above), and no command means no motion. */
static inline int body_to_wheels_post(float v, float w, float max_wheel, wheel_pair out)
{
    float cap = max_wheel * CAP_SLACK + TINY_SLACK;
    int capped = within(out.left, cap) && within(out.right, cap);
    int still = !(v == 0.0f && w == 0.0f) || (out.left == 0.0f && out.right == 0.0f);
    return capped && still;
}

/* ---- ramp_wheels ---- */

static inline int ramp_wheels_pre(wheel_pair current, wheel_pair target, float accel, float brake)
{
    return within(current.left, SAFE_LIMIT_MPS) && within(current.right, SAFE_LIMIT_MPS) &&
           within(target.left, SAFE_LIMIT_MPS) && within(target.right, SAFE_LIMIT_MPS) &&
           between(accel, 0.05f, 1.0f) && between(brake, SLOWEST_BRAKE_MPS2, 1.5f);
}

static inline float faster(wheel_pair p)
{
    float l = abs_f(p.left), r = abs_f(p.right);
    return l > r ? l : r;
}

/* The ramp never leaves the safe speed. Heading for zero, neither wheel speeds up, the faster
 * one drops by at least one slowest brake step per tick, and within one step it lands on
 * exactly zero. So from the safe speed a stop takes at most
 * SAFE_WHEEL_SPEED_MPS / (SLOWEST_BRAKE_MPS2 * CONTROL_DT) = 160 ticks (0.8 s). */
static inline int ramp_wheels_post(wheel_pair current, wheel_pair target, float brake, wheel_pair out)
{
    int safe = within(out.left, SAFE_LIMIT_MPS) && within(out.right, SAFE_LIMIT_MPS);
    if (!(target.left == 0.0f && target.right == 0.0f)) {
        return safe;
    }
    float step = brake * CONTROL_DT;
    int slower = abs_f(out.left) <= abs_f(current.left) && abs_f(out.right) <= abs_f(current.right);
    int zero = out.left == 0.0f && out.right == 0.0f;
    int progress = zero || faster(out) <= faster(current) - SLOWEST_BRAKE_MPS2 * CONTROL_DT * 0.999f;
    int lands = faster(current) > step || zero;
    return safe && slower && progress && lands;
}

/* ---- wheel_pi ---- */

static inline int wheel_pi_pre(const pi_state *s, const pi_gains *g, float target, float measured)
{
    return within(s->integral, INTEGRAL_MAX_M) && between(g->kff, 0.0f, 2000.0f) && between(g->kp, 0.0f, 1500.0f) &&
           between(g->ki, 0.0f, 6000.0f) && g->integral_max == INTEGRAL_MAX_M && g->pwm_max == PWM_MAX_PCT &&
           within(target, SAFE_LIMIT_MPS) && within(measured, MEASURED_SPEED_MAX);
}

/* The duty is a number from -100 to +100 %, the integral stays bounded, and a zero target
 * gives exactly zero duty and forgets the integral (a parked base never creeps). */
static inline int wheel_pi_post(const pi_state *s, float target, float pwm)
{
    int bounded = within(pwm, PWM_MAX_PCT) && within(s->integral, INTEGRAL_MAX_M);
    int parked = target != 0.0f || (pwm == 0.0f && s->integral == 0.0f);
    return bounded && parked;
}

/* ---- speed_update ---- */

static inline int speed_window_ok(const speed_window *w)
{
    return w->newest >= 0 && w->newest <= SPEED_WINDOW_TICKS && w->filled >= 0 &&
           w->filled <= SPEED_WINDOW_TICKS + 1;
}

static inline int speed_update_pre(const speed_window *w, float meters_per_count)
{
    return speed_window_ok(w) && meters_per_count > 0.0f && meters_per_count <= 3.1e-5f;
}

static inline int speed_update_post(const speed_window *w, float speed)
{
    return speed_window_ok(w) && w->filled >= 1 && within(speed, MEASURED_SPEED_MAX);
}

#endif
