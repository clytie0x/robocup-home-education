/* The two lemmas CBMC has not finished proving (README.md), sampled instead: random floats from the
 * whole domain each contract allows, subnormals and edge values included, through the same
 * contracts.h the proofs use. Evidence, not a proof: a sample can miss a rare case.
 *
 * Built with -ffp-contract=off, so the laptop does not fuse a multiply and an add into one rounding:
 * the STM32F103 has no FPU, and its soft-float library rounds every operation on its own.
 * Usage: sample_lemmas [samples]   (default 10 million; run.py runs it) */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#include "contracts.h"
static uint64_t s = 88172645463325252ull;
static uint32_t rnd(void) { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (uint32_t)s; }
static float any_bits(void) { uint32_t u = rnd(); float f; memcpy(&f, &u, 4); return f; }
/* a float in [lo, hi]: half uniform, a quarter raw bits (subnormals, tiny), a quarter edge values */
static float in(float lo, float hi) {
  uint32_t pick = rnd() % 8; float f;
  if (pick < 4) f = lo + (hi - lo) * (float)((double)rnd() / 4294967296.0);
  else if (pick < 6) { do f = any_bits(); while (!(f >= lo && f <= hi)); }
  else { float e[] = {lo, hi, 0.0f, -0.0f, 1e-45f, -1e-45f, 1.17549435e-38f, hi * 0.999999f}; f = e[rnd() % 8]; if (!(f >= lo && f <= hi)) f = lo; }
  return f;
}
int main(int argc, char **argv) {
  long n = argc > 1 ? atol(argv[1]) : 10000000L;
  long bad_b = 0, bad_r = 0, stop_cases = 0;
  for (long i = 0; i < n; i++) {
    float v = in(-MESSAGE_SPEED_MAX, MESSAGE_SPEED_MAX), w = in(-MESSAGE_SPEED_MAX, MESSAGE_SPEED_MAX);
    float track = in(0.20f, 0.40f), cap = in(0.0f, SAFE_WHEEL_SPEED_MPS);
    if (rnd() % 4 == 0) { v = (int)(rnd() % 1999 - 999) / 100.0f; w = (int)(rnd() % 1999 - 999) / 100.0f; }
    if (rnd() % 4 == 0) v = w = 0.0f;
    wheel_pair o = body_to_wheels(v, w, track, cap);
    if (!body_to_wheels_post(v, w, cap, o)) { if (bad_b++ < 3) printf("body_to_wheels counterexample v=%a w=%a track=%a cap=%a\n", v, w, track, cap); }
    wheel_pair c = {in(-SAFE_LIMIT_MPS, SAFE_LIMIT_MPS), in(-SAFE_LIMIT_MPS, SAFE_LIMIT_MPS)};
    wheel_pair t = {in(-SAFE_LIMIT_MPS, SAFE_LIMIT_MPS), in(-SAFE_LIMIT_MPS, SAFE_LIMIT_MPS)};
    if (rnd() % 2 == 0) { t.left = t.right = 0.0f; stop_cases++; }
    float accel = in(0.05f, 1.0f), brake = in(SLOWEST_BRAKE_MPS2, 1.5f);
    wheel_pair r = ramp_wheels(c, t, accel, brake, CONTROL_DT);
    if (!ramp_wheels_post(c, t, brake, r)) { if (bad_r++ < 3) printf("ramp_wheels counterexample c=%a,%a t=%a,%a a=%a b=%a\n", c.left, c.right, t.left, t.right, accel, brake); }
  }
  printf("body_to_wheels: %ld of %ld samples broke the contract\nramp_wheels:    %ld of %ld samples broke the contract (%ld of them stopping)\n", bad_b, n, bad_r, n, stop_cases);
  return bad_b || bad_r;
}
