# Firmware proofs

Machine-checked proofs, with [CBMC](https://www.cprover.org/cbmc/), of the rules that keep the base
safe. They check the real C sources (`../protocol.c`, `../app.c`, `../control.c`, `../safety.c`,
`../params.c`) bit for bit, with IEEE 754 single-precision floats rounded to nearest, as the STM32's
soft-float library does.

```bash
sudo apt install cbmc     # Ubuntu 24.04: cbmc 5.95
cd base/firmware
make proofs               # about 1.5 min: the proofs, their canaries, the mutants, the samples
python3 proofs/run.py --slow   # also tries the two slow lemmas (up to an hour each, see below)
```

## How they work

The proofs are **inductive**. Each harness starts from *any* state for which the invariant holds,
and CBMC tries every value at once. It then takes *one* step with *any* input and checks the
invariant again. The invariant is `app_ok()` in [invariants.h](invariants.h).
[app_init.c](app_init.c) shows that the invariant holds after power-up. Together they cover every
run of any length: any bytes from the Pi, in any order, any encoder counts, any clock (wrap
included), for as long as the board runs. A test can only try a few short runs.

Every rule the proofs claim is one line in [invariants.h](invariants.h) or [contracts.h](contracts.h).
Read those two files to see what is promised.

## What is proved

| Proof | For any... | It shows |
|---|---|---|
| `parser_step.c` | parser state, 32 bytes of text, byte or line error | the parser never reads or writes outside its buffer, and every message it completes is well formed: speeds within ±9.99, a parameter name in lower case that ends inside its buffer, a value below 1e9 |
| `app_init.c` | RAM contents, clock, encoder counts | after `app_init` the invariant holds, PWM and targets are zero, and no drive command is in force at any time until the first F or B |
| `app_message.c` | state satisfying the invariant, well-formed message, clock | the invariant still holds, plus every rule below |
| `app_tick.c` | state satisfying the invariant, encoder counts, clock | the invariant still holds, plus every rule below |
| `control_lemmas.c` `lemma_speed_update` | speed window, count, metres per count | the window stays in bounds and the speed is a bounded number |
| `control_lemmas.c` `lemma_wheel_pi` | integral, gains in their `params.c` bounds, target, measured speed | the duty is a number from −100 to +100 %, the integral stays within ±0.02 m, and a zero target gives exactly zero duty and clears the integral |

The rules proved for every step:

- **The motors only ever get a duty from −100 to +100 %, never NaN.** This is checked where the
  firmware calls `board_set_pwm`.
- **The wheel targets never pass 0.20 m/s** (plus 2 float steps, 3e-8 m/s; see "Rounding" below),
  whatever the Pi sends with F, B, M or K. The 0.20 is written as a number in `contracts.h`,
  not read from `params.c`. If someone raises Kvmax's bound past it, the proof fails until the
  requirement is raised on purpose.
- **An encoder fault holds both motors at zero duty at once**, with no ramp. Only S# clears it, and
  drive commands are ignored while it holds.
- **Only a valid F or B keeps the drive command alive.** O#, E#, K#, M#, U#, junk and line errors
  do not.
- **Stopping**, when the Pi has been silent for 300 ms or sent S#, the ramp heads for zero: neither
  wheel target ever speeds up, and once both reach zero the duty is exactly zero.
- **M# and K# never jump the wheel targets.** Changes always go through the ramp. A refused K#
  leaves every tuning value as it was, and only K# changes one.
- **U# starts the bootloader only at zero duty with the ramp at zero.** Plain U# also needs both
  wheels still.
- **No undefined behaviour** in the proved code: no out-of-bounds access, no signed overflow, no
  division by zero.

### Canaries and mutants: do the proofs have teeth?

- **Canary.** A proof that assumes something impossible passes for nothing. Each harness ends in
  `REACHED_THE_END()`. Built with `-DCANARY`, that line is a check that must *fail*. Failing shows the
  end of the proof is reachable. `make proofs` runs `proofs/run.py`, which reports `VACUOUS` when
  it cannot observe the expected canary failure after a successful proof.
- **Mutants.** [mutants.py](mutants.py) puts 15 bugs, one at a time, into a copy of the firmware,
  and the proof named next to each must then fail. Examples: a drive obeyed during a fault, a silent
  Pi that keeps the base driving, Kvmax's bound raised to 0.5, the parser writing one byte past its
  buffer, U# with the PWM on. All 15 are caught. A mutant that no longer applies, because the code
  changed, also fails the run, so the list stays current.

## What is not proved, and what that rests on

- **Two float lemmas are not proved yet.** `app_tick.c` uses `body_to_wheels` and `ramp_wheels`
  through their contracts in `contracts.h`. The proofs that the real functions keep those contracts
  (`lemma_body_to_wheels`, `lemma_ramp_wheels`) did not finish. For `body_to_wheels`, MiniSat ran
  20 min and cvc5 25 min without an answer. For `ramp_wheels`, MiniSat ran 50 min without one.
  A float division over every float is hard for the solvers. Until they are proved, the evidence is:
  - `sample_lemmas.c` checks both contracts on random floats from their whole domains, subnormals
    and edge values included. `make proofs` runs 10 million of each; 200 million of each were run
    once (2026-11-29), and none broke a contract.
  - `body_to_wheels` was also checked against every one of the 3 996 001 drive messages the
    protocol can carry, at caps of 0.05, 0.10, 0.12 and 0.20 m/s.
  - By hand: every float operation rounds to the nearest float, so scaling by `max_wheel / biggest`
    can land at most 2 rounding steps above `max_wheel`. The ramp moves each wheel by a fraction
    k ∈ (0, 1] of the way to its target. So the result lies between the old speed and the target,
    and heading for zero it cannot speed up.
- **`board.c` is not proved.** The proofs model the board as "any value": any counts, any clock, any
  byte. They check what the firmware does with those values. The registers, the timer and UART
  interrupts, and the watchdog are trusted.
- At the 0.25 m/s² brake limit, the ramp contract gives up to 161 ticks to reach zero after the
  command timeout. The C test at the speed cap reaches zero on tick 161. At 200 Hz this is
  0.805 s of braking after the 300 ms timeout. The time assumes the board keeps that tick rate,
  and the ramp contract still needs the float proof above.
- **Glue is checked by reading, not by a proof.** `app_poll_uart` (a loop of `parser_feed` and
  `handle`, which joins `parser_step.c` to `app_message.c`) and `main.c`'s loop order are reviewed
  only. The compiler is trusted to compile the C as written.
- **The reply formatters are checked another way.** CBMC cannot see inside `snprintf`. The proofs
  use the formatters' contract instead: any length from 0 to 63, text ended. The contract itself is
  checked on the real C code by `base/pi/tests/test_firmware_link.py`. That test runs every kind of
  float through each formatter and through the Pi's own parser, and it also checks that the parser
  accepts exactly the grammar in `protocol.h`.

## Found by the proofs

- **Signed overflow on the encoder count** (`app.c` `read_counts`, and `board.c` `extend`). After
  2^31 counts (26 km one way), `-1 * count` and `total += change` are undefined behaviour in C. Every
  user of the count already subtracts in `uint32_t`, expecting the wrap. Both lines now wrap in
  `uint32_t` too. The raw STM32 images at `6e4f675` and `4ba5d46` were **byte-for-byte identical**
  when built with Arm GNU Toolchain 14.2.Rel1 on Windows using
  `make SHELL=sh BUILD_ID=review build/app.raw build/stage1.raw`. Both builds gave SHA-256 hashes
  `F3B548F7C7EEB57891A3A9B476271DFC9FF7D53D666C992D703CF8FEC71CCD7B` for `app.raw` and
  `160CAFD59DEFE048C82751DE923A35AFA4667BCD7F9FE48440EEF0C0D7586F2D` for `stage1.raw`.
- **Rounding at the speed cap.** `body_to_wheels` scales both wheels by `max_wheel / biggest`. In
  floats that can land one rounding step above `max_wheel`: 12 % of all drive messages at a
  0.12 m/s cap, by at most 1.5e-8 m/s. That is harmless on the robot, but it means "never above the
  cap" is not exactly true. The proofs state the true bound (the cap plus 2 float steps) instead.
  Changing the firmware for it was not needed. A clamp after the scaling would make it exact, if
  the owner wants that.
