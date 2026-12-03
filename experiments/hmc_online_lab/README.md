# HMC online experiment lab

**Experimental branch only. Do not deploy it.** Scope assumption: “first task” means a Help Me Carry demonstration, beginning with following an operator to a car (F1). F2 bag selection and F3 lift are separate steps; F7 is the whole competition scenario. See the [field protocol](../../base/docs/lab-day.md). The lab does not change live controller code, load a physical camera, alter wheel parameters, or use credentials.

## Five modules and intended packages

| Module | What existing hardware can do | Package boundary |
| --- | --- | --- |
| STM32 motor/encoder executor | Drive the base, read wheels, keep its own watchdog | Existing firmware build artifact plus proof/test log; not flashed |
| Pi mission/base gateway | Own the mission, LiDAR/odometry, local stop and drive; keep a local planner option | ARM64 Pi service bundle and version manifest, planned; not built for the board here |
| Jetson perception/arm | Existing front camera and tracking/detection; SO-100 and ROS actuation for later demo steps | Jetson-native perception/arm package with calibration kept separately; not built here |
| Portable turn policy | No external hardware; compare Python/C++ on the same deterministic motion | C++17 shared library, exported C ABI and installable CMake package on x86_64 |
| Evaluation/server | Existing x86_64 server for 2D, MuJoCo, diagnostics and optional asynchronous inference experiments | Python virtual environment + checksummed source revision and CI artifact; no request from this system can move a robot |

Use one mission authority; transport is only at module boundaries where needed. Do not move stop or emergency behavior to the server. Optional model results should have request/version IDs, expiry and a local fallback, but no model service was deployed by this experiment.

## How to reproduce

Run from the repo root, without the robot on the network:

```sh
python3 -m venv .venv-hmc-lab
.venv-hmc-lab/bin/python -m pip install -e "./hmc[plot]"
cmake -S experiments/hmc_online_lab/cpp -B /tmp/hmc-lab-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/hmc-lab-build --parallel 2
ctest --test-dir /tmp/hmc-lab-build --output-on-failure
cmake --install /tmp/hmc-lab-build --prefix /tmp/hmc-lab-package
MPLBACKEND=Agg .venv-hmc-lab/bin/python experiments/hmc_online_lab/benchmark.py \
  --library /tmp/hmc-lab-build/libhmc_turn_policy.so --out /tmp/hmc-lab-results --extended
.venv-hmc-lab/bin/python experiments/hmc_online_lab/capture_camera.py --out /tmp/hmc-lab-camera
```

## Experiment design and decision

- **Controls:** six existing named layouts, same input/seed for each paired policy; ideal original 2D simulator as a positive control. Measured baseline keeps the same 0.12 m/s limit, dead zones and 0.40 s delay. Stress adds seeded bystanders, simulated sensor noise and wheel odometry. The matrix is a bounded benchmark, not a search over every setting.
- **Candidates:** legacy command, suppress a too-small in-place command (could stall), or floor it to the measured threshold (could oscillate or hit something). For each policy compare native and Python reference on default-map measured/stress trajectories and check trace hashes, not only final score. This is only the turn-policy slice, not a port of navigation, perception or the production mission.
- **Measures:** reach car, select the correct simulated bag, complete by 300 s, estimated contact timesteps/clearance, following distance/search entries, and commands still below the measured deadband. A candidate with contacts, no repeatable improvement or incomplete runs is not ready. Compare measurements within each profile, never ideal versus measured as an algorithm speedup. Concurrent wall-time is diagnostic only, not a latency benchmark or resource-sizing claim.
- **Photos and maps:** trajectories and score/CSV are reproducible from simulator state. The camera frame is synthetic projection evidence, not a live photo or classifier assessment. To assess real tracking, later replay approved images held out by capture session and test actual F1 lock/contacts. Verify F2 selection and F3 visible autonomous lift on hardware only after approval. Do not count a 2D pick flag as physical grasp.
- **Next comparisons:** if these policies fail contact/progress checks, test a heading- and delay-aware pulse/hysteresis policy on held-out seeds before considering a larger port. Separately compare local vs asynchronous inference with injected latency/loss and stale-result rejection, and scripted vs trained grasp in MuJoCo. Neither is ranked by this matrix.

## Follow-up: pulse-based turn experiment

This is a fourth candidate in Python only. In the fixed-tick 2D simulator, it accumulates small in-place angular requests and occasionally emits one minimum turn tick. Its state clears on translation, zero angular request, a direction change or a full-sized turn. It is never called by any deployed code. Run it with the same environment:

```sh
.venv-hmc-lab/bin/python experiments/hmc_online_lab/pulse_probe.py --out /tmp/pulse-measured
.venv-hmc-lab/bin/python experiments/hmc_online_lab/pulse_probe.py --stress --out /tmp/pulse-stress
```

Initial measured profile (six maps): 4/6 reached the car, no simulated contact, 0/6 completed within the time cap. By comparison, immediately flooring each small turn reached 4/6, made contact in one trial and also completed 0/6. Do not choose either on that small comparison alone.

## Verified online results

The [first full Actions artifact](https://github.com/clytie0x/robocup-home-education/actions/runs/47059349707) contains 66 trials (including six C++/Python parity pairs), maps, the library package, and four synthetic camera frames. The pulse probe adds 18 measured/stress cases on the evaluation server.

| Candidate | Measured: reached / contacts / done (6 trials) | Stress: reached / contacts / done (12 trials) |
| --- | --- | --- |
| Legacy | 0 / 0 / 0 | 0 / 0 / 0 |
| Suppress | 0 / 0 / 0 | 0 / 0 / 0 |
| Floor to minimum | 4 / 1 / 0 | 7 / 6 / 0 |
| Intermittent pulse (Python only) | 4 / 0 / 0 | 7 / 6 / 0 |

All six ideal controls completed without contact. Both turn candidates fail the stress clearance and duration gates; neither should be adopted. In the Actions runner, batched p50 per turn call was 194 ns for Python versus 864 ns through the C++ ctypes boundary. The timing includes call overhead and does not compare complete native or robot workloads. Do not port just this tiny hot call for speed.

In a separate headless MuJoCo server comparison (scripted, one action attempt per episode, seed 43), the pick succeeded in 12/12 nominal, 9/12 randomized and 1/12 hard episodes. Counts are simulated and do not establish field grasp success.

## Qualification and feasibility screen

Run `distance_bounds.py` unchanged against the shipped maps to determine where controller tuning can be meaningful at the measured 0.12 m/s cap. The robot can travel at most 36 m in 300 s. The screen deducts the existing scoring radii and considers the minimum distance for genuinely visiting the car or picking the target bag and then returning. The maximum of these bounds is optimistic: straight lines, no obstacles, no waits, no delays, no manipulation time. It is not a planned route or a claim about the real competition layout. Full score is physically out of reach in the modeled Eindhoven and German Open layouts at this cap, as well as the red-bag Portugal case. The easier maps are not guaranteed to be possible in practice.

```sh
.venv-hmc-lab/bin/python experiments/hmc_online_lab/distance_bounds.py
.venv-hmc-lab/bin/python experiments/hmc_online_lab/delay_probe.py \
  --out /tmp/hmc-delay --stress-seeds 101 113
```

The second command compares queue-aware turn prediction, that plus delay-aware braking, and those plus 5 cm of extra stopping margin. The scorer, 300 s duration gate, wheel model and speed cap are not changed. The extra policy is simulation-only. Qualification requires 1115 points, a completed mission within 300 s, and zero contact. Contact is sampled at simulation ticks; no field conclusion can be drawn.

## Delay-aware round (server, same speed cap and original scoring)

Held-out stress seeds 101 and 113. The four layouts that pass the simple distance screen were each run once with measured limits and twice with stress.

| Controller | Measured: reach / contacts / full (4) | Stress: reach / contacts / full (8) |
| --- | --- | --- |
| Predict queued turns | 4 / 0 / 0 | 5 / 4 / 0 |
| Predict + measured braking | 3 / 0 / 0 | 6 / 3 / 0 |
| Predict + braking + clearance margin | 3 / 0 / 0 | 6 / 4 / 0 |

Best score was 615/1115. On default, the clearance candidate picked the correct bag in the 2D model at about 281 s and began returning, but at timeout it was still more than 12 m from home. Going forward safely and budget for the return are separate constraints. A minimum turn speed or extra planning margin alone is not enough.

The follow-gap sensitivity sweep added 18 trials on default and Bordeaux, including seeds 127 and 149. The control reached in 6/6 and contacted in 3/6; earlier resume reached in 5/6 and contacted in 3/6; earlier resume with hysteresis reached in 5/6 and contacted in 2/6. No full mission passed; best remained 615/1115. This narrows the next change to contact-aware tracking and time lost on the outbound leg rather than blind retuning of restart gap.

```sh
.venv-hmc-lab/bin/python experiments/hmc_online_lab/follow_tuning.py --out /tmp/hmc-follow
```

## Paired mission clock diagnostic

```sh
PYTHONPATH=hmc/src MPLBACKEND=Agg python experiments/hmc_online_lab/clock_comparison.py \
  --out /tmp/hmc-clock --workers 4
```

Replays identical maps, seeds, targets, controllers, simulated sensors and referee. The
official-time run uses the simulator's existing 300 s limit. The diagnostic run
removes that competition cutoff; it stops at completion or at a separately labeled
1,200 s guard. A guard stop is not a completed mission, and scores earned after
5 minutes are not valid competition scores. No speeds, score rules or runtime
settings are changed. The runner checks recorded pre-deadline parity, requires the
ideal controls to pass and writes scores, missing rows, contact counts and stage
times for each case. The limited 2D referee and virtual bag pickup are not a
physical end-to-end validation.
