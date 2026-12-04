# Robot Review Fixes Implementation Plan

> **For agentic workers:** Use systematic-debugging and test-driven-development. Independent component tasks may run in parallel; the root integrates and reviews all changes.

**Goal:** Fix the confirmed defects in the December 4 review while preserving the existing robot interfaces.

**Architecture:** Keep the current ROS arm, Pi/Jetson bridge, voice, HMC and simulator structure. Cancel each asynchronous layer at its own boundary, validate trajectory input before accepting it, and correct existing state/metric calculations. No replacement framework or new runtime dependency.

**Tech Stack:** Python, ROS 2 Jazzy action interfaces, NumPy, pytest, MuJoCo.

**Spec:** The confirmed December 4 review findings, summarized with their final behavior in `docs/reviews/2026-12-04-fixes.md`. The user authorized implementing all of them.

## Global Constraints

- Preserve unrelated dirty worktrees. Base this branch on reviewed main `2b5676f`.
- No hardware movement, camera/audio capture, service restart or deployment during implementation/testing.
- Keep HMC hardware-independent and standard-library-only. Repository code and documentation use English.
- Use existing isolated test environments; do not install skills or global packages.
- Write behavior regressions, observe them fail, then apply the smallest production fix and run the component suite.

## Review Focus

- STOP while a MoveIt goal is still being accepted, planning or finishing; old work must not resume.
- STOP during camera settling or queued work; a later explicit command must still work normally.
- Gripper cancel/fault must report honestly without releasing a held object or disrupting independent arm movement.
- Invalid trajectories must be rejected without replacing valid active work.
- A second retry must not erase earlier collisions or charge the first attempt's time twice.

## Task 1 Arm lifecycle and depth plane fitting

**Files:** `arm/so100_driver/so100_driver/{pick_place_node,driver_node,tabletop}.py` and behavioral tests under `arm/so100_driver/test`.

- [x] Add regressions for accepted and late-accepted MoveIt cancellation, canceled/faulted gripper, invalid trajectories and economical SVD.
- [x] Run new tests against unchanged source and record expected failures.
- [x] Cancel active/late action handles on stop; freeze canceled gripper only; abort on fault/stale feedback; reject malformed/nonfinite trajectory data; use reduced SVD.
- [x] Run focused regressions and the full arm suite.

## Task 2 Base worker cancellation and safety/side propagation

**Files:** `base/jetson/{bag_arm,base_bridge}.py`, `base/pi/safety.py`, corresponding tests.

- [x] Add regressions for STOP during settling/work, preserved selected side on retry and cycle latency in braking.
- [x] Observe failures, then implement cancellation checked across all worker motion boundaries, side-preserving routing and latency-aware clearance.
- [x] Test explicit new work after STOP, existing watchdog behavior and main's already-fixed `_point_instead` recovery.
- [x] Run full Jetson and Pi suites; report platform skips honestly.

## Task 3 Voice and HMC results

**Files:** `voice/voice_assistant/voice_assistant/{llm_node,stt_node}.py`, `voice/voice_assistant/config/params.yaml`, `hmc/src/hmc/flow.py`, existing test suites.

- [x] Add regressions for stale in-flight LLM answers after STOP, mixed negation/stop clauses, bare side transcripts and drop completion after timeout.
- [x] Observe failures, then invalidate old requests, prioritize affirmative stop clauses, admit supported side words and preserve a pending terminal failure.
- [x] Run full voice/HMC suites and the HMC scenario, followed by dependent Pi checks during integration.

## Task 4 Simulator metrics

**Files:** `sim/rl_grasp/{env,evaluate}.py`, `sim/tests`.

- [x] Add regressions for two 12-second attempts and an early collision followed by a clean retry.
- [x] Observe failures; charge each attempt only its own duration and aggregate collisions across the episode while retaining cumulative completion time.
- [x] Run the full simulator suite with UTF-8 enabled on Windows.

## Task 5 Integration and delivery

- [x] Review all diffs, run lint/syntax checks and complete component/dependency checks after the final edits.
- [x] Obtain a fresh code review of the combined branch and fix material findings with regression tests.
- [x] Record exact test results and remaining hardware/platform limits.
- [ ] Commit the reviewed changes locally and update the robot with backups and builds; coordinate real hardware activation with the operator. The owner confirmed the robot is stopped, unloaded and attended.
