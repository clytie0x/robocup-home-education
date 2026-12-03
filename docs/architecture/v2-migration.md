# RoboCup V2: deployment boundaries and migration

**Status: proposed.** Current field behavior stays on the existing release until an operator-approved cutover. This is not a claim that V2 is implemented or faster.

## Decision: split deployables, not repositories

The Pi console imports HMC directly, and Pi, Jetson, arm and voice share behavior and message contracts. Keep changes to both ends of an interface reviewable in one PR. Build/package each target from a pinned commit and record the actual deployed version per host. Give each workstream its own PR and owners; do not require one host to install another host's dependencies. Consider extracting an independently releasable server or simulation package only once a versioned contract, compatibility tests and a clear operational owner are in place, or when access rules require it. Keep datasets, recordings and model artifacts outside Git; use sanitized fixtures and track approved artifact versions and checksums.

## What runs where

| Target | Existing code to consult | V2 responsibility |
| --- | --- | --- |
| Pi / STM32 | [Pi console](../../base/pi/console.py), [HMC flow](../../hmc/src/hmc/flow.py), [base firmware](../../base/firmware/) | Pi owns the mission state and local base decisions; STM32 keeps local motor protection and watchdog. Do not make stop, obstacle handling or the motion loop depend on the server. |
| Jetson | [Jetson base services](../../base/jetson/), [arm](../../arm/), [voice](../../voice/) | Hardware I/O, local camera tracking/detection needed for real-time motion, local arm execution, and a local voice fallback for essential behavior. Never enable a second mission controller by default. |
| Server | [2D HMC simulator](../../hmc/README.md), [MuJoCo grasp package](../../sim/) | Run headless simulation, replay, regression, scoring and experiment tracking first. Evaluate CPU and GPU benchmarks separately. Later, optionally classify an already selected crop or transcribe an explicitly submitted short clip. Do not stream all sensors or issue actuation. |
| Shared | [existing ROS arm interfaces](../../arm/so100_interfaces/), [CI](../../.github/workflows/ci.yml) | Version cross-target interfaces and replay fixtures; run compatibility tests. Keep both simulator types distinct. |

## Sequence and gates

1. **Freeze a reproducible baseline.** Capture Git commit, the deployed/running version separately, relevant configuration, scenario seeds, synthetic or sanitized inputs, and expected outcomes. Follow the [server baseline runbook](server-baseline.md) to reproduce the existing HMC tests and simulation; then validate headless MuJoCo and grasp tests under their own dependencies. Keep existing CI. Report timeouts/failures and do not mistake a simulation pass for a physical grasp.
2. **Port a measured bottleneck, not whole folders.** Measure CPU/RAM and end-to-end loop latency (p50/p95/p99, missed cycles, stale observations) on representative replay. Investigate drivers, inference, serialization and transport before attributing cost to Python. Choose one deterministic function that profiling implicates, for example route scoring or filtering if measured hot. Prototype C++ in an isolated V2 package outside the Python-only HMC subtree, with the current Python implementation as a test oracle. Keep Python for orchestration, simulation and model tooling unless measurement shows a reason to replace it. Require scenario parity (same decisions or explicit tolerances), no safety regressions and a measured improvement on the target before replacing any live code.
3. **Evaluate remote inference, initially offline and read-only.** Start with one model, one request type and a local-only comparison. Benchmark quality, model peak RAM/VRAM, local encode/decode and full round-trip p95/p99 under realistic network/load, including endpoint unavailability. Do not assume a server model fits or wins merely because it is off-board. Keep the endpoint private to authorized clients. Use a versioned request/response with a request ID, model revision and a caller-owned deadline; reject late, unmatched or malformed results. Bound queue and input size. If unavailable, keep the local path or decline only the optional capability. Never send wheel velocities, joint commands or control authority to the server.
4. **Integrate in stages.** Test timeouts, disconnected network, stale results and incompatible versions without hardware. Compare the new path in shadow mode with no actuation, then do a supervised trial only with approval. Keep a known-good package and explicit rollback. Check the physical follow/select/hold milestone against the [lab checklist](../../base/docs/lab-day.md) separately.

## Work handoff

Each task states the target and owner, acceptance test, inputs/outputs and what must stay unchanged. A PR reports the commit under test, baseline vs candidate if applicable, how to reproduce, any hardware/field checks not run and rollback if runtime is affected. Do not assign concurrent agents overlapping ownership. Suggested first tickets: server simulation/replay baseline; cross-target interface inventory; hardware-free profiling with recorded inputs. No new hardware is required for these tickets.
