# Regression, API and release gates

**One definition of done.** A PR must build and pass the full CI gate, including the tests for past failures below. Do not merge commented-out implementations, new TODO/FIXME/HACK markers, unfinished exceptions, or fake success responses. The diff checker catches common markers only; reviewers must still check behavior, deleted tests and gaps. Keep planned work in scoped issues, not in a runtime path. An expected failure is not proof of support; it must have an explained limitation and must not cover a mandatory regression.

| Past problem | Required regression evidence |
| --- | --- |
| Non-finite robot telemetry replaced a valid pose | HMC rejects invalid coordinates without losing the last good pose. |
| Bag search was not retried on reconnect, or a cancelled retry could return | HMC performs one pending retry on recovery and does not replay a cancelled one. |
| Jetson stayed stuck choosing a bag after the base link failed | Jetson returns to READY and can accept a new request. |
| Stale planning output could produce a stale drive command | The Pi follower refuses a stale command; the local planner wire test verifies matching request IDs. |
| A handover was miscounted as a robot lift | F3 checker rejects human-assisted handover. |
| A failed build could still publish a deployed version | Deploy script test rejects a version update on build failure. |

The workflow runs these named regressions explicitly so a removed or renamed test does not disappear silently. Hardware, Internet and SSH are not fixture prerequisites. Before a **robot deployment**, record actual version IDs for Pi and Jetson, compare the approved release manifest, and run the relevant [field checks](../../base/docs/lab-day.md) with an operator. CI does not prove Wi-Fi recovery after a cold boot or a real grasp. Keep those open until field evidence exists; do not hide them or enable unverified behavior.

**Known unresolved baseline:** [the real-base simulation guard](../../hmc/tests/test_plant.py) expects zero requests for an in-place turn below 0.10 rad/s and is an existing expected failure. Do not remove the assertion or count it as a pass. Before V2 replaces live motion, reproduce it, fix the command generation against measured base behavior, make it a mandatory passing regression, and repeat the relevant supervised field check.

## Module and API boundary

| Module | Owned interface | Who may issue commands |
| --- | --- | --- |
| Pi mission and base | Local console and firmware link; planner uses a separate, local-capable process | Pi mission owns base decisions and local stop |
| Jetson sensors and arm | Observation reports and the existing [ROS arm interfaces](../../arm/so100_interfaces/) | Local operator-approved mission path, not remote inference |
| Server simulation and future models | Versioned, optional analysis / inference; no actuation or mandatory live dependencies | None |

Existing planner protocol (legacy unversioned; preserve existing clients): one UTF-8 JSON object per LF-terminated line over TCP. Request contains `id`, `start`, `goal`, `shapes`, `near_side`, `heading`, `robot_radius` and optional `close_plan`. Response contains the same `id`, `path` (points or null) and finite planning `seconds`. Coordinates and radius are metres; heading is radians. Buffered old requests can be superseded, so consumers cannot assume one response for every request. See the [service](../../base/pi/plan_server.py) and the [wire test](../../base/pi/tests/test_plan_wire.py). This contract is for the local planner; do not expose it as a new authenticated public API.

New cross-host APIs must define version, owner, request/response and units, compatibility strategy, failure/deadline behavior, and a consumer/provider test exercising the actual transport. Keep hardware-free logic separate from I/O. Avoid turning timing-sensitive in-process components into network services merely for uniformity.
