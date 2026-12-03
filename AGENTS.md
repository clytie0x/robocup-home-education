# RoboCup@Home Education: shared project instructions

## Start here

1. Read [README.md](README.md) and [the V2 architecture and migration plan](docs/architecture/v2-migration.md).
2. Read any component instructions covering the paths you will edit. These remain in force. In particular, [hmc/AGENTS.md](hmc/AGENTS.md) keeps the existing HMC implementation Python-only and hardware-independent. Do not rewrite it in place.
3. Work on one scoped task. Confirm the target (Pi, Jetson, firmware, simulation or server), inputs/outputs, tests and non-goals before editing. If the task is not specified, report the next recommended milestone rather than starting a rewrite.

## Working agreement

- Keep the repository unified and package/deploy components independently. Use a branch and a reviewable PR. Do not push to main, merge, force-push or change visibility as part of routine work.
- Do not replace a working runtime or deploy, flash, change device configuration, reboot, start actuators or run physical tests without the operator's explicit approval for that action. Default to tests with no hardware.
- The Pi console is the current field entry point. Keep a single mission authority. Remote inference is optional advice, not a path for commanding motors or the arm. Safe local stop must work with no server or Internet.
- Treat a Git checkout, deployed version and running process as separate things. Never infer what is on the robot from GitHub alone.
- The repo is public. Do not commit credentials, addresses or identities of internal machines, raw field recordings, unpublished logs or model weights. Use approved sanitized fixtures. Never expose or transfer sensitive recordings to a bot or service without permission.
- Keep repository documentation in English. If behavior or a cross-component interface changes, update its spec and test both ends. Do not silently relax tests to pass.
- Follow the [regression, API and release gates](docs/architecture/merge-gates.md). Do not merge unfinished behavior or skip incident regressions.
- Report the commit, target, tests actually run and what was not verified. For performance claims, report baseline vs candidate using identical inputs and metrics. For handoff, give the next action and blockers.

For chat-only tools or agents that do not load project files automatically, explicitly provide this file, the migration plan and the instructions for the assigned folder. Do not paste secrets or live logs.
