# robocup-home-education

Team repository for the RoboCup@Home Education robot (ROS 2 Jazzy, Jetson Orin Nano).
Lifecycle state: `unconfirmed`.

| Folder | What | Owner |
|---|---|---|
| `voice/` | Offline voice interface (whisper.cpp STT → rule/LLM brain → Piper TTS), task state chart, arm bridge, web control panel | folkza123 |
| `arm/` | SO-100 arm stack: ROS 2 packages `so100_driver`, `so100_interfaces`, `so100_moveit_config`, and `tools/bagpick` | hassan |
| `hmc/` | Help Me Carry (rulebook 5.1): the Python simulation and the decision code used by the Pi console and follower | unassigned |
| `base/` | Wheeled base (Raspberry Pi, STM32, LiDAR, camera) and person following on the real robot | Teerapat |
| `sim/` | MuJoCo bag-grasp simulation and CPU policy training | |
| `docs/` | Camera calibration records and bag-grasp research | |

See [base setup](base/README.md), [voice setup](voice/README.md), [Help Me Carry](hmc/README.md) and
[arm setup](arm/README.md). The Pi's entry point is [the console](base/pi/console.py).

New team members and coding agents: start with [AGENTS.md](AGENTS.md) and the [V2 migration plan](docs/architecture/v2-migration.md).
