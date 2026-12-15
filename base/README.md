# base

Wheeled base and person following on the real robot (Raspberry Pi, STM32, LiDAR, camera).

- Standalone Pi 4 rebuild in development: [competition target tracking](follow/README.md).
  Run `python -m base.follow` from the repository root. It runs offline without moving the robot.
- The console and deployment paths below describe the previous Pi and Jetson system.

- Entry points: the console on the Pi (`base/pi/console.py`, kept running by
  `base/pi/tools/run_console.sh`) and the agent on the Jetson (`base/jetson/agent.py`). The
  console starts `base/pi/run_follow.py` for a task.
- Lifecycle state: `active`
- Measured numbers: `base/params.json`, loaded by `base/pi/params.py`. A `null` value means not measured yet.

| Entry point | Machine | What it does |
|---|---|---|
| `base/pi/console.py` | Pi | Web console on :8081: starts `run_follow.py` and the checks, relays the camera and the LiDAR, shows the Jetson |
| `base/jetson/agent.py` | Jetson | Agent on :8090: starts, stops and restarts the eight programs, Start all in their order |
| `base/tools/deploy.sh` | laptop | Deploys a git commit to both hosts, writes `VERSION.json`, backs up, `--rollback`, `--voice`, `--arm`, `--params` |

Docs:
- [Robot console](docs/robot-console.md)
- [Venue checklist](docs/venue-checklist.md)
- [Hardware assessment](docs/hardware-assessment-2026-11-13.md)
- [Person-follow design](docs/superpowers/specs/2026-11-13-person-follow-design.md)
- [Person-follow plan](docs/superpowers/plans/2026-11-13-person-follow.md)
- [Systemd user units](systemd/README.md)
- [New base firmware, design](docs/firmware-design.md); code in [firmware/](firmware/README.md), flashed 2026-11-14 (0c020e4)

Run the tests with pytest from each suite's folder, as CI does (`.github/workflows/ci.yml`, job `robot`):

```
pip install -r base/pi/requirements.txt -r base/jetson/requirements.txt scipy pytest hypothesis
cd base/pi && python -m pytest -q
```

The same in base/jetson, base/firmware/tools, base/pc/virtual_operator and voice/voice_assistant,
`python -m pytest -q test` in arm/so100_driver, `make test` in base/firmware for the C code.
scipy is required for the jetson camera fit and the arm tests. On the Pi, without pytest:
`.venv/bin/python -m unittest discover -s tests`.

The virtual-operator tests run Bash scripts. On Windows, put Git for Windows'
`bin` directory first on PATH for that test run. The System32 Bash launcher
needs a WSL distribution with Bash installed.

On Windows, pytest skips the Jetson agent and arm webcam tests because their imports require
`fcntl`. Run both suites with those modules enabled in Docker Desktop. From the repo root in PowerShell:

```powershell
docker run --rm --mount "type=bind,source=${PWD},target=/repo,readonly" -w /repo python:3.12 sh -ec '
  export PYTHONDONTWRITEBYTECODE=1 HYPOTHESIS_STORAGE_DIRECTORY=/tmp/hypothesis
  pip install -r base/pi/requirements.txt -r base/jetson/requirements.txt scipy pytest hypothesis
  (cd base/jetson && python -m pytest -q -p no:cacheprovider)
  (cd arm/so100_driver && python -m pytest -q -p no:cacheprovider test)
'
```
