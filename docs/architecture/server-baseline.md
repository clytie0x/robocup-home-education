# Run the simulation baseline on a Linux server

Run from an isolated checkout of the exact commit being evaluated. This procedure does not need SSH access to the robot, ROS, Docker, a display, or production logs. It does not change any running service. Use empty output and environment paths for each independent run.

## HMC 2D scenario and tests

From the repository root on Linux with Python 3.12:

```bash
root=$(pwd)
run=$(mktemp -d)
python3 -m venv "$run/hmc-venv"
"$run/hmc-venv/bin/python" -m pip install -e "$root/hmc[dev,plot]"
(cd "$root/hmc" && "$run/hmc-venv/bin/python" -m pytest -q)
(cd "$root/hmc" && "$run/hmc-venv/bin/python" -m hmc.run --out "$run/hmc-output")
```

The plotting extra supplies NumPy, which the current test suite also imports. A passing scripted scenario does not demonstrate field reliability.

## MuJoCo grasp regression (headless CPU)

Using the same checkout and run directory, but a separate environment:

```bash
python3 -m venv "$run/sim-venv"
"$run/sim-venv/bin/python" -m pip install mujoco numpy pytest
"$run/sim-venv/bin/python" -m pip install torch --index-url https://download.pytorch.org/whl/cpu
(cd "$root/sim" && MUJOCO_GL=disable "$run/sim-venv/bin/python" -m pytest -q)
```

Record `git rev-parse HEAD`, both environments' `pip freeze`, test summaries and the scenario output. Do not commit the environments or replay recordings. These are regression tests, not a GPU sizing exercise or a model training run.
