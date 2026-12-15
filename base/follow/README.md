# Competition person following on Pi 4

This offline pipeline runs on a laptop with NumPy and OpenCV. It has no
Jetson, network or motor dependency. The existing
`base/tools/deploy.sh` deploys the previous system and does not install this one.

Run from the repository root. In a fresh virtual environment install
`numpy>=2.2`, `opencv-python-headless>=4.13` and `pytest`.

```sh
python -m base.follow
python -m base.follow --identity
python -m base.follow --crossing --report crossing.html
python -m base.follow --course --report course.html
python -m base.follow --record trial --report trial.html
python -m base.follow --replay trial
python -m pytest -q base/follow
```

The default demo simulates a low obstacle, a depth outage and ambiguous
returns. `--crossing` simulates loss of both legs behind a passer-by.
`--course` integrates the proposed STM32 packet for 100 ms at a time on a
level floor, then renders the next sensor frame in the moving robot frame.
There is no slip, actuator lag or physical braking model. `--identity` runs
the smaller crop-level demo independently.

Open the HTML directly in a browser. Reports contain colour images, depth
previews and scan data. Keep real recordings and reports private and outside
source control. Choose new output paths for each run. For long recordings
omit `--report` to process one frame at a time.

## Data path and extension points

| Module | Input and output |
|---|---|
| [sensors](sensors.py) | `LaserStream.feed` takes packet-aligned LDS-03 bytes split across reads. It discards partial first and last revolutions. `decode_feedback` takes one complete STM32 odometry reply and one status reply. |
| [perception](perception.py) | `perceive` checks scan coverage, groups returns into possible legs, projects registered depth pixels into base coordinates, matches lower-body regions and checks the stopping area. |
| [features](features.py) and [tracker](tracker.py) | Colour histograms, metric widths, motion prediction, ambiguity handling and target selection. |
| [control](control.py) | `Follower.step` validates timestamps, position and interlocks. `command_at` expires a proposal. `Command.packet()` returns preview bytes only. |
| [simulation](simulation.py) and [recording](recording.py) | Synthetic sensor source, deterministic closed loop and versioned capture format. |
| [report](report.py) | Read-only browser replay of short runs. |

Create one `Follower(Mount(...))` per explicit start. Feed it `Frame` objects
on a single thread. All timestamps are monotonic seconds. Supply a single
clockwise sweep as an N × 2 array of raw laser degrees and metres, registered
RGB uint8 and optical depth uint16 in millimetres, the base pose and wheel
flags. Each present stream needs its own fresh timestamp. Supply the older
of the two wheel reply times for odometry. Reject corrupt packets at the
adapter boundary by calling `stop()`. Never fill a gap with cached frames.

Use `step(frame, now)` for new measurements and poll `command_at(now)` on
every control tick even without a new frame. `stop()`, clock errors, bad
wheel feedback, excessive skew (60 ms), invalid scans and stale input
(250 ms) latch a stop. Flag 04 alone is expected when idle. While moving
it indicates a command timeout. `LOST` and `FAULT` persist until a new run.
Follow identity and wheel motion are separate. A confirmed person at the
desired distance can produce `FOLLOW` and `S#` together.

The offline defaults are 1.10 m forward gap, 0.12 m/s, 0.49 rad/s, and
no reverse. The laser guard uses a circular envelope including nominal
latency and braking distance. Depth also checks 0.90 m forward for low
objects. Neither sensor proves that blind space is clear. A real base
must still have an independent watchdog and physical emergency stop.

Recordings use a new folder with numbered NPZ files containing `scan`,
optional `rgb` and `depth`, `times` (decision, scan, RGB, depth, odometry),
`pose` (x, y, yaw), `faults` and `estop`. The last file written, `run.json`,
specifies the format version, number of frames and mount parameters.
Replay accepts trusted local recordings and disables pickle.

## Hardware boundary

The nominal mount comes from the previous rig's [measurements](../params.json).
No direct device driver, start service or motor writer is enabled. First check
camera registration, mirroring, floor projection, time alignment, LiDAR
offset, and returns from the chassis with the drive disconnected. The current
detector uses leg shape and depth, so furniture may look like a person. It
deliberately retains unresolved clusters and has no chassis exclusion mask.
The fixture tests cover captured LiDAR packets and ambiguous legacy scans.
There is no synchronized real RGB-D and wheel recording in this suite.
Validate new logs in replay before any supervised hardware work.

## Using the identity component alone

Create one `Tracker` at explicit competition start. A single caller should
submit the whole scene together, including people with missing visual data.

- Supply a LiDAR leg-pair centre in metres forward and left of the base.
  `observe(xy, rgb, xy_m)` expects a segmented, upright crop from below
  the knees through the shoes. RGB is uint8 H × W × 3. The matching float
  H × W × 2 array contains forward and left coordinates in metres computed
  from calibrated depth. Mask background pixels with NaN or zero. Correct
  camera mirroring and extrinsics before association.
- For a clear LiDAR detection with missing or clipped camera data, supply
  `Person(xy)`. Use `Person(xy, merged=True)` for unresolved clusters.
  Never assign the same crop to two detections or replay a cached crop.
- Use one monotonic timebase in seconds. Pass the oldest capture time as
  `captured`, the decision time as `now` and an odometry `Pose(x, y, yaw)`
  at capture time, in metres and radians. A frame must contain new data.
  Report failures of the independent path check with `clear=False`.

```python
from base.follow.tracker import Tracker

tracker = Tracker()
decision = tracker.update(now=now, captured=captured, pose=pose, people=people, clear=clear)
target = tracker.target_at(control_time)
```

Read `target_at` again on every control tick, even when a new frame fails
to arrive. **None means stop immediately.** Never reuse a previous target.
A coordinate identifies an observed person. The wheel controller must still
check clearance, braking distance and its own watchdog before moving.

## Decisions

1. Select one stationary person 1.0–1.5 m ahead and within 0.30 m of centre
   for two continuous seconds. Keep the initial appearance and geometry
   fixed for the run. Wait for 0.10 m of departure in odometry coordinates.
2. Compare the Kalman prediction and measured velocity with each candidate,
   plus masked colour histograms for lower legs and shoes and three physical
   widths from depth. The experimental weights are 30%, 20%, 35% and 15%.
   A score of 0.80 and a lead of 0.15 are necessary. Independent checks can
   still reject a match. These scores are not probabilities.
3. During a crossing or temporary camera outage, withhold the target.
   Do not update motion or the reference while waiting. Recovery requires
   three consecutive mutually consistent observations within one second.
4. On loss of continuity, ambiguous lookalikes, merged legs, timeout or
   invalid data after lock, latch `LOST`. Only an explicit new selection
   may create another tracker. Never restart selection in the frame loop.
   A target expires at 250 ms even if the caller stops receiving frames.

Identical visible features and a physically plausible substitution between
frames can still fool the sensors. Validate with labelled recordings of
crossings, similar uniforms, turns, lighting changes and dropouts before
considering drive tests. Count switches separately from unnecessary stops.
