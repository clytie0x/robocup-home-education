# Help Me Carry lab day

Run this on site with one person at the console and another beside the robot.
Keep STOP within reach. Do the stationary checks first. Use the existing base,
Pi, Jetson, LiDAR, cameras and arm. The base speed cap is 0.12 m/s. A five-minute
run can cover at most 36 m at that speed even before turns and stops.

## 1. Connect and record the versions

From Git Bash on the laptop, in the repository root:

```bash
tailscale status
pi=xohm@raspberrypi4
jetson=robotpsu@jetson-orin
front_host=100.108.202.48
ssh "$pi" 'cat ~/hmc-base/VERSION.json; who -u'
ssh "$jetson" 'cat ~/hmc-follow/VERSION.json; who -u'
ssh "$pi" 'curl -fsS http://127.0.0.1:8081/api/state'
```

If either host is offline, use the lab LAN or its local console. On that host,
check the network and renew the university portal login if needed.

```bash
tailscale netcheck
curl -sI https://controlplane.tailscale.com
sudo systemctl restart tailscaled
```

Check `tailscale status` again from the laptop. Record both version files
before copying anything. Wait until both machines are free, the console has
no active job, and the arm is in its rest pose.

On the lab LAN, set the addresses used by the remaining commands as follows.

```bash
pi=xohm@192.168.31.21
jetson=robotpsu@192.168.31.137
front_host=192.168.31.137
```

## 2. Deploy the reviewed main commit

Use the full commit hash recorded in the review for both commands.

```bash
git switch main
git pull --ff-only origin main
read -r -p "Reviewed full commit hash: " reviewed_commit
deploy_ref=$(git rev-parse --verify --end-of-options "${reviewed_commit}^{commit}") &&
  [ "$deploy_ref" = "$reviewed_commit" ] &&
  base/tools/deploy.sh --dry-run --arm --ref "$deploy_ref"
```

After the dry run succeeds, deploy the same hash from the same shell.

```bash
base/tools/deploy.sh --arm --ref "$deploy_ref"
ssh "$pi" 'cat ~/hmc-base/VERSION.json'
ssh "$jetson" 'cat ~/hmc-follow/VERSION.json; cat ~/so100_ws/src/VERSION.json'
```

The script asks the Pi console for a hold. Stop if the hold is refused or a
version check differs from the intended commit. Keep the measured Pi parameters.
Restart the Pi console at the lab if its executive changed, following
[the console run instructions](robot-console.md). Coordinate any Jetson program
reload with its team. A copied version file alone does not identify code in a
running process. Add the date, commit, files copied and processes verified to
the deploy table in [field results](field-results.md).

## 3. Measure the cameras and LiDAR

1. On level floor, tape-measure the Xtion lens centre above the floor and the
   height of the LDS-03 scan plane. Measure the centre, not the enclosure.
   Record both in metres. The Xtion height in git is 0.07 m and a prior tape
   measurement was about 0.105 m. Resolve this at the robot.
2. Check the Xtion against an empty floor in its range in even indoor light.
   Keep the chassis parked. Save the report and resolve a difference larger than
   0.01 m between the tape and the measured median before using the new value.

```bash
ssh "$pi" '~/hmc-base/robotctl check floor'
```

The console's Checks tab can also start **Camera pitch check**. These entry
points let the console release the camera for the job. The report appears under
`~/hmc-base/logs/sensor-check/`. After the tape and median agree, save a
backup before editing the measured `camera_height` in Pi parameters. Restart
the Pi console as in step 2 when the team is ready to use the change.

```bash
ssh -t "$pi" 'cd ~/hmc-base && cp -p params.json "params.before-floor-$(date +%Y%m%d-%H%M%S).json" && ${EDITOR:-nano} params.json'
```

3. Check the front lens and mount against the
   [red-disc calibration](../../docs/calibration/front-camera-2026-11-20-discs/README.md).
   Measure the lens height and horizontal offset with the tape. Distribute red
   disks in a near and a far row and across the field of view. The example is a
   layout, so use the measured offsets in the command. Left is positive.
   Compare a fresh known point with the published floor error of 1.86 cm worst.
   Use 2 cm as a check before applying a candidate file.

```bash
lab="$HOME/robocup-lab/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$lab/cal"
front_url="http://$front_host:8082/snap.jpg"
python base/jetson/tools/front_cam_bag_cal.py discs --session "$lab/cal/discs.json" --name d1 --layout '50:-20,0,20;80:-20,0,20' --url "$front_url"
python base/jetson/tools/front_cam_bag_cal.py discs --session "$lab/cal/discs.json" --name d2 --layout '55:-25,0,25;90:-25,0,25' --url "$front_url"
read -r -p 'Measured F-to-LiDAR offset in metres: ' f_front
read -r -p 'Measured LiDAR x offset in metres: ' lidar_x
read -r -p 'Measured front lens distance behind F in metres: ' lens_behind
read -r -p 'Measured front lens height in metres: ' lens_height
python - "$lab/cal/initial.json" "$f_front" "$lidar_x" "$lens_behind" "$lens_height" <<'PY'
import json
import sys
from pathlib import Path

reference = Path("docs/calibration/front-camera-2026-11-20-discs/front_camera_2026-11-20.json")
camera = json.loads(reference.read_text(encoding="utf-8"))
front, lidar, behind, height = map(float, sys.argv[2:])
camera.update(x=front + lidar - behind, z=height)
Path(sys.argv[1]).write_text(json.dumps(camera, indent=2), encoding="utf-8")
PY
python base/jetson/tools/front_cam_bag_cal.py fit "$lab/cal/discs.json" --f-from-lidar "$f_front" --lidar-x "$lidar_x" --initial "$lab/cal/initial.json" --free y,yaw,pitch --write "$lab/cal/front_camera.json"
```

Inspect the detected disk overlays and the fitted JSON. The detector refuses a
layout if extra red objects are in the picture. If that happens, keep the
original frame and make a copy with those objects masked out. Run the same
`discs` command with a different `--name`, for example `d1-masked`, and
`--image` pointing at the copy. Keep all calibration disks visible and leave
their pixels unmodified. Use the calibrated fisheye
intrinsics when the same lens and resolution can be verified. If the disc fit is
underdetermined, or its candidate changes model or intrinsics without fresh
evidence, keep the existing robot calibration and rerun the procedure with the
full calibration session. Lay out a fresh set of measured disk locations for
the check below. Copy the candidate to the Jetson only after it passes.

```bash
python base/jetson/tools/front_cam_bag_cal.py discs --session "$lab/cal/check.json" --name check --layout '35:20,-20;100:30,0,-30' --url "$front_url"
python - "$lab/cal/front_camera.json" "$lab/cal/check.json" "$f_front" "$lidar_x" <<'PY'
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, "base/jetson")
from front_camera import FrontCamera

camera = FrontCamera.load(sys.argv[1])
checks = json.loads(Path(sys.argv[2]).read_text(encoding="utf-8"))
front = float(sys.argv[3]) + float(sys.argv[4])
errors = []
for frame in checks["frames"]:
    for disk in frame["discs"]:
        ray = camera.ray(*disk["uv"])
        if ray[2] >= 0:
            raise SystemExit("Disk ray misses the floor")
        pos = camera.position - camera.z / ray[2] * ray
        want = (front + disk["front_cm"] / 100, disk["left_cm"] / 100)
        errors.append(math.dist(pos[:2], want))
worst = max(errors)
print(f"Worst floor error: {worst:.3f} m")
raise SystemExit(0 if worst <= 0.02 else 1)
PY
```

After the floor check passes, back up and install the candidate while the
robot is idle. Record lens height, scan-plane height, height spread and
floor error in [field results](field-results.md).

```bash
scp "$lab/cal/front_camera.json" "$jetson:~/hmc-follow/front_camera.json.next"
ssh "$jetson" 'cd ~/hmc-follow && if [ -f front_camera.json ]; then cp -p front_camera.json "front_camera.before-lab-$(date +%Y%m%d-%H%M%S).json"; fi && mv front_camera.json.next front_camera.json'
```

## 4. Capture and compare the bag models on the front camera

Collect 30–40 distinct frames per bag with the robot parked: the pink gift bag,
the Universiti Malaya paper bag, and the previously used bag. Include upright and
fallen poses, both sides, lighting changes, several distances, and a separate
empty-floor group. The commands below store images, logs and labels under the laptop's home directory.

```bash
python base/jetson/tools/capture_front.py "$lab/pink" --host "$front_host" --every 1 --min-diff 3
python base/jetson/tools/capture_front.py "$lab/um" --host "$front_host" --every 1 --min-diff 3
python base/jetson/tools/capture_front.py "$lab/previous" --host "$front_host" --every 1 --min-diff 3
python base/jetson/tools/capture_front.py "$lab/empty" --host "$front_host" --every 1 --min-diff 3
```

Stop each capture with Ctrl-C before moving on. Label the bags and handles in
separate per-bag label folders. Use class 0 for bag and class 1 for handle.
Run the comparison separately for each bag, setting the two ONNX variables to
local paths from the model archive. Use the empty label folder for the negative
frames.

```bash
read -r -p 'Local v3 ONNX: ' v3
read -r -p 'Local v5 ONNX: ' v5
mkdir -p "$lab/empty-labels"
for bag in pink um previous; do
  python base/jetson/tools/eval_bag_seg.py "$lab/$bag" --labels "$lab/$bag-labels" --out "$lab/$bag-overlays" --report "$lab/$bag-scores.json" --model "$v3" --model "$v5"
done
python base/jetson/tools/eval_bag_seg.py "$lab/empty" --labels "$lab/empty-labels" --out "$lab/empty-overlays" --model "$v3" --model "$v5"
```

The [v5 CPU result](../jetson/models/README.md#v5-cpu-experiment-2026-12-02)
failed the offline gates. Use these commands to compare it, and keep v3 selected.
For a future candidate, require recall of at least 0.9 on each phone bag and on
DS4's second red bag, DS4 recall and mean IoU at least as high as v3, and zero
false bags on empty frames. An engine switch also requires that candidate's
recall on these front-camera frames is at least 0.9 on each bag at mask IoU 0.5,
with no false bags on the empty floor. Record counts and hashes in
[field results](field-results.md). For an approved candidate, build a separate
engine on the Jetson while its team is present. Verify the ONNX SHA-256 from the
archive on the Jetson before building.

```bash
scp "$v5" "$jetson:~/hmc-follow/models/bag11n-seg-v5_480x640.onnx"
ssh "$jetson" 'cd ~/hmc-follow/models && sha256sum bag11n-seg-v5_480x640.onnx'
ssh "$jetson" 'cd ~/hmc-follow/models && engine_tool=$(command -v trtexec || printf /usr/bin/trtexec) && "$engine_tool" --onnx=bag11n-seg-v5_480x640.onnx --saveEngine=bag11n-seg-v5_480x640.engine --fp16 --skipInference'
```

With the arm and agent stopped by their teams, save any existing settings and
select the new engine. The shell sends one JSON object to the Jetson.

```bash
ssh "$jetson" 'cd ~/hmc-follow && if [ -f bag-model.json ]; then cp -p bag-model.json bag-model.before-v5.json; fi'
printf '%s\n' '{"model":"tuned","tuned_engine":"~/hmc-follow/models/bag11n-seg-v5_480x640.engine"}' |
  ssh "$jetson" 'cd ~/hmc-follow && cat > bag-model.json.next && mv bag-model.json.next bag-model.json'
```

Have the teams start the arm and agent. Read the arm's `bag_model` and
`bag_tuned_engine` ROS parameters and check the camera result in the agent.
```bash
ssh "$jetson" 'source ~/so100_ws/install/setup.bash; export ROS_DOMAIN_ID=42; ros2 param get /so100_pick_place bag_model; ros2 param get /so100_pick_place bag_tuned_engine'
```

To revert, restore the backup settings, or set `tuned_engine` to
`~/hmc-follow/models/bag11n-seg-v3_480x640.engine` if there was no settings file.
Use the same supervised process reload.

## 5. Run F1–F7 with one log per trial

Open `http://raspberrypi4:8081` and use the console's full Help Me Carry drive
with a real operator at or below 0.12 m/s. The operator follows the requested
pace, about 0.096 m/s at the cap. Use the real five-minute clock for F7.
Before each run note its run ID and planned stop point. For a partial trial
stop safely after the required observation. Use a clear floor for initial arm
trials. If the arm holds a bag, have the spotter supervise the release.

The state paths below are ordered milestones in `events.jsonl`. All begin
with `PRECHECK`, `READY`, `ENROLLING`, `FOLLOWING`. A staged stop can log
`ABORTED` after the required milestone.

| Trial | Repeats and state evidence | Pass measurements |
|---|---|---|
| F1 Follow | 5 runs, through `FOLLOWING`. Sample the lock indication once per second after enrollment. | Follow at least 10 m, lock for at least 90% of those samples, at most one `LOST_SEARCH`, zero contacts. |
| F2 Point | 10 selections, then `CONFIRM_CAR`, `AT_CAR`, `POINTING`. | Point from 2–3 m with arm extended. A spotter hears the right bag announced. Record both the announcement and ground truth, since the event log does not record the announcement. |
| F3 Pick | 10 picks, then `POINTING`, `PICKING`, `RETURNING`. | Photo or clip verifies the correct bag clears the floor by at least 1 cm and stays held for at least 2 s. Record slips and any contacts. |
| F4 Return and drop | 5 runs, then `RETURNING`, `DROPPING`, `DONE`, outcome `SUCCESS`. | Bag delivered, return within 1 m of the start mark, zero contacts. Measure the error with the tape. |
| F5 Avoid | 3 runs per type: small, hard to see, barrier, crowd. Check during `FOLLOWING`. | No contact, positive measured minimum clearance and a safe avoidance of each obstacle. A blocked stop without a way past is recorded as a partial result. |
| F6 Queue | 3 runs through `RETURNING`. The follower's separate run log records `queue`, while `events.jsonl` keeps `RETURNING`. | Arrange a slow queue the base can keep up with. Stay behind its tail for at least 10 s, gap at most 2 m, zero contacts. |
| F7 Full | 3 runs through `DONE`, outcome `SUCCESS`. | Correct bag delivered, no contact and success by 300 s. Score every run on the printed sheet, including partial credit. Record any safety return after the clock separately. |

Copy the two logs before starting another run. Use `mission.run_id` from the
console API. The commands log covers multiple runs and must include the
matching task start.

```bash
run=$(ssh "$pi" 'curl -fsS http://127.0.0.1:8081/api/state' |
  python -c 'import json, sys; print(json.load(sys.stdin)["mission"]["run_id"] or "")')
test -n "$run" || { echo "No mission run ID"; exit 1; }
mkdir -p "$lab/$run"
scp "$pi:~/hmc-base/logs/$run/events.jsonl" "$lab/$run/"
scp "$pi:~/hmc-base/logs/console/commands.jsonl" "$lab/$run/"
```

Create `observations.json` in the trial folder. All cases require
`contacts` (integer). Include these fields for the trial you ran:

| Trial | Additional observation fields |
|---|---|
| F1 | `distance_m`, `locked_fraction` |
| F2 | `point_distance_m`, `bag_announced`, `correct_bag` |
| F3 | `correct_bag`, `lift_cm`, `held_s`, `lift_verified` |
| F4 | `start_error_m`, `bag_delivered` |
| F5 | `obstacle` (`small`, `hard_to_see`, `barrier`, `crowd`), `minimum_clearance_m`, `avoided` |
| F6 | `queue_follow_s`, `queue_max_gap_m`, `queue_stayed` |
| F7 | `bag_delivered`, `score` (integer from the referee sheet) |

The booleans are JSON `true` or `false`. The checker reads only the three files.

```bash
read -r -p 'Trial (F1 through F7): ' trial
python base/tools/check_field_run.py "$trial" "$lab/$run/events.jsonl" "$lab/$run/commands.jsonl" "$lab/$run/observations.json"
```

Record each run as passed or failed in the Field trials table in
[field results](field-results.md), with the measured values and the location of
the private evidence. Do not publish raw logs, photos or personal identifiers.
