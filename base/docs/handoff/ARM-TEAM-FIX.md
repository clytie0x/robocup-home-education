# Arm base position fix: for the arm team (2026-12-04)

## What the operator measured (tape)
- Arm pan axis (arm base centre) is 12 cm BEHIND the LiDAR centre: x = -0.12 m in the LiDAR (robot) frame.
- Arm base is 10 cm HIGHER than the LiDAR.
- No sideways offset (operator). The code's y = 0.0145 needs your check; the operator said "no sideway off", so y may be 0.0.

## Where the wrong values are now
- so100_ik.py, class Mount, line ~158: pan_xy=(0.012, 0.0145). Should be (-0.12, y).
- so100_ik.py, docstring line ~15: same pan_xy text.
- so100_ik.py line ~87: LIDAR_Z = 0.245 (LiDAR above floor).
- so100_ik.py Mount base_z = 0.305 (arm base above floor). With the LiDAR at 0.245 and the base 10 cm higher, this should be about 0.345. Confirm with a tape on the floor-to-base height, since 0.305 was measured as 30 to 31 cm.
- tools/pick_bag_cam.py line ~39: ARM_PAN = (0.012, 0.0145). This is a second copy of the same value. It feeds bag_choice.py (the flow's look_bags, bag_choice.py line ~117), so the flow's bag x,y use it. Better to import it from so100_ik.Mount so there is one source.
- CAM_PAN = (0.255, 0.0) in tools/pick_bag_cam.py and bag_look.py: turning-centre frame, measured by the arm team on 2026-11-24. Do NOT change it from this tape. Check it in the same pass.
- front_camera.json x = 0.225: do not change without the CAM_PAN pairing (see its x_fix_note).

## What breaks if only x changes
- I tried pan_xy = (-0.12, 0.0145). 25 of 54 tests in tests/test_floor_pick.py failed, e.g. ik((0.32, 0, 0.245)) returned "out of reach: the wrist would be 0.413 m from the shoulder, the arm spans 0.019 to 0.251 m". Reverted.
- Tests that hard-code the old value: tests/test_floor_pick.py lines ~33, 34, 40, 41 (MountTest), and test_bag_arm.py lines ~219, 221. Update them to the new value; the standard floor targets must still be reachable. A bag at 0.45 m from the LiDAR is about 0.57 m from the new pan axis, which may be outside the arm's reach, so check that too.
- Baseline before any change: tests/test_floor_pick.py and tests/test_bag_arm.py, 105 passed (current reverted code).

## Camera offset (separate from the pan fix)
- Camera reads +17 to +19 cm too far, constant at 30, 45, 55, 60 cm tape points (table in handoff/bag-distance-2026-12-04.md).
- Overlay box covers only the TOP of the bag, so the bottom edge used for distance may be wrong. Check which detector (segmenter or red fallback) produced the box.

## Verify
1. Run the two test files: all pass.
2. Tape the bag at 30, 45, 55 cm from the LiDAR centre. Run: cd ~/hmc-follow && python3 tools/pick_bag_cam.py --dry-run (reads the camera, never moves the arm). Three reads each; spread under 5 cm.
3. Agreement within about 3 cm of tape after the fix. Until then, no pick.

## Making the console use it
- bag_arm.py loads so100_ik at start, and flow's look_bags uses bag_choice.py. Restart both through the agent on 127.0.0.1:8090 (POST /start {"name": "arm"} and {"name": "flow"}). Restarting arm does not move the arm.
- Restart only with the arm not holding anything, torque state known (operator checked torque OFF by hand at 20:34; the Pi does not report torque), and someone at STOP.
- Reload check: the flow's first bags_seen after restart should match the dry-run.

## Current robot state (2026-12-04 ~20:35)
- Arm program: running (restarted 18:06). Flow: stopped (code 0).
- Torque: off (operator hand check). Pi refused torque-off with "send rest first" (state torque_off).
- Bag: red, about 55 cm from LiDAR, reads x 0.74 m (outside 0.20 to 0.50 m reach window). Nothing picked, base not moved this session.
- Wheel test: last verdict ok, age 10887 s; re-run "robotctl check wheel" on the Pi with area clear.

## Test result of the approved x change (2026-12-04 ~20:50)
- Applied pan_xy and ARM_PAN x = -0.12 (y unchanged, height unchanged).
- tests/test_floor_pick.py + tests/test_bag_arm.py: 25 failed, 80 passed (same 25 as before). Files reverted to the passing version (backups *.bak-armteam-20261208-153829).
- Failures are not stale numbers: standard floor targets are out of reach with pan x = -0.12 (e.g. (0.32, 0, 0.245) needs wrist 0.413 m from shoulder, arm spans 0.019 to 0.251 m). The reach/IK model needs a matching change, or the 12 cm value needs rechecking.
- Also one new failure: tests/test_bag_arm.py::PickTest::test_without_a_camera_it_homes_then_picks_at_the_default_top.
- Next for arm team: decide the reach model (or re-measure the offset), then the 25 tests must pass before any restart.

## Field observation (2026-12-08 ~17:55, operator at robot)
- Console pick_bag (picks/20261208-175432-pick_bag.json): SUCCESS_UNVERIFIED. Phases look, down, grasp, carry, check. Arm then reported "I am already holding something" with torque on.
- Carry moved the arm to the side before it stopped (operator saw this; the carry phase lifts and swings the bag away).
- Hover-only at robot x 0.32 m, y 0.00 m (floor_pick.py, console-started): operator reports the gripper stopped about 6 cm BEHIND the tape mark. Direction (toward or away from the LiDAR) to be confirmed.
- Operator suspects the console computes the position from the arm pan base. That is the value in question (+0.012 m in code vs -0.12 m by tape).
- Not yet confirmed whether the bag is in the gripper.

## Gripper position by hand (operator, 2026-12-08, after the hover/pick)
- Gripper is 19 cm from the LiDAR centre and 25 cm from the arm pan base (measured from the gripper).
- 25 cm from the pan base is about the arm's full reach (URDF limit 0.251 m from shoulder), so the arm was near full extension.
- Triangle check: |25 - 19| = 6 cm, so the pan base must be at least 6 cm from the LiDAR. The code's pan x of +0.012 m (1.2 cm) cannot satisfy both measurements. The tape value -0.12 m can.
- Solving the two distances with pan at (-0.12, 0.0145): gripper is about (0.07, 0.18) or (0.03, -0.19) in the LiDAR frame. Both are about 0.30 m from the tape mark at (0.32, 0.00), i.e. far off, not 6 cm short.
- This contradicts the 6 cm "behind the tape" observation. Both cannot be true with the 19 cm LiDAR distance: a gripper 19 cm from the LiDAR cannot be 6 cm short of a mark 32 cm from it. One of the readings (19 cm, 25 cm, or the 6 cm estimate) is wrong. Re-measure all three with the arm at rest, and state which point each measurement was taken from.
- Planner reported HOVER OK at (0.32, 0.00, 0.245).
- Measurement error of a few cm; confirm left/right with the operator and re-measure with the arm at rest.

## Jaw-tip measurement at rest (operator, 2026-12-08 ~18:05) - supersedes the 19 cm / 25 cm gripper numbers
- Jaw tip: x +0.10 m, y 0.00 m from LiDAR centre.
- Jaw tip: x +0.20 m, y 0.00 m from arm pan base.
- Pan base x from LiDAR = 0.10 - 0.20 = -0.10 m; y = 0.00 m (both points on the same y line).
- Tape value -0.12 m agrees within 2 cm. Code value +0.012 m is about 11 cm off. Supports the tape sign and size, not the code.
- Bag (red, operator placed): x 0.32 m, y 0.00 m from LiDAR centre, i.e. about 0.42 m from the pan base.
- The arm's stated reach (0.19 to 0.25 m from shoulder, URDF) is shorter than 0.42 m. The bag looks out of reach at grasp height. Arm team to confirm whether the reach figure is measured from the shoulder or the pan axis.
- Arm state at rest: torque_off, holding False, not busy (agent /arm, 18:05). Bag not in gripper.
