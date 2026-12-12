# Bag distance handoff (2026-12-04, robot session)

## Measurements (tape, LiDAR base origin, bag centre)
| Tape (m) | Camera (m) | Error (m) |
|---|---|---|
| 0.30 | 0.47 | +0.17 |
| 0.45 | 0.638 | +0.19 |
| 0.55 | 0.74 (3 reads: 0.740, 0.741, 0.742) | +0.19 |
| 0.60 | 0.77 | +0.17 |

Camera source: tools/pick_bag_cam.py --dry-run (front_camera.json x 0.225, CAM_PAN 0.255 0.0, ARM_PAN 0.012 0.0145).
Constant offset across 30 to 60 cm. Not a scale error. Cause not yet found.

## Arm base position
- Operator tape: arm base centre is 12 cm BEHIND the LiDAR (x about -0.12 m), no sideways offset.
- Code uses ARM_PAN / Mount.pan_xy = (0.012, 0.0145). Conflict not resolved.
- Tried pan_xy = (-0.12, 0.0145): 25 of 54 test_floor_pick tests failed (IK rejects standard targets, e.g. (0.32, 0, 0.245) "out of reach, wrist 0.413 m from shoulder, arm spans 0.019 to 0.251 m"). Reverted. Backups: so100_ik.py.bak-before-pan-x-20261204-194224, tools/pick_bag_cam.py.bak-before-pan-x-20261204-194224.
- Reverted files pass tests/test_floor_pick.py + tests/test_bag_arm.py (105 passed).

## Open decisions for the arm team
1. Is the arm base really 12 cm behind the LiDAR? If yes, why does the IK/reach model assume +0.012?
2. Source of the constant +17 to +19 cm camera error (candidates: CAM_PAN, camera x, RIM_H 0.27, blob-edge detection).
3. CAM_PAN (0.255, 0.0) is in the turning-centre frame, measured 2026-11-24. Needs their check.

## Robot state at time of writing
- bag_arm.py running (restarted by agent 18:06). Pick and drop not started this session.
- Torque: OFF (operator confirmed by hand; Pi status does not report torque).
- Pi refused "torque off" with "send rest first" because state was torque_off; not sent rest.
- Nothing moved; base not driven this session.
- Bag currently ~0.55 m from LiDAR, outside reach window 0.20 to 0.50 m.

## Do not
- Do not pick until items 1 and 2 are settled and a tape-measured point agrees with the camera.
- Do not edit front_camera.json x without the CAM_PAN pairing (see front_camera.json x_fix_note).

## Update (operator tape, after first note)
- Arm base is 10 cm HIGHER than the LiDAR and 12 cm BEHIND it (no sideways offset).
- Code: LIDAR_Z = 0.245 (so100_ik.py:87, LiDAR above floor); Mount base_z = 0.305 above floor.
  If the LiDAR is 0.245 m above the floor, a 10 cm higher arm base is about 0.345 m, not 0.305 m. Conflict to resolve with the arm team (height, reach and grasp height, not the horizontal bag distance).
- Pan x: code +0.012, operator -0.12. Tried -0.12 earlier: 25 of 54 IK tests failed. Reverted.
- Detection: dry-run overlay box covers only the TOP of the bag (operator check). Foot row 257 px. Box may not be the whole bag, so the bottom edge used for distance may be wrong. Not yet confirmed.
- Wheel test check (Pi): "wheel test not ok or older than 3600 s"; last verdict ok, age 10887 s. Run robotctl check wheel on the Pi with area clear (bag at about 55 cm is inside the 35 cm guard; check clearance).
