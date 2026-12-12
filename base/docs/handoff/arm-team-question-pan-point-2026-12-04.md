# Question for the arm team: arm pan point (2026-12-04)

## The question
Is the arm base centre 12 cm behind the LiDAR (x ≈ −0.12 m, no sideways offset)?

The code uses `ARM_PAN = (0.012, 0.0145)` in `tools/pick_bag_cam.py` and `Mount.pan_xy` in `so100_ik.py`. The operator's tape says −0.12 m.

## Why it matters
The bag-distance path reads the bag about 17–19 cm too far at every distance tested. Changing the pan point to −0.12 m would plausibly fix that, but it also breaks 25 of 54 `test_floor_pick` tests (IK rejects standard targets, e.g. (0.32, 0, 0.245): "wrist 0.413 m from shoulder, arm spans 0.019 to 0.251 m"). So it is not changed. It needs your decision.

## Tape vs camera (bag centre, LiDAR origin)
| Tape (m) | Camera (m) | Error (m) |
|---|---|---|
| 0.30 | 0.47 | +0.17 |
| 0.40 | 0.584 | +0.18 |
| 0.45 | 0.638 | +0.19 |
| 0.55 | 0.74 | +0.19 |
| 0.60 | 0.77 | +0.17 |

Sideways: tape 0 m, camera reads y = −0.08 m on the 0.40 m bag (not seen in the earlier table).

Camera source: `tools/pick_bag_cam.py --dry-run`, front_camera.json x 0.225, CAM_PAN (0.255, 0.0), ARM_PAN (0.012, 0.0145), RIM_H 0.27 (fallback).

## Please answer
1. Is the arm base 12 cm behind the LiDAR, with no sideways offset? (yes / no / other value)
2. If yes, should `ARM_PAN` and `Mount.pan_xy` both move to that value, and should the 25 failing IK tests be updated or the reach model changed?
3. Is `CAM_PAN` (0.255, 0.0), measured 2026-11-24 in the turning-centre frame, still correct?
4. Is RIM_H 0.27 m the right bag rim height? (the run used the fallback)

## Status
- Nothing moved; base not driven. Bag not picked.
- Keep the 0.20–0.50 m reach window in force until this is answered.
- Code is unchanged. Backups: `so100_ik.py.bak-before-pan-x-20261204-194224`, `tools/pick_bag_cam.py.bak-before-pan-x-20261204-194224`.
