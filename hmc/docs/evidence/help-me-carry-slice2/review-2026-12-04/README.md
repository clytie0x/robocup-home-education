# December 4 regression evidence

The executive preserves TIME_LIMIT when drop feedback arrives after the mission limit.
The regression follows public inputs: arrival at 295 s, clock expiry at 300 s and
successful, failed or NOT_HOLDING drop feedback at 305 s. NOT_HOLDING also clears
carrying without a pending timeout. See AT-62 and tests/test_flow.py.

pytest.txt is the complete HMC suite; flow-timeout.txt is the focused regression run.
run.txt, score.txt and timeline.csv are a fresh default scenario. The scenario earned
1115/1115 in 65.1 simulated seconds and ended in done. matplotlib was unavailable,
so no new trajectory image was generated. Historical map and robustness evidence
outside this directory has not been regenerated or changed.

These are Windows offline checks, with Python 3.15.2. They do not exercise real ROS,
servo movement, camera/audio devices, the GPU models or physical stopping distances.
