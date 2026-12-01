# Help Me Carry at 0.12 m/s: study protocol

Protocol date: 2026-12-02. Rulebook 2025.1 §5.1, printed pages 39–41
(PDF pages 45–47), is the scoring authority. The operator leads the robot to
the unknown car, points at the bag, and the robot picks the specified bag.
The obstacle order is set by the referees. Joining the queue is optional.
A re-reach scores 200 and joining and staying in the queue scores 300.
The five-minute cutoff is absolute. The sheet deducts 50 for a dropped bag.
Operator recovery costs 50, 100, 150 or 200 points by type when the robot scores
afterwards, up to 250 total. This study leaves the referee and score sheet intact.

## Question and scope

Can a change confined to the optional queue improve score in the first 300 s at
0.12 m/s? The hardware assessment reports 60/60 timeouts at that speed. The
existing ladder is the closest reproducible procedure. Its runner uses
`hmc.task.Task`, a separate executive from the Pi console's `hmc.flow.HmcFlow`.
Claude independently confirmed that none of the existing replay or virtual
operator tools connects the Pi executive to the ladder's simulated world.

The study uses the ladder's final rung, with the real-base software limits,
0.12 m/s cap, realistic sensor noise, ten passers-by, robot sensors and
calibrated SLAM odometry. It uses the same simulated chassis, sensing,
planning, follower, return route and referee for every run. The event
adapter uses the simulator's bag and follow handlers as stand-ins for the
Pi and arm. Scripted confirmations replace speech timing and recognition.
The arm stand-in manipulates the bag in simulation. This cannot measure
camera failures, real grasp time, hardware outages, actual operator reactions,
or which commit is deployed. Score earned after 300 s is outside the study.

## Policies

- `current`: run the repo's `HmcFlow` through the event adapter and allow
  the existing simulated queue behavior.
- `skip-queue`: preserve following, bag selection, pick and return. Decline the
  optional queue at the first return step. Reuse the normal breadcrumb return.
- `budget-queue`: decline the queue at the first return step when time left is
  below the saved-route distance divided by 0.12 m/s plus 10 seconds. The
  allowance is the existing stationary queue line-up budget. Use observed
  breadcrumbs and believed position, with no map knowledge ahead of the robot.

The queue may cost time or add points. The always-skip case bounds that tradeoff
for these maps. The budget case preserves an attempt when the route estimate
leaves time. Neither policy changes the order of required actions.
The older `Task` is an adapter control and has no role in selecting a winner.

## Runs and decision

Cross the six names in `hmc.maps.MAPS` with red, blue and green. Use seeds
0 through 19 for development, and 20 through 39 for the test set. Each split
has 360 map/bag/seed cells. Run all policies on development. Choose the
alternative with the largest positive mean paired score difference against
`current`, breaking ties in favor of `budget-queue`. If neither improves, run
only the baseline on test for an estimate of current simulated performance.
A variant that never reaches its intervention has the same result as the
baseline in that cell and can reuse it. Run the selected alternative and the
baseline on test once.

Record total points, timed-out runs, and contact episodes. One episode is
a transition into overlap of the robot outline with any person or obstacle.
Record state at cutoff and each score row for interpretation. Bootstrap
10,000 times with RNG seed 51, resampling the 20 seed blocks and keeping
all map/bag pairs inside each block. Report 95% percentile intervals for
means and paired differences. For the secondary signed-rank analysis, use
paired mean score differences per seed block, report zeros, ties and symmetry
of the nonzero differences, and use a two-sided sign permutation of the
signed ranks. With all zeros the paired difference is exactly zero in the
observed sample and there is no signed-rank statistic to interpret.

Change production only if a lawful variant wins on test with the 95%
interval entirely above zero, without an increase in contact episodes.
The simulation adapter and this protocol must be committed before the
first development run. Confirm the adapter can complete an ideal scenario
on a development seed and test its command mapping. Keep test seeds sealed
through development. Report every tested policy and record the commit,
runtime, command, number of runs, results and SHA-256.
