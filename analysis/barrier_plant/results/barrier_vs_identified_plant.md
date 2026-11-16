# Lateral safety barrier against the identified lateral plant (model / log analysis only, 17 Nov 2026)

Code: `analysis/barrier_plant/barrier_model.py` (line-by-line Python port of `lateral_barrier` in `barrier.hpp`, plus a closed loop against a "true" yaw plant). No robot, no config change.

**Caveat on the 0.66.** The gain k = 0.66 / lag 0.40 s comes from a closed-loop least-squares fit (`analysis/lateral/results/lateral_validation.md`, A3) with R2 only 0.17-0.53; dead time and lag are not separable, and the 26 Oct sysid behind the barrier (0.89-0.93) was an open-loop test. Treat 0.66 as a plausible lower bound, not a measured plant. The simulations below are a few illustrative runs, not a campaign.

## 1. Which barrier condition depends on the gain
Only `lateral_min_margin` (barrier.hpp) and thereby the single admissibility test `margin >= lateral_d_min (8 mm)`. The gain enters twice:
- **outward phase:** `gain_max = 1.25` multiplies the modelled yaw rate while it turns the robot toward the edge (`ps += gain*r*dt`); a lower real gain is conservative here;
- **recovery phase:** `gain_min = 0.85` in the turn-back (`ps += gain*r*dt`) and in the braking speed `sqrt(2 a_w gain_min |psi|) / gain_min`; a lower real gain makes the real turn-back slower than predicted.
`gain_min/gain_max` (and hold 0.10 s, horizon 3 s) are struct defaults: `control_robot.yaml` / the node declare only `lateral_d_min`, `lateral_a_w`, `lateral_t_dead` (0.12), `lateral_tau_w` (0.15). The longitudinal barrier and the 15 mm / 5 mm `y_warn` / `y_estop` limits do not use the gain. The invariance argument (prediction admissible now -> a recovery that stays admissible exists) needs the real response inside the model envelope: gain in 0.85-1.25 and dead time + lag <= 0.12 + 0.15 s.

## 2. Margin with 0.66 / 0.40 s (forced w = +-0.5 rad/s adversary, 0.278 m/s, start y = 0, yaw = 0, barrier on)
Minimum actual footprint-to-side-edge margin, the two directions (requirement 5 mm, barrier target 8 mm):

| true plant | + / - [mm] |
|---|---|
| model (k 1.0, lag 0.15, T 0.12) | 8.0 / 8.0 |
| k 0.66, model lag | 7.6 / 3.5 |
| k 0.66, lag 0.40, T 0 | 7.5 / **-0.6** |
| k 0.66, lag 0.10, T 0.30 (lag as dead time) | **-6.2** / **-0.5** |
| k 0.66, lag 0.40, T 0, + kinematic gain 1.28 (dy/dt) | 6.2 / **-7.1** |

(The +/- asymmetry comes from the sign convention of the "outward" test at psi = 0, not from the plant.)

**Result:** with the identified plant the barrier no longer holds the 5 mm requirement in the forced-w case: the footprint reaches the edge (-0.6 to -7 mm); with gain 0.66 alone (model lag) it is 3.5 mm. The model's margin guarantee (>= 8 mm) and the invariance argument do not carry over: both the gain (0.66 < gain_min 0.85) and the lag (0.40 s > 0.27 s) lie outside the assumed envelope. If the true plant is the 0.89-0.93 of the 26 Oct sysid, the argument stands. The question is open until the plant is identified in open loop (docs/LAB_NEXT.md, item a).

## 3. Logged faults and near-faults
Every lateral safety fault in the 11 / 13 Nov runs is `estop,lateral_limit` (estimate margin < 5 mm); events from the quicklooks:

| run | first barrier event | estop,lateral_limit | note |
|---|---|---|---|
| box_pid_r1 (11 Nov) | 59.2 | 59.2 | same cycle |
| box25_pid_r1 | 76.8 | 76.9 | 0.1 s |
| box25_pid_r2 | 48.8 | 50.2 | barrier active 1.4 s before |
| box25_smc_r2 | 38.1 | 38.2 | 0.1 s |
| box25_pid_r3 | 29.3 | 29.3 | same cycle |
| box25_pid_r4 | 57.8 | 57.8 | same cycle |
| box25_smc_r4 | 44.8 | 44.8 | same cycle (late localizer) |
| rand_pid_decel | none | 18.2 | no barrier; not a box run |

In 6 of 7 box faults the barrier and the limit fire within 0.1 s: a step in the estimated y / yaw (box impact, lidar tilt artefact up to +-50 mm) rather than a slow approach the barrier failed to arrest, which the gain mismatch would produce. Only pid_r2 (barrier active 1.4 s) is compatible with a slow-recovery failure. The log therefore **neither confirms nor excludes** the mismatch; the pose is the lidar/EKF estimate, not ground truth. Not consistent with a plant-gain explanation: the fast/slow fault split (5/6 vs 0/5), since the barrier model does not depend on the controller.

## Paper
Do not state that the barrier guarantees 5 mm on the robot; say it is verified in Gazebo (6.3-8.9 mm) with the 0.85-1.25 gain envelope, and that the identified hardware plant (k about 0.66, lag about 0.40 s, low-R2 closed-loop fit) lies outside it.

## Addendum (17 Nov): the same fit method on the 26 Oct open-loop floor steps
`lateral_excitation.py --open-loop-bag sysid_angular_steps_20261026_161224` (+-0.3 / +-0.6 rad/s, 1.5 s holds): gyro gain k 0.89 (steady 0.92-0.94 per step), T 0.06 s, tau 0.10 s, R2 0.99. So the barrier's 0.85-1.25 / 0.27 s envelope matches the open-loop large-signal plant; the 0.66 / 0.40 s of the closed-loop fit (R2 0.2-0.5) is either a small-signal effect (deadband / stiction at the 5-10 mrad/s commands of station keeping) or a fitting artefact. The lab sheet (`docs/LAB_NEXT.md` a2) tests this with +-0.1 rad/s open-loop steps.
