# Phase 4: Gazebo checks of the tuned profile (9 Nov 2026, isolated sim, ROS_DOMAIN_ID 42, no zenoh)

**Status, 9 Nov:** Phase 4 FAILED on two checks (runaway, platform clipping); work stopped there.
**Update, 10 Nov:** both are fixed after your decisions and retested (section 4 at the end). All checks pass.

## 1. Protocol at 1.0 km/h, tuned profile, one run per controller: PASS

Gazebo (localizer pose) against Simulink (robot model, nominal lag case, 3 seeds). The protocol bags are in
`~/erdem_jackal_data/protocol_gz_tuned/`.

| | Belt-start peak, Gazebo / Simulink | Difference | x-step overshoot, Gazebo / Sim | x-step settling, Gazebo / Sim | Console STOP peak, Gazebo |
|---|---:|---:|---:|---:|---:|
| PID (kp 2.58, ki 2.58, kd 0.18) | −42.9 / −38.4 mm | 4.5 mm | 29.1 / 25.5 % | 3.0 / 2.8 s | +45.6 mm |
| SMC (λ 1.82, K 0.26) | −56.7 / −54.9 mm | 1.8 mm | 11.6 / 9.4 % | 4.1 / 4.9 s | +56.6 mm |
| ADRC (wc 0.044, wo/wc 48) | −95.0 / −98.9 mm | 3.9 mm | 0 / 0 % | not settled / not settled | +102 mm |

- **No difference above 10 mm.**
- The first PID attempt stalled: sim time advanced 25 s in 53 minutes of wall time while MATLAB jobs ran on the same PC.
  It was rerun alone and completed in 262 s.

## 2. Platform acceleration clipping during the protocol: FAILED (small)

Method:
- record the diff_drive_controller's limited output (`platform_velocity_controller/cmd_vel_out`, `publish_limited_velocity`)
  next to its input (`platform/cmd_vel`);
- compare each output with the last three inputs: without clipping, one of them must match exactly.

| | Outputs not matching any recent input | Largest v deviation | Largest w deviation (turning-radius scaling) |
|---|---:|---:|---:|
| PID | 6 of 6140 | 2.0 mm/s | 4e-5 rad/s |
| SMC | 7 of 6194 | 0.2 mm/s | 1e-4 rad/s |
| ADRC | 6 of 6143 | 3e-6 (numerical) | 6e-5 rad/s |

- **Cause: timing jitter.** The supervisor limits each step to a_max × dt, with dt the measured time between controller
  commands. An occasional 22 ms gap allows 1.9 × 0.022 = 0.042 m/s, while the platform allows 2.0 m/s² × 0.020 s =
  0.040 m/s per update. The PID's largest input step was 0.0418 m/s.
- **Effect:** negligible (≤ 2 mm/s on 0.1 % of the cycles; w changed by ≤ 1e-4 rad/s). But the requirement was "never".
- **Possible fixes, not applied:**
  - cap the supervisor's dt at the nominal period (1/rate) in its acceleration limit;
  - or lower a_max to ~1.8 m/s².

## 3. Runaway test (faulty controller output on a running belt, 1.0 km/h): FAILED

Script `runaway_gz.py`:
- controller and supervisor are started as separate processes with the robot configuration and the profile;
- after 15 s of station keeping, controller_node is killed and a constant `/treadmill/cmd_vel_raw` is published at 50 Hz:
  v = +v_max (forward) or v = v_min = −0.2 m/s (backward);
- the footprint margin comes from the ground-truth pose and the supervisor's geometry.

| Profile, direction | TTC margin | First fault after injection | Minimum margin | Result |
|---|---|---:|---:|---|
| tuned, forward (v 1.0) | none | 1.14 s | **−25.8 mm** (into the hood; x 0.471) | reaches the hood |
| tuned, backward (v −0.2) | none | 1.87 s | **−0.42 m** (x −0.869) | leaves the belt at the rear |
| tuned, forward | 0.5 s | 0.55 s | **−25.7 mm** | reaches the hood |
| tuned, backward | 0.5 s | 0.81 s | **−0.42 m** | leaves the belt at the rear |
| baseline (old gains and limits), forward (v 0.7) | 0.5 s | 1.49 s | **−25.4 mm** | reaches the hood |
| baseline, backward | 0.5 s | 1.66 s | **−0.42 m** | leaves the belt at the rear |

As prescribed, a speed-dependent (time-to-collision) margin was added and the test rerun:
- **The change:** `margins.ttc_time` (0.5 s in control_robot.yaml): the front and rear limits grow by ttc_time × the
  estimated ground speed toward the edge.
- **Tests:** `test/test_supervisor_ttc.py`, 4 pass.
- **Effect:** the fault now starts about twice as early, but the outcome does not change.

**Root cause (a design gap, already present with the robot's current configuration):**
- With `fault_mode walk` and a valid estimate, a position-limit fault enters **`fault_track`**.
- `fault_track` keeps **forwarding the controller's command** (`raw_v_`) with no time limit. That is the intended
  behaviour against pushes on the real belt (FAULT_BEHAVIOUR.md).
- A controller whose output is stuck at a limit therefore drives through the limit in fault_track, whatever margin
  triggered it.
- The supervisor's own fallback law is used only when the controller is silent.

**Options (not implemented; your decision):**
- in `fault_track` after a longitudinal limit, do not forward a command that drives further toward the violated edge:
  clamp it, or switch to the fallback law, which steers to the setpoint;
- detect a stuck or saturated controller output (|v_cmd − v_b_hat| at the limit for > N cycles while the margin shrinks)
  and switch to the fallback law;
- keep fault_track as it is, but treat a controller-output fault as out of scope for the supervisor.

Any of these changes the fault behaviour, which was decided to stay as it is. It needs your decision first.


## 4. Update 10 Nov: braking-distance barrier and rate-limit cap (your decisions), retested

**Rate-limit interval.** The supervisor's acceleration limit now uses at most 20 ms per step (`rate_limit_dt_max` 0.02),
instead of the measured interval. Protocol rerun at 1.0 km/h, tuned profile (`~/erdem_jackal_data/protocol_gz_barrier/`):

| | Outputs not matching a recent input | Largest v deviation |
|---|---:|---:|
| PID | 15 of 6387 | **1.0e-4 m/s** (was 2.0e-3) |
| SMC | 17 of 6374 | 2.2e-4 m/s |
| ADRC | 21 of 6367 | 7.4e-5 m/s |

The ADRC never comes near the acceleration limit (0.43 m/s² peak) and shows the same level, so what is left is timing
noise between the two streams, not clipping. **The platform no longer clips.**

**Braking-distance velocity barrier** (`barrier.hpp`, in `safety_supervisor_node.cpp` after the phase's rate limit, in
every phase while the estimate is valid):
- **The rule:** the wheel command is capped so that the lab-frame speed toward an edge, x_dot = v cos(psi_hat) - v_b_hat,
  satisfies d - d_min >= x_dot T_d + x_dot^2 / (2 a_brake). d is the footprint-to-edge distance (yaw-rotated footprint).
- **T_d = 0.25 s:** the measured actuator + estimation delay. The sysid upper corner is dead time 0.10 s (incl. the 0.08 s
  MCU reporting delay) + lag 0.125 s = 0.225 s from command to estimate; one 20 ms cycle added, rounded up.
- **a_brake = 1.5 m/s².**
- **d_min = 0.05 m:**
  - with 0.03 m the forward runaway stopped 1.5-1.7 cm from the hood (fail): the robot overshoots the braking curve by up
    to ~1.5 cm at 0.7 m/s;
  - with 0.05 m it stops 3.4-3.7 cm away.
- **Inputs:** x_hat, psi_hat, v_b_hat only. With an invalid estimate the existing fault_walk path applies.
- **fault_track** is otherwise unchanged: it still forwards the controller's command, now capped by the barrier.

**Runaway test, Gazebo, 1.0 km/h, controller output forced** (`runaway_gz.py`, TTC margin off, barrier on). Pass = the
footprint never within 2 cm of the hood or the rear end:

| Profile | Forced output | Min. to hood | Min. to rear end | Min. to side edge | Pass |
|---|---|---:|---:|---:|---|
| tuned | +v_max (1.0) | **3.39 cm** | 47.6 cm | 3.4 cm | yes |
| tuned | -0.2 m/s | 41.6 cm | **4.27 cm** | 3.3 cm | yes |
| tuned | 0 (wheels stopped, joystick-release case) | 41.6 cm | **4.36 cm** | 3.4 cm | yes |
| tuned | lateral: v = v_b_hat, w = +w_max | 38.5 cm | 35.3 cm | **-2.35 cm** | longitudinal yes; **side edge crossed** |
| baseline | +v_max (0.7) | **3.69 cm** | 47.5 cm | 3.3 cm | yes |
| baseline | -0.2 m/s | 41.6 cm | **4.36 cm** | 3.4 cm | yes |
| baseline | 0 | 41.6 cm | **4.37 cm** | 3.5 cm | yes |
| baseline | lateral | 38.3 cm | 23.4 cm | **-2.35 cm** | longitudinal yes; **side edge crossed** |

- **Lateral:** there is no lateral barrier yet. With w forced to +w_max the robot yaws to about 15° and the footprint ends
  2.35 cm past the side edge, in both profiles. In Gazebo it rests against the side; on the robot it would leave the belt
  at the side. Not fixed (your item 1 asked to report it).

**Barrier in normal operation:** the tuned PID, SMC and ADRC protocol runs at 1.0 km/h (the same Gazebo runs as above) have
**0 supervisor events**. The barrier never activated. Their belt-start peaks:

| | Belt-start peak |
|---|---:|
| PID | -42.2 mm |
| SMC | -54.1 mm |
| ADRC | -97.6 mm |

These match the first Gazebo runs.

**TTC margin: off** (`margins.ttc_time` 0 in control_robot.yaml; the parameter and its tests stay):
- it did not change the runaway outcome without the barrier;
- with the barrier all longitudinal cases pass without it;
- it only starts the fault earlier, which is not needed;
- and it could fault on normal fast motion near the limits.


## 5. Update 10 Nov: lateral barrier

**Requirement:** keep the yaw-rotated footprint >= 5 mm from each side edge, in every phase with a valid estimate, changing
only w. It never increases the longitudinal command; it may override w to turn away. Design: `barrier.hpp`
`lateral_barrier`, and `docs/FAULT_BEHAVIOUR.md`.

**What it took to get there (Gazebo, forced +-w_max):**

| Version | Worst side approach | Why it fell short |
|---|---:|---|
| 1st: pure delay T_d + acceleration limit, pipeline = last output | -2.1 cm | pipeline not modelled |
| 2nd: exact pipeline by time, yaw gain 0.85-1.25 | -1.8 cm | the forced command crept through in 40 ms bursts |
| 3rd: dead time 0.12 s + first-order lag 0.15 s (sysid structure), hold 0.1 s | 2.3-5.9 mm | short of 5 mm |
| **final: prediction target 8 mm** | **6.3-8.9 mm** | - |

The estimate tracked the truth within ~2 mm throughout, so the shortfalls were model errors, not estimation errors.

**Gazebo runaway, final.** w forced to +-w_max, v = belt-speed estimate; pass = side margin >= 5 mm:

| Profile | Belt | w | Min. to side edge | Max yaw | Pass |
|---|---|---:|---:|---:|---|
| tuned | 1.0 km/h | +0.5 | 8.9 mm | 3.8 deg | yes |
| tuned | 1.0 km/h | -0.5 | 7.5 mm | 3.4 deg | yes |
| tuned | 1.5 km/h | +0.5 | 8.3 mm | 3.4 deg | yes |
| tuned | 1.5 km/h | -0.5 | 6.3 mm | 3.2 deg | yes |
| baseline | 1.0 km/h | +0.5 | 7.4 mm | 3.3 deg | yes |
| baseline | 1.0 km/h | -0.5 | 7.3 mm | 3.5 deg | yes |
| baseline | 1.5 km/h | +0.5 | 7.9 mm | 3.3 deg | yes |
| baseline | 1.5 km/h | -0.5 | 6.4 mm | 3.8 deg | yes |

- **No lateral fault phase occurred:** the supervisor stayed `normal`, because the barrier keeps the robot off the 5 mm
  fault margin.
- **Longitudinal runaway rechecked with the lateral barrier in place** (tuned, 1.0 km/h):
  - forward: 3.40 cm from the hood;
  - backward: 4.31 cm from the rear end;
  - wheels stopped: 4.40 cm from the rear end.

  All pass, unchanged.

**Normal protocol runs (tuned profile, 1.0 km/h, `~/erdem_jackal_data/protocol_gz_lateral/`):** PID, SMC and ADRC, each
with the y +10 mm step. **0 supervisor events in all three**, so neither barrier ever activated.

| | Belt-start peak | y-step overshoot (lidar / truth) |
|---|---:|---:|
| PID | -44.1 mm | 2.1 / 0 % |
| SMC | -55.5 mm | 20.8 / 16.3 % |
| ADRC | -96.1 mm | 0 % |

- **The PID's y-step overshoot scatters between runs:** 26.6 %, 11.5 % and 2.1 % in the three Gazebo PID runs (the 11.5 %
  run is before the lateral barrier). With no barrier event the barrier returns the command unchanged, so this is
  run-to-run noise: a 10 mm step measured against a 1 mm band on a noisy lidar pose.
