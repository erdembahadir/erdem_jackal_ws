# Phase 4: Gazebo checks of the tuned profile (9 Nov 2026, isolated sim, ROS_DOMAIN_ID 42, no zenoh)

**Status: Phase 4 FAILED on two checks (runaway, platform clipping). Work stopped here as instructed; the lab sheets
(Phase 5) were not updated.**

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
