# Controller comparison protocol in Gazebo (6-7 Nov 2026)

## 7 Nov: PID, SMC and ADRC at the same worst-case Ms (current)

All three controllers tuned to the PID's worst-case modulus margin (treadmill_matlab `design/ms_rule/ms_rule.md`; PID
unchanged, SMC retuned, ADRC new as a plugin). 1.0 km/h, belt ramp 0.2 m/s^2, 3 repeats each, interleaved
(`~/erdem_jackal_data/protocol_gz_ms/`, `runner_105609.log`): all nine complete, supervisor `normal` throughout, no
repeats needed.

    sim_mode && python3 analysis/comparison_gz/run_protocol_gz.py --ctrl pid smc adrc --kmh 1.0 --repeats 3 --out ~/erdem_jackal_data/protocol_gz_ms
    python3 analysis/comparison_gz/compare_gz_simulink.py         # results/gz_vs_simulink.md, results/gz_vs_simulink_transients.png

| 1.0 km/h, mean of 3 | PID Simulink matched | PID Gazebo | SMC Simulink matched | SMC Gazebo | ADRC Simulink matched | ADRC Gazebo |
|---|---:|---:|---:|---:|---:|---:|
| Belt-start x peak [mm] | -55.0 | -56.0 | -54.1 | -55.3 | -111 | -109 |
| Console STOP x peak [mm] | 54.0 | 55.1 | 53.0 | 55.1 | 109 | 110 |
| x step overshoot [%] | 21.4 | 23.5 | 15.6 | 17.0 | 0 | 0 |
| x step settling [s] | 4.3 | 4.4 | 4.9 | 5.0 | 16.9 | 17.4 |
| y step overshoot [%] | 11.4 | 19.9 | 13.4 | 10.8 | 10.8 | 6.3 |
| Steady x RMS [mm] | 0.51 | 0.51 | 0.56 | 0.55 | 4.1 | 4.1 |
| Steady y RMS [mm] | 0.40 | 0.86 | 0.40 | 0.83 | 0.40 | 1.11 |
| Computation per cycle, median [us] | - | 9.5 | - | 11.4 | - | 9.8 |

- **Longitudinal: Gazebo matches the model within 1-3 mm for all three**, including the ADRC's slow loop (belt start
  -109 against -111 mm, x step settling 17.4 against 16.9 s).
- **Lateral: the known gap remains** (steady y RMS about 2x in Gazebo; y-step overshoot spread over the repeats). The
  ADRC's lateral ESO does not close it (steady y RMS 1.11 mm, the largest of the three).
- The 6 Nov sections below use the earlier SMC gains (PM parity) and are kept as history.


Protocol: treadmill_matlab `docs/comparison_protocol.md`. Controllers: PID + FF (robot gains) and SMC (`smc` plugin,
treadmill_matlab `design/smc/smc_design.md`). Setpoint steps do not reset the integrators (controller_node since 6 Nov
evening).

    sim_mode && python3 analysis/comparison_gz/run_protocol_gz.py --ctrl pid smc --kmh 1.0 --repeats 3      # ~20 min
    #   --belt-ramp 0.5 for the old sim ramp; the default is treadmill.yaml (0.2 m/s^2 since 6 Nov)
    python3 analysis/comparison_gz/compare_gz_simulink.py                                                    # table + figure

`run_protocol_gz.py` gives each run a fresh headless sim: estimator in the sim config, `control_robot.launch.py` on the
sim robot (robot limits and gains), the oracle for ground truth. The operator's part is scripted: select the
controller, engage, and `protocol_steps --sim-belt` for the belt and the steps. Bags and per-run logs go to
`~/erdem_jackal_data/protocol_gz/` (not in git). Metrics come from `protocol_metrics` on each bag, the same code as for
the robot; its parity with the MATLAB metrics is checked on the Simulink export.

## Runs (1.0 km/h, interleaved PID r1, SMC r1, ...)

All seven attempts are in `~/erdem_jackal_data/protocol_gz/runner*.log`; six count.

| Run | Result |
|---|---|
| PID r1, SMC r1, PID r2, SMC r2, SMC r3 | Complete, supervisor `normal` throughout, no events |
| PID r3, first attempt (`20261106_164231`) | **Aborted by `protocol_steps` before engage:** `/controller_node/get_parameters` not discovered within its 2 s wait, right after sim start-up. Infrastructure, not the controller. The wait is now 10 s (also helps over Wi-Fi to the robot). Repeated as `20261106_164705` |
| PID r3, repeat | Complete |

## Update, 6 Nov evening: the sim belt ramp is now the measured 0.2 m/s^2 both ways

One protocol run per controller at 1.0 km/h (`~/erdem_jackal_data/protocol_gz_ramp02/`). The first PID run is kept in
`first_pid_run/`: its bag missed the first protocol events before `/treadmill/protocol_event` was made latched, and the
loader now takes the engage time from `control_debug`. Its metrics are close to the rerun's (belt-start peak -54.3
against -56.9 mm). Three runs whose sim never started are in `failed_starts/`.

| 1.0 km/h, ramp 0.2 | Robot model, PID | Matched model, PID | **Gazebo, PID** | Robot model, SMC | Matched model, SMC | **Gazebo, SMC** |
|---|---:|---:|---:|---:|---:|---:|
| Belt-start x peak [mm] | -55.8 | -55.0 | -56.9 | -45.1 | -44.5 | -47.9 |
| Console STOP x peak [mm] | 54.9 | 54.0 | 55.8 | 44.3 | 43.6 | 47.7 |
| x-step overshoot [%] | 21.7 | 21.4 | 24.1 | 15.5 | 15.3 | 17.3 |
| y-step overshoot [%] | 12.4 | 11.4 | 18.5 | 10.3 | 9.6 | 16.4 |
| Steady y RMS [mm] | 0.40 | 0.40 | 0.88 | 0.40 | 0.40 | 0.96 |
| Computation per cycle, median / max [us] | - | - | 11 / 103 | - | - | 12.9 / 115 |

- **With the real ramp, Gazebo's belt-start and STOP peaks match the robot model within 1-4 mm**, so the earlier gap
  (-91 against -56 mm) came from the ramp. The SMC's advantage at the belt start is back at about 16 % (19 % in the model).
- **The lateral gap remains.** It is smaller for the SMC's y step: 16 % overshoot at ramp 0.2, against 29 % at 0.5.
  These are single runs.
- **Computation time** (the new `control_debug.compute_us`, Gazebo PC): PID median 11 us, SMC 12.9 us, max about
  0.1 ms. That is about 0.5 % of the 20 ms cycle.

## Results at the old sim ramp 0.5 m/s^2 (6 Nov afternoon, 3 repeats each)

Full tables for both ramps: `results/gz_vs_simulink.md`, one per controller. The figure
`results/gz_vs_simulink_transients.png` is at ramp 0.2.

**Longitudinal: Gazebo reproduces the matched model.** "Matched" means the sim's belt ramp of 0.5 m/s^2 instead of the
real 0.2 m/s^2, and the sim's actuator fit.

| 1.0 km/h | Matched model, PID | Gazebo, PID | Matched model, SMC | Gazebo, SMC |
|---|---:|---:|---:|---:|
| Belt-start x peak [mm] | -96 | -91 | -91 | -86 |
| Belt-start settling [s] | 5.3 | 5.4 | 5.8 | 5.7 |
| x-step overshoot [%] | 21 | 23 | 15 | 18 |
| x-step settling [s] | 4.2 | 4.3 | 4.4 | 4.0 |

The belt ramp alone explains why Gazebo's belt-start peak is larger than the robot model's (-56 / -45 mm). At that ramp
the SMC's belt-start advantage over the PID shrinks from 19 % to 5 %.

**Lateral: Gazebo does not reproduce the model.**
- Steady y RMS is 0.84 (PID) / 1.00 (SMC) mm, against 0.40 in the model.
- Steady yaw RMS is 0.03-0.04 deg, against 0.004 in the model.
- The y step overshoots by 15 % (PID) and **29 % (SMC)**, against 11-12 % and 10 % in the model.
- Total variation of w is 12.7 (PID) and 17.2 (SMC), against about 9 in the model.

In the SMC traces the "overshoot" is a slow wander up to about 13 mm, 8-15 s after the step, not a transient peak. The
SMC ends the y step with 1.2 mm steady error, the PID with 0.1 mm.

Candidate causes (none tested):
1. The model's yaw deadband (5 mrad/s, an assumption) freezes the modelled robot's heading in steady state, so the
   model's steady lateral numbers are lidar noise only. Gazebo has no such deadband.
2. The sim's lidar yaw noise is about 10x the model's (which uses the robot's G0 value), and the SMC's heading gain
   inside the layer (lam_y + K = 2.5 1/s, against the PID's 2 zeta wn = 1.6 1/s) passes more of it to w.
3. Neither controller has lateral integral action (`pid.ki_y` 0, no integral in the SMC's lateral surface). How much a
   constant lateral bias shows depends on that law's gains.

The robot runs decide which of these matters on hardware. Steady lateral performance is the one place where the model
cannot rank the controllers (treadmill_matlab `design/smc/smc_design.md`, section 6).

## Sim validation (P0 and the hardening cases) on this branch: `results/p0_validation.md`
