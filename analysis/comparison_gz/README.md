# Controller comparison protocol in Gazebo (6 Nov 2026)

Protocol: treadmill_matlab `docs/comparison_protocol.md`. Controllers: PID + FF (robot gains) and SMC (`smc` plugin,
treadmill_matlab `design/smc/smc_design.md`). Setpoint steps do not reset the integrators (controller_node since 6 Nov
evening).

    sim_mode && python3 analysis/comparison_gz/run_protocol_gz.py --ctrl pid smc --kmh 1.0 --repeats 3      # ~20 min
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

## Results: `results/gz_vs_simulink.md`, `results/gz_vs_simulink_transients.png`

Columns: Simulink robot model / Simulink matched to the sim / Gazebo, for PID and SMC.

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

## P0 sim validation on this branch: `results/p0_validation.md`
