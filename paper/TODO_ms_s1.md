# TODO: worst-case longitudinal Ms of the tuned controllers with the S1 (11 Nov) actuator fit

MATLAB is not available in the paper build environment, so this number is still a `\todo` in Section 3.5 of `tex/main.tex`.
Run it in `~/treadmill_matlab` after the Fig. 8(a) lag rerun has finished; it uses the same linearization as the Ms rule.

## Input (paper/data/sysid_fits.csv, Python FOPDT fit of the S1 floor steps)

| channel | K | tau_m [s] | T [s] |
|---|---|---|---|
| linear (v_cmd -> wheel speed) | 0.993 | 0.035 | 0.025 |

The yaw-rate channel was not identified in S1; keep the step-fit value (tau 0.094 s, T 0.08 s).

Note: T = 0.025 s is smaller than the 0.08 s MCU reporting delay that `sk_timing` subtracts (`P.act.v_Tphys = max(v_T - mcu_delay, 0)`),
so the physical dead time becomes 0. Either accept that (case a) or also run with the cross-correlation lag cmd -> wheel of the same
recording, 0.066 s (`data/timing_floor_20261111.json`, `lags.cmd->wheel`), as T (case b), and report both.

## Steps

1. `simulink/comparison/sk_actuator_cases.m`: add two rows
   ```matlab
   's1_floor',   @(P) lag(P, 0.035, 0.025, 0.094, 0.08), 'S1 floor steps (tau 0.035 s, T 0.025 s)';
   's1_floor_b', @(P) lag(P, 0.035, 0.066, 0.094, 0.08), 'S1 floor steps, T = cmd->wheel lag 0.066 s';
   ```
2. `simulink/tools/pid_tuner/pt_plants.m`: the case list is hard-coded (`names = {'nominal', 'steps', 'sysid_upper'}`); add the two
   names (or make a copy of the function for this check, so that the cached plants of the paper are not changed).
3. In MATLAB:
   ```matlab
   C  = rb_common();                                   % design/pid_tuning_amax/robustness: tuned gains (pid_new, smc_new, adrc_new)
   PL = pt_prepare(pt_plants(1.0, true, true));        % 1.0 km/h, lidar offset 0.19 s as on the robot, re-linearize
   Rp = pt_margins(PL, C.ctrl.pid_new);                % PID: R.long(:, 6) = Ms per case
   g  = C.ctrl.pi_new; g.kp_x = C.ctrl.smc_new.pi_equiv(1); g.ki_x = C.ctrl.smc_new.pi_equiv(2);
   Rs = pt_margins(PL, g);                              % SMC: its PI equivalent inside the boundary layer
   % ADRC: as noise_check_smc_adrc.m / rb_common C.lin (linearized Controller subsystem on each plant)
   ```
   and read the Ms of the rows `s1_floor` and `s1_floor_b`.
4. Write the values to a CSV (e.g. `design/timing/results/ms_s1_floor.csv`), copy it in `paper/scripts/build_dataset.py` like `sim_lag.csv`,
   add macros in `make_numbers.py`, and replace the `\todo` in Section 3.5.
