# Paper production (started 14 Nov 2026)

Everything numeric in the text comes from `data/*.csv` via `tex/numbers.tex`; nothing is copied by hand.

    source /opt/ros/jazzy/setup.bash; source ~/erdem_jackal_ws/install/setup.bash
    ./build.sh               # dataset -> numbers -> figures -> tex/main.pdf   (./build.sh --no-data skips the dataset rebuild)

| step | script | output |
|---|---|---|
| merged run dataset | `scripts/build_dataset.py` | `data/runs.csv` (one row per hardware run, 11 + 13 Nov), `data/box_hits.csv` (hit-based), `data/ysteps.csv`, `data/plant_id.csv`, `data/gz_delay.csv`, `data/sim_*.csv` (copied from treadmill_matlab) |
| numbers | `scripts/make_numbers.py` | `tex/numbers.tex` (\newcommand macros; box CIs by a run-clustered bootstrap) |
| Fig. 1 setup | `scripts/fig1_setup.py` | schematic drawn; **photos are placeholders** |
| Fig. 2 block diagram | `scripts/fig2_block.py` | drawn |
| Fig. 3 Pareto | `scripts/fig3_pareto.py` | design sweeps at Ms 1.455 (PI, PID, SMC, ADRC), realistic-noise points, hardware points |
| Fig. 4 belt start | `scripts/fig4_beltstart.py` | fast15 runs: lidar, EKF, camera (treadmill-frame robot tag) |
| Fig. 5 velocity disturbances | `scripts/fig5_velocity.py` | belt start 1.0 / 1.5 km/h, random speed changes |
| Fig. 6 box frames | `scripts/fig6_box_frames.py` | OAK-D frames ADRC r2 vs PID r2 around the front-wheel hit + y / w_cmd |
| Fig. 7 box summary | `scripts/fig7_box_summary.py` | per hit by lateral-bandwidth group incl. pidslow, faults |
| Fig. 8 lag sensitivity | `scripts/fig8_lag.py` | sim Ms vs delay (PID, SMC, ADRC, baseline PID), Gazebo +100 ms, hardware vs pose age |

## Data provenance (`data/*.csv`)

`scripts/build_dataset.py` writes or copies every file below. Hashes are commits in **treadmill_matlab** (github.com/erdembahadir/treadmill_matlab, branch `analysis-20261111`) or in **erdem_jackal_ws** (this repo, branch `timing-fix-20261110`). "Script" is the commit holding the producing code, "data" the commit holding the exact source file; copied files are byte-identical to that source (checked 14 Nov). MATLAB is run from the repo root with `startup.m` on the path (`matlab -sd ~/treadmill_matlab -batch <script>`).

| `data/` file | produced by (script, repo) | script commit | source file | data commit | used by |
|---|---|---|---|---|---|
| `sim_pareto.csv` | `design/pid_tuning_amax/pid_tuning_amax.m` (treadmill_matlab) | f606f8f | `design/pid_tuning_amax/results/pid_tuning_amax_table.csv` | f606f8f | Fig. 3 (grey Ms 1.6-2.0 points), numbers |
| `sim_combined.csv` | `design/pid_tuning_amax/combined_table.m` (treadmill_matlab) | f606f8f | `design/pid_tuning_amax/results/combined_table.csv` | f606f8f | (not yet used in figures) |
| `sim_sweeps_ms1455.csv` | extracted by `scripts/build_dataset.py` (`design_sweeps()`) from: PI / PID `pid_tuning_amax.m` (cells), SMC / ADRC `design/pid_tuning_amax/tune_smc_adrc.m` (treadmill_matlab) | f606f8f (PI/PID), ae395e3 (SMC/ADRC) | `results/cell_a190_ms1455_PI.mat`, `cell_a190_ms1455_PID.mat`, `results/smc_adrc/SMC_ms1455_a190.mat`, `ADRC_ms1455_a190_grid48.mat` + `_grid100.mat` | 35b1cb1 (cells), f606f8f (SMC), ae395e3 (ADRC) | Fig. 3 (curves, chosen designs), numbers |
| `sim_noise_realistic.csv` | `design/pid_tuning_amax/robustness/noise_check.m` (treadmill_matlab) | 5041290 | `design/pid_tuning_amax/robustness/results/noise_check.csv` | 5041290 | Fig. 3 (open markers PID, PI, baseline), numbers |
| `sim_noise_realistic_smc_adrc.csv` | `design/pid_tuning_amax/robustness/noise_check_smc_adrc.m` (treadmill_matlab; uses the calibration in `noise_check.mat`) | 35b1cb1 | `design/pid_tuning_amax/robustness/results/noise_check_smc_adrc.csv` | 35b1cb1 | Fig. 3 (open markers SMC, ADRC), numbers |
| `sim_lag.csv` | `design/timing/lag_metrics.m` via `lag_report(false)`, plants from `lag_plants.m` (treadmill_matlab); rerun 14 Nov on the full plant cache | a6f435b | `design/timing/results/lag_linear.csv` | 3a2ba38 | Fig. 8(a) PID, baseline PID; numbers (`Lag*`) |
| `sim_lag_smc_adrc.csv` | `design/timing/lag_metrics_smc_adrc.m` (treadmill_matlab), same plant cache | 35b1cb1 | `design/timing/results/lag_linear_smc_adrc.csv` | 3a2ba38 | Fig. 8(a) SMC, ADRC; numbers (`Lag*`) |
| `runs.csv`, `box_hits.csv` | `scripts/build_dataset.py` with `analysis/disturbance`, `analysis/robot_bringup` (erdem_jackal_ws) from the robot copies `~/erdem_jackal_data/robot_copy_20261111`, `robot_copy_20261113` | build_dataset: this README's commit; analysis/disturbance 9a094af, robot_bringup fb64818 | bags (not in git; sha256-checked copies) | - | Figs. 3-8, numbers |
| `ysteps.csv`, `plant_id.csv` | `analysis/lateral/lateral_validation.py` (erdem_jackal_ws) | cea30f0 | `analysis/lateral/results/lateral_ysteps.csv`, `lateral_plant_id.csv` | cea30f0 | numbers |
| `robustness_table.csv` | `analysis/review_checks/robustness_table.m` (this repo; run with `matlab -sd ~/treadmill_matlab`, uses the existing design plants `design/timing/cache` and `pt_plants_s1`, gains from `rb_common`) | this README's commit | `analysis/review_checks/robustness_table.csv` | this README's commit | numbers (`Rob*`) |
| `gz_delay.csv` | `scripts/build_dataset.py` from `~/erdem_jackal_data/protocol_gz_delay0`, `protocol_gz_delay` (Gazebo `metrics.txt`) | this README's commit | Gazebo runs (not in git) | - | Fig. 8(b) |

Lag plant grid (both lag files): delta 0-0.30 s in 10 ms steps, all 31 delays for each of the three lag cases (93 plants, complete since 17 Nov), cached plants in `design/timing/cache` (gitignored, regenerated by `lag_plants.m`; about 44 min per plant for the last ones, one session each).

### Review checks 18 Nov, round c (`analysis/review_checks_c`, branch timing-fix-20261110; no paper text changed)

Per-bag extraction: `analysis/review_checks_c/extract_runs.py` (all 51 hardware bags of `robot_copy_20261111`, `_13`, `_18`; needs ROS, 10-20 min) -> `extract_runs.csv`, `extract_impacts.csv`. Session names: S1 = 11 Nov, S2 = 13 Nov. `analysis/review_checks_c/copy_to_paper.sh` copies the result CSVs here byte-identical. Report: `analysis/review_checks_20261118c.md`.

| `data/` file | produced by | script commit | source | data commit | used by |
|---|---|---|---|---|---|
| `drift_extrapolation.csv`, `drift_extrapolation_pairs.csv` | `analysis/review_checks_c/drift_extrapolate.py` (this repo; needs ROS, run from that folder; windows of `analysis/lab_20261118/drift.py`) | this README's commit | bags `robot_copy_20261118/bags/*drift_*` (not in git) | - | numbers (`Drift*`) |
| `yaw_hold_by_run.csv`, `yaw_dy_drift.csv`, `yaw_pre_impact_box.csv` | `analysis/review_checks_c/yaw_vs_reference.py` (this repo; uses `extract_runs.csv` / `extract_impacts.csv` and `analysis/lab_20261118/drift.py`) | this README's commit | bags (not in git) | - | numbers (`HoldYaw*`, `Dy*`) |
| `reference_rotation.csv` | `analysis/review_checks_c/refaxis_icp.py` (2-D ICP of the two saved `treadmill_reference.pcd`; the 15:31 and 16:14:33 captures of 18 Nov are not on disk) | this README's commit | `~/erdem_jackal_data/robot_copy_20261111/estimator/treadmill_reference.pcd`, `robot_copy_20261118/estimator/treadmill_reference.pcd` (md5 7095a0e3..., d931e873...) | - | numbers (`RefRotIcp`); radius 0.30 m mismatches walls (0.97 deg), 0.08 / 0.15 m give 0.51 / 0.53 deg |
| `timing_budget.csv`, `timing_budget_runs.csv` | `analysis/review_checks_c/timing_budget.py` (this repo) from `extract_runs.csv` and `scan_stamps.csv` (`scan_stamps.py` on `~/erdem_jackal_data/bags/sysid_linear_steps_20261111_121022`, `recording_b_20261026_160640`: raw clouds; the 18 Nov bags do not record the scan topic) | this README's commit | bags (not in git) | - | numbers (`Timing*`) |
| `lateral_design_ms.csv` | `analysis/review_checks_c/lateral_design_full.m` (this repo; `matlab -sd ~/treadmill_matlab -batch "run('<path>/lateral_design_full.m')"`; `station_keeping.slx` linearised with the EKF, exact dead time, `sk_loop_margins`, about 3 s per case; treadmill_matlab at 3a2ba38) | this README's commit | treadmill_matlab `simulink/` models (not modified) | 3a2ba38 | numbers (`LatMs*`) |
| `lateral_design_analytic.csv` | `analysis/review_checks_c/lateral_design.py` (analytic loop, ideal estimator, cross-check of the mechanism only; PID wn 1 zeta 0.8 gives 1.437 vs 1.401 in the full model, ADRC 1.244 vs 1.400) | this README's commit | - | - | - |
| `box_runs_s2_18nov.csv` | `analysis/review_checks_c/box_table.py` (this repo) from `extract_runs.csv` / `extract_impacts.csv`, S2 camera columns from `box_hits.csv`, 18 Nov camera from `cam_box18.py` (tag 0 in the camera frame from `analysis/lab_20261118/tagcam.py` outputs in `analysis/review_checks_c/data/`; indicative only: new tripod position, no calibration) | this README's commit | bags, OAK-D videos (not in git) | - | numbers (`BoxPreY*`, `BoxLatPNinetyFive*`), supplementary |
| `hardware_runs.csv` | `analysis/review_checks_c/inventory.py` (this repo) from `extract_runs.csv`, `paper/data/runs.csv` and the lab notes; S1 = 11 Nov, S2 = 13 Nov | this README's commit | bags (not in git) | - | numbers (`InvBags*`); supplementary |

LaTeX: Elsevier `elsarticle` (CTAN version; `tex/elsarticle.cls` generated from the .dtx, `elsarticle-harv.bst`), `tex/main.tex`, `tex/refs.bib` (to be completed).

**Placeholders / missing data**
- Fig. 1 photos: in place (figures/photos_raw, crops in figures/photos; no faces, background cropped).
  (b) the robot close-up: Jackal with the Hesai lidar, the robot tag ID 0, and the 300 x 120 x 25 mm box lying lengthwise on the left track; optional (c) the OAK-D mount and tag 3, (d) the treadmill console. Landscape, even light, no people's faces (or with consent).
- Fig. 4 uses the 1.5 km/h runs (the only protocol runs with treadmill-frame camera data); a 1.0 km/h version needs the camera on the next session.
- pidslow y step (lateral validation): missing until the next session (`docs/LAB_NEXT_SHORT.md` step 8).
- Box Figs. 6-7: the next session's camera-recorded repeats will be added by rerunning `./build.sh`.
