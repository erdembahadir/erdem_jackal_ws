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
| supplementary tables | `tex/supplementary.tex` (built by `build.sh`) | `supplementary.pdf`: Table S1 all hardware runs (`tab_runs.tex`), S2 all box hits (`tab_hits.tex`), S3 camera against lidar (`tab_camera.tex`), S4 lateral plant per run (`tab_plant.tex`), Figure S1 the belt-speed estimate at the belt start (`figF_vb.pdf`), and the camera ground-truth section with Figure S2 (`figA_camera.pdf`). These are not in the paper; the text refers to S1-S4 and Figures S1-S2, and Section 2.4 keeps a short summary of the camera check. |

Layout note: the reference list is placed before the appendices (Elsevier order), so no float can drift into it; `\FloatBarrier` stands before the end matter, before the bibliography and before Appendix A, and the float fractions in the preamble let large floats share a page with text.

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
| `refit_lidar_offset_windows.csv` | `analysis/review_checks/refit_lidar_offset.py` (this repo; 20 s sliding windows, step 5 s, cross-correlation of d/dt lidar x with the wheel speed, raw stamps; belt runs of 28 Oct, 2, 11 and 13 Nov) | this README's commit | `analysis/review_checks/refit_lidar_offset_windows.csv` | this README's commit | numbers (`Refit*`); filtering (corr >= 0.5, offset > 0.1 s, >= 5 windows per run) is in `make_numbers.py` |
| `ms_stamp_error.csv` | `analysis/review_checks/ms_stamp_error.m` (this repo; run with `matlab -sd ~/treadmill_matlab`, same design plants as the robustness table, lidar `stamp_error` 0.05 s with the EKF offset kept at 0.19 s (a) or set to 0.05 s (b)) | this README's commit | `analysis/review_checks/ms_stamp_error.csv` | this README's commit | numbers (`MsStamp*`, `StampErrAltS`) |
| `yaw_ol_belt.csv`, `box_events_1118.csv`, `cam_static_cal.csv`, `cam_static_fit.csv`, `drift_runs.csv` | `scripts/import_lab_20261118.py` from `analysis/lab_20261118/` (`ol_fit.py`, `box_events.py`, `cal3_fit.py`, `drift.py`; lab notes in `analysis/lab_20261118/README.md`) | this README's commit | `analysis/lab_20261118/data/*` | this README's commit | numbers (`YawBelt*`, `BoxAll*`, `BoxPre*`, `Cam*`, `Drift*`) |
| `belt_speed.csv` | tape loop length and stopwatch revolution timings, transcribed by `scripts/import_lab_20261118.py` from `analysis/lab_20261118/README.md` item 5 (`belt_speed.py`) | this README's commit | lab notes 18 Nov | - | numbers (`Belt*`) |
| `realistic_pareto.csv` | `analysis/review_checks/realistic_pareto.m` (treadmill_matlab plants, hardware-calibrated noise, 3 seeds), merged by `scripts/import_lab_20261118.py` | this README's commit | `analysis/review_checks/realistic_pareto_*.csv` | this README's commit | numbers (`EqBudget*`) |
| `dterm_check.csv`, `delay_fits.csv` | transcribed by `scripts/import_lab_20261118.py` from `analysis/review_checks_20261118b.md` items 4 and 1 | this README's commit | review notes 18 Nov (round b) | - | numbers (`Dterm*`, `Delay*`) |
| `noise_paths.csv` | `analysis/review_checks/noise_paths.m` (same models as the robustness table) | this README's commit | `analysis/review_checks/noise_paths.csv` | this README's commit | numbers (`NoiseLidar*`, `NoiseWheel*`) |
| `gz_delay.csv` | `scripts/build_dataset.py` from `~/erdem_jackal_data/protocol_gz_delay0`, `protocol_gz_delay` (Gazebo `metrics.txt`) | this README's commit | Gazebo runs (not in git) | - | Fig. 8(b) |

Lag plant grid (both lag files): delta 0-0.30 s in 10 ms steps, all 31 delays for each of the three lag cases (93 plants, complete since 17 Nov), cached plants in `design/timing/cache` (gitignored, regenerated by `lag_plants.m`; about 44 min per plant for the last ones, one session each).

LaTeX: Elsevier `elsarticle` (CTAN version; `tex/elsarticle.cls` generated from the .dtx, `elsarticle-harv.bst`), `tex/main.tex`, `tex/refs.bib` (to be completed).

**Placeholders / missing data**
- Fig. 1 photos: in place (figures/photos_raw, crops in figures/photos; no faces, background cropped).
  (b) the robot close-up: Jackal with the Hesai lidar, the robot tag ID 0, and the 300 x 120 x 25 mm box lying lengthwise on the left track; optional (c) the OAK-D mount and tag 3, (d) the treadmill console. Landscape, even light, no people's faces (or with consent).
- Fig. 4 uses the 1.5 km/h runs (the only protocol runs with treadmill-frame camera data); a 1.0 km/h version needs the camera on the next session.
- pidslow y step (lateral validation): missing until the next session (`docs/LAB_NEXT_SHORT.md` step 8).
- Box Figs. 6-7: the next session's camera-recorded repeats will be added by rerunning `./build.sh`.
