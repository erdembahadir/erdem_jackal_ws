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
| Fig. 3 Pareto | `scripts/fig3_pareto.py` | sim design sweep + hardware points, with the sim noise caveat (computed) |
| Fig. 4 belt start | `scripts/fig4_beltstart.py` | fast15 runs: lidar, EKF, camera (treadmill-frame robot tag) |
| Fig. 5 velocity disturbances | `scripts/fig5_velocity.py` | belt start 1.0 / 1.5 km/h, random speed changes |
| Fig. 6 box frames | `scripts/fig6_box_frames.py` | OAK-D frames ADRC r2 vs PID r2 around the front-wheel hit + y / w_cmd |
| Fig. 7 box summary | `scripts/fig7_box_summary.py` | per hit by lateral-bandwidth group incl. pidslow, faults |
| Fig. 8 lag sensitivity | `scripts/fig8_lag.py` | sim Ms vs delay, Gazebo +100 ms, hardware vs pose age |

LaTeX: Elsevier `elsarticle` (CTAN version; `tex/elsarticle.cls` generated from the .dtx, `elsarticle-harv.bst`), `tex/main.tex`, `tex/refs.bib` (to be completed).

**Placeholders / missing data**
- Fig. 1 needs **photos**: (a) the whole setup: treadmill with the robot on the belt, console / hood end, the safety tether, the OAK-D on its tripod behind the robot, the reference tag ID 3 on the front wall visible;
  (b) the robot close-up: Jackal with the Hesai lidar, the robot tag ID 0, and the 300 x 120 x 25 mm box lying lengthwise on the left track; optional (c) the OAK-D mount and tag 3, (d) the treadmill console. Landscape, even light, no people's faces (or with consent).
- Fig. 4 uses the 1.5 km/h runs (the only protocol runs with treadmill-frame camera data); a 1.0 km/h version needs the camera on the next session.
- pidslow y step (lateral validation): missing until the next session (`docs/LAB_NEXT_SHORT.md` step 8).
- Box Figs. 6-7: the next session's camera-recorded repeats will be added by rerunning `./build.sh`.
