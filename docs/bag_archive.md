# Bag archive

Bags in `~/erdem_jackal_data/bags/` on the lab PC, 2 Nov 2026. Each bag has `metadata.yaml` and one `.mcap`. Bags are not in git.

Checksums: all 55 files in the robot's list (`~/erdem_jackal_data/robot_sha256.txt`) match the PC copies. "Robot list" says whether the
`.mcap` is in that list; "PC only" bags were never on it. Other files only on the PC are CSV exports made there. "Used for" is
filled in only where the repo or `~/treadmill_matlab` documents the use.

| Path | .mcap [MB] | Duration [s] | sha256 of the .mcap | Robot list | Used for |
|---|---:|---:|---|---|---|
| `estimator_20261026_171932` | 6.4 | 174.6 | `c14b5f0456d0e0c4ea109ea0f44d1e0a27be55818dc2df2c7ba0eb7705441047` | yes | Estimator output during Recording B (`analysis/recording_b/results/recording_b_20261026_162624.md`) |
| `format_check_154227` | 653.5 | 19.6 | `f7daeff3bb22540ef7abb19fa280da010ceb5d7221b8f9127cf53b0c19aa2def` | yes | Sensor format check, 26 Oct |
| `lab_scan_20261023_164345` | 1630.5 | 48.7 | `7865d4e4a94192cd596d26ec2c5805ffd969cc4cea1d3c468c1e5ba17ad9faa7` | yes | Not documented |
| `lab_scan_20261023_165724` | 2685.1 | 80.2 | `064dbcc0fb028d8acfca4cf708d59d76eb9d92f8f41957fad63d2cbbdf5c5bf6` | yes | Not documented |
| `recording_b_20261026_160640` | 318.3 | 9.5 | `db836f6890b7edc54908a70ad91fd5687c966a38096cbd799b5f535853c9158e` | yes | Not documented |
| `recording_b_20261026_162624` | 11669.8 | 349.1 | `ed2e69727b819bce6c2d09ebb0a5a1a535bf63058f3741b1c6092d6a311225e5` | yes | Recording B, 26 Oct |
| `rectest_imu_154212` | 0.2 | 7.7 | `0d4d74820b03b7293cc37768b6e0e60512f3323f55c989600faedfa0d99b3c04` | yes | Not documented |
| `run_20261028_133125_g0` | 23.5 | 150.5 | `2b76af83851322d569e1675979cb122d987b67e4c4d44d19881bf076a9ae9597` | yes | G0, real recording |
| `run_20261028_133425_g1` | 15.7 | 95.6 | `41790322963b78d644d8c17e8960ed0094c54cd5a0e444c25823f8f8f0c817ad` | yes | G1, invalid (e-stop active) |
| `run_20261028_133722_g1b` | 12.7 | 73.7 | `b20612a05d3515bbf3aa4be510036f53eb50e2bb102bfcb433b955b5d077e703` | yes | G1b, valid G1; wheel deadband and lidar yaw noise in params_robot.m |
| `run_20261028_134254_g2` | 52.0 | 301.1 | `5ef547285e326a6ea011ece43f567c2bb177d9adf81740f705abd447c6755ae7` | yes | G2: limit cycle analysis, offset estimate and replay |
| `run_20261028_153119_g2r` | 59.7 | 355.7 | `ada4ee5281d66ef8e83575a8755d98a9d622c104ce65b0712d7630dc42e6b158` | yes | G2r: fault_track, saturation |
| `run_20261028_154011_g2c` | 17.4 | 100.5 | `1d9d672f39a2d47ca04efa1162e66c12ecf3ed631cbf16efe9c04fb7c6f03985` | yes | G2c: clean run after the fixes, e-stop wind-up |
| `run_20261028_163037_g0` | 5.4 | 34.8 | `2d92413af5c29154aa8c6ae78ef9d0a168d12ac759499aeeb528743ba74d6b13` | PC only | Stray PC recording, stopped before the capture; not G0 evidence |
| `sim_sysid_test/sysid_angular_steps_20261026_011017` | 2.3 | 19.4 | `ec94420e17a3cbc76b8c5bf4aa154ba6a57f113f23ec73e615edc17b4ad283c8` | PC only | Sysid test in the simulator (`sysid_fit_results_sim.csv`) |
| `sim_sysid_test/sysid_linear_steps_20261026_010930` | 4.8 | 37.9 | `88a0057a7d8b35a725a0b10d8fff4c798c215b40588be16ea66dc7c1f9f3c34e` | PC only | Sysid test in the simulator (`sysid_fit_results_sim.csv`) |
| `sim_sysid_test/sysid_sine_sweep_20261026_011047` | 3.8 | 30.8 | `86e916385c7f8bd19ecc6ec4ab92ae6471ef9dd9f417152a4969e0f089274f8a` | PC only | Sysid test in the simulator (`sysid_fit_results_sim.csv`) |
| `sim_sysid_test/sysid_yaw_osc_20261026_011127` | 2.2 | 16.6 | `d62b4ff648c8764426e4d6f1f5cc67a41c7c65d329c3d4d61d2fbb2eefe55596` | PC only | Sysid test in the simulator (`sysid_fit_results_sim.csv`) |
| `sysid_angular_steps_20261026_161224` | 5.3 | 23.5 | `6121f605e09e3d6aa29df0bc5ad28ca92a3e9f11040deda76c9b87ce7ea1dbad` | yes | System identification, 26 Oct |
| `sysid_linear_steps_20261026_161009` | 9.3 | 41.6 | `960f4af05fe6cfcfb683574df2553db04f323b41a59ec3e901ab6686f081a1cd` | yes | System identification, 26 Oct |
| `sysid_linear_steps_20261026_161645` | 6.1 | 41.6 | `6044fa136c9ffc40dad9784f30e86248242989d52673becdf8ebeaebd06c3b01` | yes | System identification, 26 Oct |
| `sysid_recordonly_20261026_160634` | 1.2 | 5.3 | `24510ff0b25e7980a00847e98cebb0ece662f5d3ef341c40db995ec7c68b2984` | yes | Not documented |
| `sysid_sine_sweep_20261026_161529` | 3.6 | 24.5 | `102f95bbc92407a115d8bc73bd9071086c0bbf21277d9530b2f35e76b6282b32` | yes | System identification, 26 Oct |
| `sysid_sine_sweep_20261026_161753` | 3.6 | 24.5 | `2e554a43e209f3e127d13cec8d6a14f7326386410beb551b50c930f679793090` | yes | System identification, 26 Oct |
| `sysid_yaw_osc_20261026_161436` | 3.9 | 20.5 | `3128d51a5efafbf3a96e3ca4e2105e730222607927f3cf4f199c8eb45ff9ee36` | yes | System identification, 26 Oct |
