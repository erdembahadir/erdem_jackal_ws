| row | scenario | RMS x v1 | RMS x v1.1 | RMS x check | offset v1 / v1.1 / check [ms] | RMS y v1 / v1.1 / check | check matches v1 | check matches v1.1 |
|---|---|---|---|---|---|---|---|---|
| ff_only oracle | steady_belt0.3_inc0 | 21.5 ± 1.1 | 26.9 ± 0.2 | 20.9 ± 0.1 | 72 / 90 / 70 | 0.09 / 0.12 / 0.08 | all | not: rms_x, max_x |
| ff_only oracle | steady_belt0.5_inc0 | 35.2 ± 1.2 | 44.3 ± 0.4 | 34.7 ± 0.1 | 70 / 89 / 69 | 0.23 / 0.32 / 0.21 | all | not: rms_x, max_x |
| ff_only oracle | steady_belt0.8_inc0 | 56.9 ± 0.8 | 70.0 ± 0.5 | 55.4 ± 0.2 | 71 / 88 / 69 | 0.58 / 0.71 / 0.56 | not: rms_x, max_x | not: rms_x, max_x |
| ff_only oracle | step_0.3_to_0.8 | 50.3 ± 1.2 | 63.6 ± 0.5 | 50.3 ± 0.3 |  | 0.35 / 0.43 / 0.39 | all | not: rms_x, max_x |
| ff_only oracle | step_0.8_to_0.3 | 31.8 ± 0.8 | 39.0 ± 0.2 | 30.1 ± 0.6 |  | 0.45 / 0.54 / 0.44 | not: rms_x, max_x | not: rms_x, max_x |
| pid estimate | steady_belt0.3_inc0 | 7.8 ± 0.1 | 7.8 ± 0.1 | 8.0 ± 0.2 |  | 0.22 / 0.38 / 0.59 | not: rms_y, max_y | all |
| pid estimate | steady_belt0.5_inc0 | 9.1 ± 0.3 | 10.4 ± 0.6 | 9.1 ± 0.6 |  | 0.66 / 1.04 / 1.19 | not: rms_y | not: rms_x |
| pid estimate | steady_belt0.8_inc0 | 11.2 ± 0.4 | 13.6 ± 1.1 | 11.8 ± 0.3 |  | 1.36 / 1.65 / 2.18 | all | not: rms_x, max_x |
| pid estimate | step_0.3_to_0.8 | 19.1 ± 0.4 | 25.4 ± 0.8 | 27.7 ± 4.2 |  | 1.34 / 1.64 / 2.41 | not: rms_x, max_x, rms_y, max_y | not: max_y |
| pid estimate | step_0.8_to_0.3 | 25.7 ± 0.2 | 29.9 ± 0.7 | 27.3 ± 0.6 |  | 0.92 / 0.89 / 1.82 | not: rms_x, rms_y, max_y | not: rms_x, max_x, rms_y |
