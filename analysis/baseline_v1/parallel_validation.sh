#!/bin/bash
# Validation of the parallel runner: the same quick-check rows (PID estimate, steady 0.5 flat and step 0.3 -> 0.8, 3 repeats = 6 runs) at N = 1..4 simultaneous sims.
# usage: analysis/baseline_v1/parallel_validation.sh [N ...]   -> analysis/baseline_v1/par_n<N>/, then python3 parallel_validation_report.py
cd ~/erdem_jackal_ws || exit 1
source /opt/ros/jazzy/setup.bash
source install/setup.bash
unset RMW_IMPLEMENTATION ZENOH_CONFIG_OVERRIDE
for n in ${@:-1 2 3 4}; do
  rm -rf analysis/baseline_v1/par_n$n ~/erdem_jackal_data/baseline_v1/par_n$n
  COMBOS="pid:estimate" ONLY="steady_belt0.5_inc0 step_0.3_to_0.8" PARALLEL=$n analysis/baseline_v1/quick_check.sh par_n$n
  until [ -f analysis/baseline_v1/par_n$n/done ]; do sleep 2; done
done
touch analysis/baseline_v1/par_validation.done
