#!/bin/bash
# Quick check of a build: FF_ONLY oracle and PID estimate on the flat steady and the two step rows, 3 repeats (30 runs).
# env: PARALLEL (number of simultaneous sims, default 1), COMBOS (default "ff_only:oracle pid:estimate"), ONLY (scenarios)
# usage (no sim running; managed_matrix.py starts and restarts it): analysis/baseline_v1/quick_check.sh NAME
# -> analysis/baseline_v1/NAME/csv/*.json, full-rate data in ~/erdem_jackal_data/baseline_v1/NAME
NAME=$1
cd ~/erdem_jackal_ws || exit 1
source /opt/ros/jazzy/setup.bash
source install/setup.bash
unset RMW_IMPLEMENTATION ZENOH_CONFIG_OVERRIDE
A=analysis/baseline_v1
COMBOS=${COMBOS:-"ff_only:oracle pid:estimate"}      # controller:source pairs
for cs in $COMBOS; do
  c=${cs%%:*}; src=${cs##*:}
  python3 $A/managed_matrix.py --out $A/$NAME --data ~/erdem_jackal_data/baseline_v1/$NAME \
    --only ${ONLY:-steady_belt0.3_inc0 steady_belt0.5_inc0 steady_belt0.8_inc0 step_0.3_to_0.8 step_0.8_to_0.3} \
    --parallel ${PARALLEL:-1} --controllers $c --sources $src 2>&1 | grep -E "FAILED|#####|DISCARD|KEEP|RESTART|sim session|complete"
done
ls $A/$NAME/csv/*.json | wc -l
