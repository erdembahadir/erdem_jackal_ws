#!/bin/bash
# copies the round-c result CSVs byte-identical to paper/data (run from this folder after the scripts)
D=../../paper/data
cp drift_extrapolation.csv $D/drift_extrapolation.csv
cp drift_extrapolation_pairs.csv $D/drift_extrapolation_pairs.csv
cp yaw_vs_reference.csv $D/yaw_hold_by_run.csv
cp yaw_vs_reference_drift.csv $D/yaw_dy_drift.csv
cp yaw_vs_reference_box.csv $D/yaw_pre_impact_box.csv
cp reference_rotation.csv $D/reference_rotation.csv
cp lateral_design_full.csv $D/lateral_design_ms.csv
cp lateral_design.csv $D/lateral_design_analytic.csv
cp timing_budget.csv $D/timing_budget.csv
cp timing_budget_runs.csv $D/timing_budget_runs.csv
cp box_runs_s2_18nov.csv $D/box_runs_s2_18nov.csv
cp hardware_runs.csv $D/hardware_runs.csv
