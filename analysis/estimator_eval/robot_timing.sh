#!/bin/bash
# Timing of the localizer variants on the real robot, offline on a real XT32 recording (no ground truth: timing and CPU only).
# Run ON THE ROBOT (only inside ~/erdem_jackal_ws and ~/erdem_jackal_data), at low priority so other processes are not disturbed:
#   ssh robot@192.168.1.4
#   cd ~/erdem_jackal_ws && analysis/estimator_eval/robot_timing.sh ~/erdem_jackal_data/bags/lab_scan_<time> [rate=1]
# Sync from the PC first (see src/mapping/.../README.md for the rsync excludes), then build once:
#   nice -n 19 colcon build --packages-up-to erdem_treadmill_estimator erdem_treadmill_tools   (also builds small_gicp + msgs)
# Output: ~/erdem_jackal_data/estimator_eval/<bag>/<variant>.npz, analysis/estimator_eval/results/<bag>_robot.md, sysinfo + CPU log next to it.
set -e
BAG=${1:?bag directory}
RATE=${2:-1}
cd ~/erdem_jackal_ws
source /etc/clearpath/setup.bash 2>/dev/null || source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_LOG_DIR=$HOME/erdem_jackal_data/ros_log
OUT=~/erdem_jackal_data/estimator_eval/$(basename "$BAG")
mkdir -p "$OUT"
NS=${NS:-j100_0948}
{
  echo "date: $(date)"; echo "host: $(hostname)"; echo "cores: $(nproc)"; lscpu | grep -E "Model name|MHz|Thread|Core|Socket|L3" ; echo "load: $(cat /proc/loadavg)"
  echo "--- processes by CPU before the test"; ps -eo pid,user,pcpu,args --sort=-pcpu | head -12 | cut -c1-140
} > "$OUT/sysinfo.txt"
# CPU of everything else while the replay runs (sampled every 5 s; the replay's own nodes are listed separately)
( top -b -d 5 -n 400 -w 160 | grep -E "^%Cpu|lidar_localizer|treadmill_ekf|ros2|mapping|fastlio|hesai|zed|python" > "$OUT/top.log" ) &
TOP=$!
trap 'kill $TOP 2>/dev/null' EXIT
nice -n 10 python3 analysis/estimator_eval/replay_eval.py "$BAG" --real --rate "$RATE" --ns "$NS" \
  ${IMU_TOPIC:+--imu-topic "$IMU_TOPIC"} ${LIDAR_TOPIC:+--lidar-topic "$LIDAR_TOPIC"} \
  --variant plain0.02:source_voxel=0.02 plain0.03:source_voxel=0.03 plain0.04:source_voxel=0.04 plain0.08:source_voxel=0.08 \
            dither0.04:source_voxel=0.04,source_dither=true
python3 analysis/estimator_eval/analyze_eval.py "$(basename "$BAG")" --machine "robot $(hostname), $(nproc) cores" > /dev/null
mv analysis/estimator_eval/results/"$(basename "$BAG")".md analysis/estimator_eval/results/"$(basename "$BAG")"_robot.md
echo "done: analysis/estimator_eval/results/$(basename "$BAG")_robot.md  (CPU log: $OUT/top.log, system: $OUT/sysinfo.txt)"
