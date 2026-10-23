#!/bin/bash
# Robot-only: fetch and patch the third-party SLAM sources into ~/erdem_jackal_ws/src/third_party (git-ignored, never in our repo).
# usage (on the robot): bash ~/erdem_jackal_ws/src/mapping/erdem_jackal_mapping/scripts/setup_third_party.sh
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
TP="${TP:-$HOME/erdem_jackal_ws/src/third_party}"
FASTLIO_COMMIT=a4743b095409588842a5b30ddfa27e29d2f99164        # hku-mars/FAST_LIO, branch ROS2
mkdir -p "$TP"
if [ ! -d "$TP/FAST_LIO/.git" ]; then
  git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git "$TP/FAST_LIO"
fi
cd "$TP/FAST_LIO"
git checkout -q "$FASTLIO_COMMIT"
git submodule update --init --recursive
# our patch: (1) drop the pcl_ros dependency (not installed on the robot, no sudo, nothing uses it) and depend on tf2_ros directly; C++17 (rclcpp on Jazzy needs it, the package forced c++14); (2) IMU subscription with SensorDataQoS and a 500-sample queue (default was reliable depth 10: a 200 Hz IMU overflows it when the lidar callback is busy), lidar queue 20
if git apply --check "$HERE/patches/fast_lio_erdem.patch" 2>/dev/null; then
  git apply "$HERE/patches/fast_lio_erdem.patch"
fi
# message-only stub of livox_ros_driver2 (FAST-LIO includes its CustomMsg unconditionally)
rm -rf "$TP/livox_ros_driver2"
cp -r "$HERE/stubs/livox_ros_driver2" "$TP/livox_ros_driver2"
echo "third-party sources ready in $TP"
