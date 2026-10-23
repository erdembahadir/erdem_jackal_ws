#!/bin/bash
# PC: view a map PCD in RViz (local ROS only, no zenoh): bash view_pcd.sh ~/erdem_jackal_data/lab_map/test/map_3cm.pcd
HERE="$(cd "$(dirname "$0")/.." && pwd)"
unset RMW_IMPLEMENTATION ZENOH_CONFIG_OVERRIDE
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
python3 "$HERE/scripts/view_pcd.py" "$1" &
PUB=$!
rviz2 -d "$HERE/rviz/mapping_live.rviz"
kill $PUB
