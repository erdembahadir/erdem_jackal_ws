#!/bin/bash
# READ-ONLY FTMS logger (see erdem_treadmill_ftms/ftms_logger.py). bleak comes from ~/erdem_jackal_ws/.venv_ftms.
#   ftms_logger.sh [--zenoh tcp/<robot-ip>:7447 | --sim] [--name FS-B34A05] [--out DIR] [--no-ros]
# --zenoh: publish /treadmill/state onto the robot's zenoh graph (rmw_zenoh client to the robot's router, domain 0)
# --sim:   simulator graph (same as sim_mode: domain 42, localhost)
# none:    the current environment as it is
WS=$HOME/erdem_jackal_ws
ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --zenoh) export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
             export ZENOH_CONFIG_OVERRIDE="mode=\"client\";connect/endpoints=[\"$2\"]"; shift 2 ;;
    --sim)   unset RMW_IMPLEMENTATION ZENOH_CONFIG_OVERRIDE; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=42; shift ;;
    *)       ARGS+=("$1"); shift ;;
  esac
done
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
[ -x "$WS/.venv_ftms/bin/python" ] || { echo "missing venv: python3 -m venv --without-pip --system-site-packages $WS/.venv_ftms && $WS/.venv_ftms/bin/python -m pip install bleak"; exit 1; }
echo "RMW=${RMW_IMPLEMENTATION:-default} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} ${ZENOH_CONFIG_OVERRIDE:+zenoh: $ZENOH_CONFIG_OVERRIDE}"
exec "$WS/.venv_ftms/bin/python" -m erdem_treadmill_ftms.ftms_logger "${ARGS[@]}"
