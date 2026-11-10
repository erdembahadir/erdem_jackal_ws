#!/usr/bin/env bash
# Read-only checks for the timing fix, on the robot (lab sheet, timing fix step R).  Changes nothing: no sudo, no writes except
# its own report under ~/erdem_jackal_data/timing_fix/.  Robot standing still; normal robot ROS environment (no sim_mode).
#   bash ~/erdem_jackal_ws/analysis/timing_fix/readonly_checks.sh [lidar_ip]
# Sections: R1 system / clocks, R2 how the Hesai driver is started and which file holds use_timestamp_type, R3 the network
# interface toward the lidar (PTP capability), R4 message ages (age_probe.py, 15 s).  The lidar's own time source is read in its
# web page by hand (lab sheet step R5).
set -u
OUT=~/erdem_jackal_data/timing_fix
mkdir -p "$OUT"
REP="$OUT/readonly_$(date +%Y%m%d_%H%M%S).txt"
exec > >(tee "$REP") 2>&1
H() { echo; echo "=== $*"; }
run() { echo "\$ $*"; "$@" 2>&1 | sed 's/^/    /'; }

H "R1 system and clocks"
run date -u
run uname -mr
run dpkg --print-architecture
run df -h "$HOME"
run timedatectl
command -v chronyc >/dev/null && { run chronyc tracking; run chronyc sources; }
for s in chrony systemd-timesyncd ntp; do echo "    $s: $(systemctl is-active $s 2>/dev/null)"; done
echo "    linuxptp: $(dpkg -s linuxptp 2>/dev/null | grep -E '^(Status|Version)' | tr '\n' ' ' || echo 'not installed')"
run systemctl list-units --all --no-pager '*ptp4l*' '*phc2sys*' 'timemaster*'

H "R2 Hesai driver: process, service, launch, config"
PIDS=$(pgrep -f hesai_ros_driver_node || true)
if [ -z "$PIDS" ]; then echo "    hesai_ros_driver_node NOT running"; fi
for p in $PIDS; do
  echo "    pid $p started $(ps -o lstart= -p $p)"
  echo "    exe  $(readlink -f /proc/$p/exe 2>/dev/null)"
  echo "    cmd  $(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null)"
  echo "    cwd  $(readlink -f /proc/$p/cwd 2>/dev/null)"
  echo "    systemd unit: $(ps -o unit= -p $p 2>/dev/null)"
  # the source directory compiled in as PROJECT_PATH (default config = PROJECT_PATH/config/config.yaml when no config_path)
  echo "    compiled-in paths:"; strings -n 12 "$(readlink -f /proc/$p/exe)" 2>/dev/null | grep -E '^/.*(Hesai|hesai|colcon_ws)' | sort -u | head -5 | sed 's/^/      /'
  # parent chain (launch process, its unit)
  pp=$p; for i in 1 2 3 4; do pp=$(ps -o ppid= -p $pp | tr -d ' '); [ -z "$pp" ] || [ "$pp" = 1 ] && break; echo "    parent $pp: $(tr '\0' ' ' < /proc/$pp/cmdline | cut -c1-300)"; done
done
UNIT=$( [ -n "$PIDS" ] && ps -o unit= -p $(echo $PIDS | cut -d' ' -f1) | tr -d ' ')
[ -n "${UNIT:-}" ] && run systemctl cat "$UNIT"
run systemctl list-units --type=service --no-pager 'clearpath*' '*pros*' '*hesai*' '*lidar*'
echo "    launch files:"; find ~/colcon_ws -name 'hesai*launch*' -not -path '*/build/*' 2>/dev/null | sed 's/^/      /'
for f in $(find ~/colcon_ws -name 'hesai_xt32.launch.py' -not -path '*/build/*' 2>/dev/null); do echo "    --- $f"; grep -n -E 'config|yaml|Node|executable|param' "$f" | sed 's/^/      /'; done
echo "    driver config files (use_timestamp_type and network keys):"
for f in $(find ~/colcon_ws /etc/clearpath -name '*.yaml' 2>/dev/null | xargs grep -l 'use_timestamp_type' 2>/dev/null); do
  echo "    --- $f $( [ -L "$f" ] && echo "(symlink -> $(readlink -f $f))")  mtime $(stat -c %y "$f")"
  grep -n -E 'use_timestamp_type|device_ip_address|host_ip_address|udp_port|ptc_port|use_ptc_connected|frame_start_azimuth|source_type' "$f" | sed 's/^/      /'
done
for d in $(find ~/colcon_ws/src -maxdepth 3 -type d -iname '*hesai*' 2>/dev/null); do
  [ -d "$d/.git" ] && echo "    git $d: $(git -C "$d" log -1 --format='%h %cd %s' 2>/dev/null); modified: $(git -C "$d" status --short 2>/dev/null | tr '\n' ' ')"
  [ -f "$d/Version.h.in" ] || true
  grep -h -E 'VERSION_(MAJOR|MINOR|TINY)' "$d"/CMakeLists.txt 2>/dev/null | head -3 | sed 's/^/      /'
done
echo "    robot.yaml lidar section:"; grep -n -A14 'lidar3d' /etc/clearpath/robot.yaml 2>/dev/null | sed 's/^/      /'
echo "    hesai in /etc/clearpath (generated):"; grep -ril hesai /etc/clearpath 2>/dev/null | sed 's/^/      /'

H "R3 network toward the lidar"
LIP=${1:-}
if [ -z "$LIP" ]; then
  LIP=$(find ~/colcon_ws -name '*.yaml' 2>/dev/null | xargs grep -h 'device_ip_address' 2>/dev/null | head -1 | sed -E 's/.*device_ip_address:\s*"?([0-9.]+)"?.*/\1/')
fi
echo "    lidar ip: ${LIP:-unknown (pass it as the first argument)}"
if [ -n "$LIP" ]; then
  run ping -c 3 -W 1 "$LIP"
  IF=$(ip route get "$LIP" 2>/dev/null | grep -oP 'dev \K\S+')
  echo "    interface toward the lidar: ${IF:-unknown}"
  if [ -n "$IF" ]; then
    run ip -d -br link show "$IF"
    run ip -br addr show "$IF"
    [ -d /sys/class/net/$IF/bridge ] && { echo "    $IF is a BRIDGE; members:"; ls /sys/class/net/$IF/brif | sed 's/^/      /'; }
    run ethtool -i "$IF"
    run ethtool -T "$IF"
    for m in $(ls /sys/class/net/$IF/brif 2>/dev/null); do run ethtool -T "$m"; done
  fi
  echo "    lidar web page: HTTP $(curl -s -m 3 -o /dev/null -w '%{http_code}' http://$LIP/ 2>/dev/null)"
  echo "    other hosts on the segment (ARP):"; ip neigh show dev "${IF:-lo}" 2>/dev/null | sed 's/^/      /'
fi
run ls -l /dev/ptp*

H "R4 message ages (15 s, read-only subscriber)"
python3 ~/erdem_jackal_ws/analysis/timing_fix/age_probe.py --seconds 15

H "done: $REP"
echo "Next (by hand): R5 lidar web page -> note the time source / PTP settings and status, take a photo of the page."
