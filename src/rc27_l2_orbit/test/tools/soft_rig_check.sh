#!/usr/bin/env bash
# 软件闭环自检：真实 launch + 替身传感器。
# 用法: soft_rig_check.sh [start_radius] [start_yaw_deg] [timeout_s] [lap|capture|guard]
set -o pipefail
radius=${1:-0.900}
yaw=${2:-40.0}
timeout_s=${3:-340}
mode=${4:-lap}
here=$(cd "$(dirname "$0")" && pwd)

ros2 launch rc27_l2_orbit l2_soft_rig.launch.py \
  start_radius:=$radius start_yaw_deg:=$yaw > /tmp/soft_rig_$mode.log 2>&1 &
launcher=$!
sleep 6
python3 "$here/soft_rig_watch.py" "$timeout_s" "$mode"
rc=$?
kill $launcher 2>/dev/null
pkill -f l2_soft_rig.launch.py 2>/dev/null
sleep 1
pkill -f lib/rc27_l2_orbit/virtual_rig 2>/dev/null
pkill -f lib/rc27_l2_orbit/orbit_controller 2>/dev/null
pkill -f lib/rc27_l2_orbit/circle_detector 2>/dev/null
echo "--- log tail ---"
grep -E "包络|中止|进入绕行|离柱|Traceback|Error" /tmp/soft_rig_$mode.log | tail -8
exit $rc
