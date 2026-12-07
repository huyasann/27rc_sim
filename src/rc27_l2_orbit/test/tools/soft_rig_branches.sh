#!/usr/bin/env bash
# 三条分支的软件回归：正常一圈、偏近恢复、低于硬限位。
# 每条用独立 ROS_DOMAIN_ID，避免上一轮的孤儿节点串话。
set -o pipefail
here=$(cd "$(dirname "$0")" && pwd)
fail=0

run() {
  local name=$1 domain=$2 radius=$3 yaw=$4 timeout=$5 mode=$6
  echo "===== $name (domain $domain) ====="
  ROS_DOMAIN_ID=$domain bash "$here/soft_rig_check.sh" "$radius" "$yaw" "$timeout" "$mode"
  local rc=$?
  if [ $rc -ne 0 ]; then
    echo "FAIL $name rc=$rc"
    fail=1
  else
    echo "PASS $name"
  fi
}

run "正常起点跑满一圈" 230 0.900 40.0 340 lap
run "偏近起点向外走并进包络" 229 0.720 0.0 120 capture
run "低于硬限位立即 FAULT" 228 0.620 0.0 60 guard

exit $fail
