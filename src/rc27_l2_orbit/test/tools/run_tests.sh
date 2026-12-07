#!/usr/bin/env bash
# 统一测试入口：先确认 rclpy 真的可用，再跑测试，并拒绝"静默跳过"。
#
# 为什么需要它：控制器冒烟测试用 pytest.importorskip("rclpy")，一旦环境不对，
# 整个文件会被跳过而 pytest 仍然退出 0（MIX 上曾因此把 17 条用例当成了通过）。
#
# 用法（在仓库根目录）：bash src/rc27_l2_orbit/test/tools/run_tests.sh
set -o pipefail

source /opt/ros/humble/setup.bash || exit 2
export PYTHONPATH="$PWD/src/rc27_l2_orbit:${PYTHONPATH:-}"

python3 -c "import rclpy" 2>/dev/null || {
  echo "rclpy 不可用：确认已 source /opt/ros/humble/setup.bash，且 python3 是 3.10"
  exit 2
}

output=$(python3 -m pytest -q src/rc27_l2_orbit/test 2>&1)
echo "$output"
echo "$output" | grep -qE "[0-9]+ passed" || { echo "没有看到通过的用例"; exit 3; }
if echo "$output" | grep -q "skipped"; then
  echo "有测试被跳过：多半是 importorskip 没拿到 rclpy，这不算通过"
  exit 4
fi
echo "OK"
