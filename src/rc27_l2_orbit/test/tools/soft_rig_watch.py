"""软件闭环看门狗：盯着 orbit_state，按模式判定。

用法：soft_rig_watch.py <timeout_s> [lap|capture|guard]

退出码：0 通过；1 指标不合格；3 非预期 FAULT；4 超时；5 完全没有状态。
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TIMEOUT_S = float(sys.argv[1]) if len(sys.argv) > 1 else 330.0
MODE = sys.argv[2] if len(sys.argv) > 2 else "lap"

rclpy.init()
node = Node("soft_rig_watch")
state = {}
phases = []
first_radius = None
first_state_s = None


def on_state(msg):
    global first_state_s, first_radius
    try:
        payload = json.loads(msg.data)
    except Exception:
        return
    if first_state_s is None:
        first_state_s = time.time()
    phase = payload.get("capture_phase")
    if phase and (not phases or phases[-1] != phase):
        phases.append(phase)
    if first_radius is None and payload.get("radius_m"):
        first_radius = payload["radius_m"]
    state.update(payload)


node.create_subscription(String, "/rc27/l2/orbit_state", on_state, 10)
start = time.time()
last_print = -1
while time.time() - start < TIMEOUT_S:
    rclpy.spin_once(node, timeout_sec=0.5)
    elapsed = int(time.time() - start)
    if first_state_s is None and elapsed > 25:
        print("FAIL 25s 内没有收到 /rc27/l2/orbit_state：话题名、TF 或门控心跳没接上", flush=True)
        sys.exit(5)
    if state and elapsed // 15 != last_print:
        last_print = elapsed // 15
        print("wall=%4ds phase=%-13s state=%-7s r=%.4f herr=%6.2f laps=%.4f fault=%s"
              % (elapsed, state.get("capture_phase", "-"), state.get("state", "-"),
                 state.get("radius_m") or 0.0, state.get("heading_err_deg") or 0.0,
                 state.get("laps") or 0.0, (state.get("fault") or "")[:40]), flush=True)

    radius = state.get("radius_m")
    if state.get("state") == "FAULT":
        fault = state.get("fault") or ""
        if MODE == "guard" and "过近" in fault:
            print("PHASES=" + "->".join(phases), flush=True)
            print("OK guard: 进入 FAULT 且原因正确，半径 %.4f" % (radius or 0.0), flush=True)
            sys.exit(0)
        print("FAULT " + fault, flush=True)
        sys.exit(3)
    if MODE == "capture" and state.get("capture_phase") == "ORBIT" and radius \
            and abs(radius - 0.785) <= 0.03:
        print("FIRST %.4f FINAL %.4f" % (first_radius or 0.0, radius), flush=True)
        print("PHASES=" + "->".join(phases), flush=True)
        print("OK capture: 进入包络", flush=True)
        sys.exit(0)
    if MODE == "lap" and state.get("state") == "DONE":
        break

laps = state.get("laps") or 0.0
radius = state.get("radius_m") or 0.0
herr = state.get("heading_err_deg") or 0.0
print("PHASES=" + "->".join(phases), flush=True)
print("FINAL laps=%.4f radius=%.4f herr=%.2f wander=%s fault=%s"
      % (laps, radius, herr, state.get("center_wander_mm"), state.get("fault")), flush=True)
if MODE == "lap":
    if state.get("state") != "DONE":
        print("FAIL 超时未完成一圈（state=%s）" % state.get("state"), flush=True)
        sys.exit(4)
    if abs(laps - 1.0) > 0.05 or abs(radius - 0.785) > 0.03 or state.get("fault"):
        print("FAIL 完成但指标不合格", flush=True)
        sys.exit(1)
    print("OK", flush=True)
    sys.exit(0)
print("FAIL 模式 %s 未在时限内达成" % MODE, flush=True)
sys.exit(4)
