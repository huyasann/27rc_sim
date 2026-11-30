"""把绕行控制器的速度转成四塔门控的 scoped 请求流，并承担起轮、使能与收尾。

为什么需要这一层：四塔门控（`tower_motion_gate.py`）把 Twist 订阅删掉了，
`/rc27/control/cmd_vel` 只能由它按 scoped 请求产生。它要求的起轮顺序是

    门控关闭 + 实测停稳 → 受理 start 帧并回执 → 使能 → 普通速度帧

本节点只做协议搬运和状态机，控制律与安全判据仍在 `orbit_controller` 里。

**参数开关是一次一清的状态**：每次 `set_parameters` 都有自己的 pending/结果，
上一次"关闭成功"不能当成这一次"使能成功"，否则会出现"日志说 RUNNING、
门控其实还是 disabled、车一动不动的假放行"。
"""

import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .scoped_protocol import RequestStream, clamp_velocity

NODE_NAME = "rc27_l2_scoped_adapter"
REQUEST_TOPIC = "/rc27/l1/scoped_motion_request"   # 门控唯一运动输入
ACK_TOPIC = "/rc27/l1/tower_gate_ack"              # 起轮受理回执
FAULT_TOPIC = "/rc27/l1/tower_spin_fault"          # 门控故障回路
GATE_SERVICE = "/rc27_motion_gate/set_parameters"  # 团队既有做法：经参数打开/关闭门控
CMD_IN_TOPIC = "/car_nav2/cmd_vel"                 # 绕行控制器的速度出口
ORBIT_STATE_TOPIC = "/rc27/l2/orbit_state"         # 绕行控制器状态（含 state/laps/fault）
STATE_TOPIC = "/rc27/l2/scoped_state"              # 本节点状态输出

TICK_PERIOD_S = 0.05        # 20 Hz：门控新鲜度上限 200 ms，留 4 倍余量
CMD_TIMEOUT_S = 0.20        # 控制器速度有效期（与门控上游超时一致）
STATE_TIMEOUT_S = 1.00      # 控制器状态有效期（其发布周期 0.2 s）
STOP_HOLD_S = 0.50          # 收尾时持续发零的时长，确保门控缓存目标被清空
PARAM_TIMEOUT_S = 3.00      # 等待 set_parameters 应答的上限
START_RETRY_LOG_S = 5.00    # 起轮重试的日志节流
TERMINAL_STATES = ("DONE", "FAULT")

# 状态机
IDLE = "IDLE"                  # 等控制器上线
CLOSING = "CLOSING"            # 请求关闭门控（起轮前置）
WAIT_START = "WAIT_START"      # 反复发起轮帧，等回执
ENABLING = "ENABLING"          # 请求使能门控
RUNNING = "RUNNING"            # 正常流式转发
STOPPING = "STOPPING"          # 发 stop 帧收尾
DISABLING = "DISABLING"        # 收尾后关闭门控
FINISHED = "FINISHED"          # 本轮结束，保持零输出
FAULT = "FAULT"                # 锁存故障，保持零输出


class ScopedAdapterNode(Node):
    def __init__(self, **node_arguments):
        super().__init__(NODE_NAME, **node_arguments)

        session_id = str(self.declare_parameter("session_id", "").value)
        round_id = int(self.declare_parameter("round_id", 0).value)
        operator_event = int(self.declare_parameter("operator_event", 0).value)
        self._max_linear = float(self.declare_parameter("max_linear_mps", 0.05).value)
        self._max_angular = float(self.declare_parameter("max_angular_rps", 0.10).value)
        self._cmd_timeout = float(self.declare_parameter("cmd_timeout_sec", CMD_TIMEOUT_S).value)
        self._stop_hold = float(self.declare_parameter("stop_hold_sec", STOP_HOLD_S).value)
        self._period = float(self.declare_parameter("publish_period_sec", TICK_PERIOD_S).value)
        # 本节点是否代替操作者打开门控。关掉时由人执行
        #   ros2 param set /rc27_motion_gate enabled true
        # 本节点只管发帧，门控不开则输出恒为零（车不会动）。
        self._auto_arm = bool(self.declare_parameter("auto_arm", True).value)

        if not session_id.strip():
            raise ValueError("必须设置 session_id，且与门控进程 --session-id 完全一致")
        stamp = int(time.time())
        self._stream = RequestStream(session_id,
                                     round_id if round_id > 0 else stamp,
                                     operator_event if operator_event > 0 else stamp)

        self._state = IDLE
        self._reason = "等待绕行控制器状态"
        self._cmd = (0.0, 0.0, 0.0)
        self._cmd_ns = 0
        self._orbit_state = ""
        self._orbit_ns = 0
        self._laps = 0.0
        self._we_enabled = False          # 只有我们打开的才由我们关闭
        self._param_pending = False       # 是否有 set_parameters 在飞
        self._param_ok = None             # 该次结果：None 等待 / True / False
        self._param_deadline = 0.0
        self._start_wait_since = None
        self._stop_since = None
        self._last_log_ns = 0
        self._frames = 0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._request_pub = self.create_publisher(String, REQUEST_TOPIC, qos)
        self._state_pub = self.create_publisher(String, STATE_TOPIC, state_qos)
        self.create_subscription(String, ACK_TOPIC, self._on_ack, qos)
        self.create_subscription(String, FAULT_TOPIC, self._on_fault, qos)
        self.create_subscription(Twist, CMD_IN_TOPIC, self._on_cmd, qos)
        self.create_subscription(String, ORBIT_STATE_TOPIC, self._on_orbit_state, qos)
        self._param_client = self.create_client(SetParameters, GATE_SERVICE)

        self._timer = self.create_timer(self._period, self._tick)
        self.get_logger().info(
            "scoped 适配：%s -> %s -> %s；会话 %s，轮次 %d，自动使能=%s，限幅 %.3f m/s / %.3f rad/s"
            % (CMD_IN_TOPIC, REQUEST_TOPIC, GATE_SERVICE, self._stream.session_id,
               self._stream.round_id, self._auto_arm, self._max_linear, self._max_angular))

    # ---- 回调 ----
    def _on_cmd(self, message):
        self._cmd = (float(message.linear.x), float(message.linear.y), float(message.angular.z))
        self._cmd_ns = self.get_clock().now().nanoseconds

    def _on_orbit_state(self, message):
        try:
            payload = json.loads(message.data)
        except (ValueError, TypeError):
            return
        self._orbit_state = str(payload.get("state", ""))
        self._laps = float(payload.get("laps", 0.0) or 0.0)
        self._orbit_ns = self.get_clock().now().nanoseconds
        if self._state == IDLE:
            self._set_state(CLOSING, "控制器已上线，准备关闭门控")

    def _on_ack(self, message):
        try:
            record = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if self._state != WAIT_START:
            return
        # 回执必须属于本会话、本轮、本次起轮，否则一律忽略
        if (record.get("session_id") != self._stream.session_id
                or record.get("state") != "start_accepted"
                or record.get("round_id") != self._stream.round_id
                or record.get("goal_id") != 0 or record.get("segment_id") != 0
                or record.get("operator_event") != self._stream.operator_event):
            return
        self.get_logger().info("门控已受理起轮：轮次 %d" % self._stream.round_id)
        self._set_state(ENABLING if self._auto_arm else RUNNING,
                        "起轮已受理" + ("，请求使能" if self._auto_arm else "，等待人工使能门控"))

    def _on_fault(self, message):
        if self._state == FAULT:
            return
        self._set_state(FAULT, "门控故障：%s" % message.data)
        self.get_logger().error("门控故障，停止发速度：%s" % message.data)
        self._disable_gate()

    # ---- 参数开关（每次操作独立记账）----
    def _param_idle(self):
        self._param_pending = False
        self._param_ok = None
        self._param_deadline = 0.0

    def _set_gate_enabled(self, value):
        if not self._param_client.service_is_ready():
            if not self._param_client.wait_for_service(timeout_sec=0.0):
                self._param_pending = True
                self._param_ok = False
                self._param_deadline = time.monotonic() + PARAM_TIMEOUT_S
                self.get_logger().error("门控 set_parameters 服务不可用")
                return
        request = SetParameters.Request(parameters=[Parameter(
            name="enabled",
            value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(value)))])
        self._param_pending = True
        self._param_ok = None
        self._param_deadline = time.monotonic() + PARAM_TIMEOUT_S

        def done(future):
            try:
                result = future.result()
                ok = result is not None and bool(result.results) and all(r.successful for r in result.results)
            except Exception:  # 服务端异常同样算失败
                self.get_logger().error("设置门控 enabled=%s 异常" % value)
                ok = False
            self._param_pending = False
            self._param_ok = ok
            if ok:
                if value:
                    self._we_enabled = True
                else:
                    self._we_enabled = False
            else:
                self.get_logger().error("门控拒绝 enabled=%s" % value)

        self._param_client.call_async(request).add_done_callback(done)

    def _disable_gate(self):
        if self._we_enabled:
            self._we_enabled = False
            self._set_gate_enabled(False)
            return
        self._param_idle()

    def _param_timeout(self):
        return self._param_pending and time.monotonic() > self._param_deadline

    # ---- 状态 ----
    def _set_state(self, state, reason):
        if self._state == state:
            self._reason = reason
            return
        self._state = state
        self._reason = reason
        if state == WAIT_START:
            self._start_wait_since = time.monotonic()
        if state == STOPPING:
            self._stop_since = time.monotonic()
        if state in (FAULT, FINISHED):
            self._start_wait_since = None
        self.get_logger().info("scoped 适配状态 -> %s：%s" % (state, reason))
        self._publish_state()

    def _publish_state(self):
        payload = {
            "state": self._state,
            "reason": self._reason,
            "session_id": self._stream.session_id,
            "round_id": self._stream.round_id,
            "seq": self._stream.seq,
            "frames": self._frames,
            "orbit_state": self._orbit_state,
            "laps": round(self._laps, 4),
            "cmd": [round(v, 4) for v in self._cmd],
            "gate_enabled_by_us": self._we_enabled,
        }
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False)
        self._state_pub.publish(message)

    # ---- 主循环 ----
    def _tick(self):
        now_ns = self.get_clock().now().nanoseconds
        if self._state == IDLE:
            self._publish_state()
            return
        if self._state in (FAULT, FINISHED):
            self._emit(self._stream.stop(now_ns))
            self._publish_state()
            return
        if self._state == DISABLING:
            self._emit(self._stream.stop(now_ns))
            self._handle_disabling()
            self._publish_state()
            return
        if self._state == CLOSING:
            self._handle_closing()
        elif self._state == WAIT_START:
            self._handle_wait_start(now_ns)
        elif self._state == ENABLING:
            self._handle_enabling()
        elif self._state == RUNNING:
            self._handle_running(now_ns)
        elif self._state == STOPPING:
            self._handle_stopping(now_ns)
        self._publish_state()

    def _handle_closing(self):
        if not self._param_pending and self._param_ok is None:
            self._set_gate_enabled(False)   # 起轮必须在门控关闭且停稳时才会被受理
            return
        if self._param_timeout():
            self._param_idle()
            self._set_state(FAULT, "关闭门控超时，未起轮")
            return
        if self._param_pending:
            return
        if not self._param_ok:
            self._param_idle()
            self._set_state(FAULT, "无法关闭门控，未起轮")
            return
        self._param_idle()
        self._set_state(WAIT_START, "门控已关闭，开始请求起轮")

    def _handle_wait_start(self, now_ns):
        self._emit(self._stream.start(now_ns))
        since = self._start_wait_since or time.monotonic()
        wait = time.monotonic() - since
        if wait >= START_RETRY_LOG_S and now_ns - self._last_log_ns > START_RETRY_LOG_S * 1e9:
            self._last_log_ns = now_ns
            self.get_logger().info(
                "仍在等门控受理起轮（已 %.0f s）：需要门控 enabled=false 且车实测停稳；"
                "若门控是别的会话/别的 --session-id，回执不会来" % wait)

    def _handle_enabling(self):
        if not self._param_pending and self._param_ok is None:
            self._set_gate_enabled(True)
            return
        if self._param_timeout():
            self._param_idle()
            self._set_state(FAULT, "使能门控超时，未发速度")
            return
        if self._param_pending:
            return
        if not self._param_ok:
            self._param_idle()
            self._set_state(FAULT, "门控拒绝使能，未发速度")
            return
        self._param_idle()
        self._set_state(RUNNING, "门控已使能，开始转发绕行速度")

    def _handle_running(self, now_ns):
        if self._orbit_state in TERMINAL_STATES:
            self._set_state(STOPPING, "控制器状态 %s，收尾" % self._orbit_state)
            return
        if self._orbit_ns and (now_ns - self._orbit_ns) / 1e9 > STATE_TIMEOUT_S:
            self._set_state(STOPPING, "控制器状态超过 %.1f s 未更新，收尾" % STATE_TIMEOUT_S)
            return
        fresh = self._cmd_ns and (now_ns - self._cmd_ns) / 1e9 <= self._cmd_timeout
        velocity = clamp_velocity(self._cmd, self._max_linear, self._max_angular) if fresh else (0.0, 0.0, 0.0)
        if not fresh and self._orbit_state == "ORBIT":
            # 控制器在跑却没有新速度：按零速保持，门控自己的 0.2 s 上游超时也会兜底
            self._log_throttled(now_ns, "ORBIT 状态但速度超过 %.2f s 未更新，发零速" % self._cmd_timeout)
        self._emit(self._stream.ordinary(velocity, now_ns))

    def _handle_stopping(self, now_ns):
        self._emit(self._stream.stop(now_ns))
        if self._stop_since is None:
            self._stop_since = time.monotonic()
        if time.monotonic() - self._stop_since < self._stop_hold:
            return
        if self._we_enabled:
            self._set_state(DISABLING, "已发 stop 帧，关闭门控")
            self._set_gate_enabled(False)
            self._we_enabled = False
        else:
            self._set_state(FINISHED, "已发 stop 帧，本轮结束（门控未由本节点打开）")

    def _handle_disabling(self):
        if self._param_timeout():
            self._param_idle()
            self._set_state(FINISHED, "关闭门控超时，已由 stop 帧与上游超时兜底")
            return
        if self._param_pending:
            return
        if self._param_ok:
            self._param_idle()
            self._set_state(FINISHED, "门控已关闭，本轮结束")
        else:
            self._param_idle()
            self._set_state(FINISHED, "门控关闭被拒，已由 stop 帧与上游超时兜底")

    def _emit(self, frame):
        message = String()
        message.data = json.dumps(frame, ensure_ascii=False)
        self._request_pub.publish(message)
        self._frames += 1

    def _log_throttled(self, now_ns, text):
        if now_ns - self._last_log_ns > 2_000_000_000:
            self._last_log_ns = now_ns
            self.get_logger().warn(text)

    def destroy_node(self):
        # 尽力收尾：门控自身的 0.2 s 上游超时是最终兜底
        try:
            if hasattr(self, "_timer"):
                self._timer.cancel()
            if hasattr(self, "_request_pub") and rclpy.ok(context=self.context):
                now_ns = self.get_clock().now().nanoseconds
                self._emit(self._stream.stop(now_ns))
                if self._we_enabled:
                    self._we_enabled = False
                    self._set_gate_enabled(False)
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ScopedAdapterNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()