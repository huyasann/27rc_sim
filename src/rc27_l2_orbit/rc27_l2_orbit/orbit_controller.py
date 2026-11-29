"""绕 L2 中心圆柱贴边绕行的控制节点。

核心：尾部始终朝向圆柱时，"沿圆绕行"在机身坐标系里就是一组恒定速度
    linear.y  = R * omega      （向左侧横移，全向底盘）
    angular.z = omega          （与轨道角速度同步自转）
这组常量喂进去产生的就是半径不变量、尾部恒指轴心的精确圆。
本节点在此基础上叠加半径误差与航向误差两项修正以消除起步偏差。
"""
import json
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point, PoseStamped, Twist
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# ---- 接口 ----
# 默认值取实车：出口是门控输入而不是驱动入口，固定系用 odom。仿真由 launch 显式覆盖。
# 固定系为什么不是 map：map 只在导航栈（Nav2/定位）起来后才存在，本包常在不跑导航时使用；
# Odin 驱动恒定发布 odom->base_link（control_command.yaml 的 send_odom_baselink_tf=1），
# 所以 odom 是实车上唯一"开箱即用"的固定系。需要场地绝对坐标时再用 fixed_frame:=map。
NODE_NAME = "rc27_l2_orbit_controller"          # 节点名
CENTER_TOPIC = "/rc27/l2/cylinder_center"       # 圆柱轴心输入
CMD_TOPIC = "/car_nav2/cmd_vel"                 # 速度出口（实车=门控输入，经门控再到驱动）
GATE_READY_TOPIC = "/rc27_serial_driver/control_ready"  # 驱动回传就绪心跳（Bool），门控据此放行
GATE_READY_TIMEOUT_S = 0.5      # 就绪心跳有效期：超时即视为门控不放行
STATE_TOPIC = "/rc27/l2/orbit_state"            # 绕行状态输出
MARKER_TOPIC = "/rc27/l2/orbit_markers"         # 理想轨道可视化
FIXED_FRAME = "odom"                            # 固定坐标系（实车=odom：Odin恒定发布 odom->base_link；map 需导航栈）
BASE_FRAME = "base_link"                        # 车体坐标系

# ---- 轨道几何 ----
# 圆心距 = 柱半径 0.135 + 车尾外沿间隙 0.10 + 车半深 0.35（底盘 0.70x0.70，2026-11-29 改）
ORBIT_RADIUS_M = 0.585        # 圆心距，对应车尾外沿到柱面 10cm
# 底盘放大后，绑定约束从角速度换成了合速度：R·ω <= 0.05 -> ω <= 0.0855 rad/s。
# 取 0.08，既留 0.02 的角速度余量给航向修正，也留出径向修正的合速余量，约 78 秒一圈。
ORBIT_OMEGA_RPS = 0.08        # 轨道角速度
TARGET_LAPS = 1.0             # 目标圈数
SCAN_PLANE_Z_M = 1.110        # 轨道可视化高度

# ---- 限速：对齐 27rc_ws_msg/AGENTS.md 的底盘混运动约束 ----
# 同一限速执行器与门控下：平移合速度最高 0.05m/s，补偿角速最高 0.10rad/s，
# 角加速度独立配置 0.50rad/s^2。本包是仿真入口、不经过 rc27_motion_gate，
# 但数值必须落在同一包络内，避免搬到实车时超限。
# 基础角速度不贴上限：若贴在上限，航向修正只剩"减速"单向权限，
# 一旦出现系统性滞后就没有纠回的手段。
# 底盘 0.70m（R=0.585）时合速先到顶：0.585x0.08 = 0.0468m/s，仍低于 0.05 上限。
MAX_LINEAR_MPS = 0.05         # 平移合速度上限，按向量长度限幅而非逐轴限幅
MAX_ANGULAR_RPS = 0.10        # 角速度上限（含航向补偿，不是只限基础角速度）
MAX_ANGULAR_ACC_RPS2 = 0.50   # 角加速度上限

# ---- 闭环增益 ----
K_RADIUS = 1.20               # 半径误差 -> 前后修正
K_HEADING = 1.50              # 航向误差 -> 自转修正
# 起步爬升 0.10/2.0 = 0.05 rad/s^2，低于 0.50 的角加速度上限；改小时须复核该项
RAMP_TIME_S = 2.0             # 起步角速度爬升时间

# ---- 运行与安全 ----
CONTROL_PERIOD_S = 0.05       # 控制周期
STATE_PERIOD_S = 0.20         # 状态发布周期
CENTER_TIMEOUT_S = 0.50       # 圆心超时
TF_TIMEOUT_S = 0.20           # TF 超时
# 单周期方位角跳变门限：20Hz 下跑满 0.5rad/s 也只有 1.4度。超过即视为圆心被重新
# 识别造成的跳变，不计入圈数，否则一次重识别就能凭空多算小半圈。
MAX_PHI_STEP_RAD = math.radians(15.0)
RADIUS_FAULT_M = 0.05         # 半径偏差故障门限
HEADING_FAULT_RAD = math.radians(10.0)   # 航向偏差故障门限
FAULT_HOLD_S = 1.00           # 故障持续判定时间
PLATFORM_LIMIT_M = 1.40       # 台面边界（仅固定系原点=场地中心时有意义），0 表示关闭
MARKER_CIRCLE_SAMPLES = 96    # 轨道可视化采样点


def clamp(value: float, low: float, high: float) -> float:
    """限幅。"""
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    """归一化到 [-pi, pi]。"""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class OrbitController(Node):
    """贴边绕行控制节点。"""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)
        self.declare_parameter("orbit_radius_m", ORBIT_RADIUS_M)
        self.declare_parameter("orbit_omega_rps", ORBIT_OMEGA_RPS)
        self.declare_parameter("target_laps", TARGET_LAPS)
        self.declare_parameter("enable", True)
        # 接口参数：默认值对齐实车（门控入口 + map 系），仿真由 launch 覆盖
        self.declare_parameter("cmd_topic", CMD_TOPIC)
        self.declare_parameter("fixed_frame", FIXED_FRAME)
        self.declare_parameter("base_frame", BASE_FRAME)
        self.declare_parameter("radius_fault_m", RADIUS_FAULT_M)
        self.declare_parameter("heading_fault_rad", HEADING_FAULT_RAD)
        self.declare_parameter("max_linear_mps", MAX_LINEAR_MPS)
        self.declare_parameter("max_angular_rps", MAX_ANGULAR_RPS)
        # 实车互锁：驱动回传未就绪时门控会静默补零，命令发出去车也不动。
        # 打开后本节点在就绪前不进 ORBIT，避免"以为在绕行、其实原地不动"。
        self.declare_parameter("require_gate_ready", False)
        self.declare_parameter("gate_ready_topic", GATE_READY_TOPIC)
        # 台面边界：只有固定系原点等于场地中心时才有意义。
        # 实车默认系是 odom（原点是 Odin 上电位置），越界判据在那里没有物理含义，
        # 会误触发，所以实车档置 0 关闭；用 field/map 时可重新启用。
        self.declare_parameter("platform_limit_m", PLATFORM_LIMIT_M)

        self._radius_des = float(self.get_parameter("orbit_radius_m").value)   # 目标圆心距
        self._omega_des = float(self.get_parameter("orbit_omega_rps").value)   # 目标角速度
        self._laps_target = float(self.get_parameter("target_laps").value)     # 目标圈数
        self._enabled = bool(self.get_parameter("enable").value)               # 总开关
        self._cmd_topic = str(self.get_parameter("cmd_topic").value)           # 速度出口
        self._fixed_frame = str(self.get_parameter("fixed_frame").value)       # 固定系
        self._base_frame = str(self.get_parameter("base_frame").value)         # 车体系
        # 故障门限做成参数：实车定位漂移比仿真大，上线时可能需要放宽
        self._radius_fault = float(self.get_parameter("radius_fault_m").value)
        self._heading_fault = float(self.get_parameter("heading_fault_rad").value)
        # 限速包络做成参数：默认值 = 实车 heading_hold 授权上限，调高必须有人授权
        self._max_linear = float(self.get_parameter("max_linear_mps").value)
        self._max_angular = float(self.get_parameter("max_angular_rps").value)
        # 门控就绪互锁：仿真没有这个心跳，靠 require_gate_ready=false 关闭
        self._require_ready = bool(self.get_parameter("require_gate_ready").value)
        self._ready_topic = str(self.get_parameter("gate_ready_topic").value)
        # 0 表示关闭台面边界检查（实车 odom 系用 0）
        self._platform_limit = float(self.get_parameter("platform_limit_m").value)

        pub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        self._cmd_pub = self.create_publisher(Twist, self._cmd_topic, pub_qos)
        self._state_pub = self.create_publisher(String, STATE_TOPIC, pub_qos)
        self._marker_pub = self.create_publisher(MarkerArray, MARKER_TOPIC, pub_qos)
        self.create_subscription(PoseStamped, CENTER_TOPIC, self._on_center, pub_qos)
        # Bool 就绪心跳：与门控订阅同一路来源，用同一份超时语义判断"门控是否放行"
        self.create_subscription(Bool, self._ready_topic, self._on_ready, pub_qos)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._center = None          # 圆柱轴心（field 系）
        self._center_ns = 0          # 收到轴心的时刻
        self._last_phi = None        # 上一周期方位角，用于累计圈数
        self._angle = 0.0            # 累计绕行角度，有符号，弧度
        self._laps = 0.0             # 由累计角度换算出的圈数
        self._state = "WAITING"      # WAITING/ORBIT/DONE/FAULT
        self._fault_reason = ""      # 故障原因
        self._radius_fault_s = 0.0   # 半径偏差持续时长
        self._heading_fault_s = 0.0  # 航向偏差持续时长
        self._start_ns = None        # 起步时刻
        self._ready = False          # 驱动回传就绪心跳的当前值
        self._ready_ns = 0           # 最近一次收到就绪心跳的时刻
        self._last_tick_ns = None    # 上一控制周期时刻
        self._last_report = {"radius_m": None, "heading_err_deg": None}

        self.create_timer(CONTROL_PERIOD_S, self._control)
        self.create_timer(STATE_PERIOD_S, self._publish_state)
        self.get_logger().info(
            "绕行控制启动：半径 %.3fm，角速度 %.2frad/s，目标 %.1f 圈，出口 %s"
            % (self._radius_des, self._omega_des, self._laps_target, self._cmd_topic))

    # ---- 输入 ----
    def _on_center(self, msg: PoseStamped) -> None:
        self._center = (msg.pose.position.x, msg.pose.position.y)
        self._center_ns = self.get_clock().now().nanoseconds

    def _on_ready(self, msg: Bool) -> None:
        """驱动回传就绪心跳。值本身可能抖动，判据仍是"最近一次是否为真且够新"。"""
        self._ready = bool(msg.data)
        self._ready_ns = self.get_clock().now().nanoseconds

    def _gate_ready(self) -> bool:
        """门控是否放行。与门控同一判据：值为真且心跳未过期。"""
        if not self._require_ready:
            return True
        if not self._ready:
            return False
        return (self.get_clock().now().nanoseconds - self._ready_ns) / 1e9 <= GATE_READY_TIMEOUT_S

    def _lookup_pose(self):
        """返回车体在固定系下的 (x, y, yaw)，失败返回 None。"""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._fixed_frame, self._base_frame, rclpy.time.Time(), Duration(seconds=TF_TIMEOUT_S))
        except Exception:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(t.x), float(t.y), float(yaw)

    # ---- 主控制 ----
    def _control(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        dt = 0.0 if self._last_tick_ns is None else (now_ns - self._last_tick_ns) / 1e9
        self._last_tick_ns = now_ns
        dt = clamp(dt, 0.0, 0.5)

        if not self._enabled:
            self._hold("DISABLED")
            return

        # 门控未放行时门控自己会补零，本节点若还以为在绕行，圈数不动、人却看着"在跑"。
        # 这里主动降级为 PAUSED，把原因暴露到状态里。
        if not self._gate_ready():
            self._hold("GATE_NOT_READY")
            return

        pose = self._lookup_pose()
        center_fresh = self._center is not None and \
            (now_ns - self._center_ns) / 1e9 <= CENTER_TIMEOUT_S
        if pose is None:
            # 实车上这条 TF 由 rc2026_base_tf 发布，而它只在 l1_navigation.launch.py 里被拉起；
            # 只开传感器时会缺这条链，提示要具体，别让人对着 WAITING 猜。
            self._hold("无位姿 TF %s->%s（确认 rc2026_base_tf 在跑）"
                       % (self._fixed_frame, self._base_frame))
            return
        if not center_fresh:
            self._hold("无柱心（%s 未确认或已超时 %.1fs）" % (CENTER_TOPIC, CENTER_TIMEOUT_S))
            return

        x, y, yaw = pose
        cx, cy = self._center
        if self._state in ("FAULT", "DONE"):
            self._halt()
            return
        radius = math.hypot(x - cx, y - cy)
        phi = math.atan2(y - cy, x - cx)
        error_radius = radius - self._radius_des
        error_heading = wrap_angle(phi - yaw)

        if self._platform_limit > 0.0 and max(abs(x), abs(y)) > self._platform_limit:
            self._trip("越出 L2 台面边界（%s 系内 x=%.3f y=%.3f）" % (self._fixed_frame, x, y))
            return
        self._radius_fault_s = self._radius_fault_s + dt if abs(error_radius) > self._radius_fault else 0.0
        self._heading_fault_s = self._heading_fault_s + dt if abs(error_heading) > self._heading_fault else 0.0
        if self._radius_fault_s > FAULT_HOLD_S:
            self._trip("半径偏差 %.3fm 持续超限" % error_radius)
            return
        if self._heading_fault_s > FAULT_HOLD_S:
            self._trip("航向偏差 %.1fdeg 持续超限" % math.degrees(error_heading))
            return

        if self._state in ("WAITING", "PAUSED"):
            resumed = self._start_ns is not None
            self._state = "ORBIT"
            if self._start_ns is None:
                self._start_ns = now_ns
                self._angle = 0.0
                self._laps = 0.0
            self._last_phi = phi
            self.get_logger().info(
                "恢复绕行（已完成 %.2f 圈），半径 %.3fm，方位角 %.1fdeg"
                % (self._laps if resumed else 0.0, radius, math.degrees(phi)))

        if self._last_phi is not None:
            # 有符号累计：不取绝对值，避免圆心估计抖动造成"整流"式虚增；
            # 也不依赖 dt，避免同一仿真时刻重复触发时漏记这段角度。
            step = wrap_angle(phi - self._last_phi)
            # 单个周期转过的角度上限：20Hz 下即使跑满 0.5rad/s 也只有 1.4度。
            # 超过门限说明是圆心被重新识别导致的跳变，不是真实转动，不能计入圈数——
            # 否则一次跳变就能凭空多出小半圈（实车重识别时会遇到）。
            if abs(step) <= MAX_PHI_STEP_RAD:
                self._angle += step
        self._last_phi = phi
        self._laps = abs(self._angle) / (2.0 * math.pi)

        if self._laps >= self._laps_target:
            self._state = "DONE"
            self._halt()
            return

        elapsed = (now_ns - self._start_ns) / 1e9
        omega = self._omega_des * clamp(elapsed / RAMP_TIME_S, 0.0, 1.0)

        # 平移按合速度限幅：逐轴限幅会让 hypot(vx,vy) 超过单个上限
        vx = -K_RADIUS * error_radius
        vy = self._radius_des * omega
        speed = math.hypot(vx, vy)
        if speed > self._max_linear:
            scale = self._max_linear / speed
            vx *= scale
            vy *= scale

        cmd = Twist()
        cmd.linear.x = vx
        cmd.linear.y = vy
        # 角速度上限覆盖基础角速度与航向补偿之和
        cmd.angular.z = clamp(omega + K_HEADING * error_heading,
                              -self._max_angular, self._max_angular)
        self._cmd_pub.publish(cmd)
        self._last_report = {"radius_m": round(radius, 4),
                             "heading_err_deg": round(math.degrees(error_heading), 2)}

    # ---- 输出辅助 ----
    def _halt(self) -> None:
        self._cmd_pub.publish(Twist())

    def _hold(self, reason: str) -> None:
        if self._state not in ("DONE", "FAULT"):
            self._state = "PAUSED" if self._start_ns is not None else "WAITING"
            self._last_phi = None
        # 只在原因变化时打一条日志，避免 20Hz 刷屏
        if getattr(self, "_hold_reason", None) != reason:
            self._hold_reason = reason
            self.get_logger().info("暂停/等待：%s" % reason)
        self._halt()

    def _trip(self, reason: str) -> None:
        self._state = "FAULT"
        self._fault_reason = reason
        self._halt()
        self.get_logger().error("绕行中止：%s" % reason)

    def _publish_state(self) -> None:
        payload = {
            "state": self._state,
            "radius_des_m": round(self._radius_des, 4),
            "radius_m": self._last_report["radius_m"],
            "heading_err_deg": self._last_report["heading_err_deg"],
            "laps": round(self._laps, 4),
            "angle_deg": round(math.degrees(self._angle), 2),
            "laps_target": self._laps_target,
            "omega_rps": round(self._omega_des, 4),
            "vmax_mps": self._max_linear,
            "wmax_rps": self._max_angular,
            "gate_ready": bool(self._gate_ready()),
            "fault": self._fault_reason,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._state_pub.publish(msg)
        self._publish_markers()
        # 不绕行时也保持零速心跳：实车门控的上游超时是 0.2s，靠"断流停车"虽然也能停，
        # 但那是兜底保护，不该当成正常停车手段。持续发零意味着停车是显式意图。
        if self._state != "ORBIT":
            self._halt()

    def _publish_markers(self) -> None:
        center = self._center
        if center is None:
            return
        marker = Marker()
        marker.header.frame_id = self._fixed_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "orbit_ring"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.02
        marker.pose.orientation.w = 1.0
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.85, 0.0, 0.9
        for index in range(MARKER_CIRCLE_SAMPLES + 1):
            angle = 2.0 * math.pi * index / MARKER_CIRCLE_SAMPLES
            point = Point()
            point.x = center[0] + self._radius_des * math.cos(angle)
            point.y = center[1] + self._radius_des * math.sin(angle)
            point.z = SCAN_PLANE_Z_M
            marker.points.append(point)
        array = MarkerArray()
        array.markers = [marker]
        self._marker_pub.publish(array)


def main() -> None:
    rclpy.init()
    node = OrbitController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()