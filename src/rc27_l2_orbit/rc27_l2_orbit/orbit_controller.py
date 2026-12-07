"""绕 L2 中心圆柱贴边绕行的控制节点。

核心：尾部始终朝向圆柱时，"沿圆绕行"在机身坐标系里就是一组恒定速度
    linear.y  = R * omega      （向左侧横移，全向底盘）
    angular.z = omega          （与轨道角速度同步自转）
这组常量喂进去产生的就是半径不变量、尾部恒指轴心的精确圆。
本节点在此基础上叠加半径误差与航向误差两项修正以消除起步偏差。
"""
import json
import math
from collections import deque

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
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
STATUS_TOPIC = "/rc27/l2/cylinder_status"       # 识别节点状态（拒因在这里，排障用）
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
MARKER_HEIGHT_M = 1.110       # 轨道可视化高度（不是切片带，切片带在 config/l2_scan_slice.yaml）

# ---- 命令限速：仿真默认上限；实车由 orbit_real.yaml 显式覆写为首轮低速档 ----
# 仿真默认平移合速度最高 0.05m/s、角速度最高 0.10rad/s；实车首轮配置收紧为
# 0.025m/s 与 0.04rad/s。门控/驱动仍是独立的下游约束，本包命令限幅不构成防撞层。
# 基础角速度不贴总上限，为航向修正留余量。
# 仿真底盘 0.70m（R=0.585）时名义合速：0.585x0.08 = 0.0468m/s。
MAX_LINEAR_MPS = 0.05         # 平移合速度上限，按向量长度限幅而非逐轴限幅
MAX_ANGULAR_RPS = 0.10        # 角速度上限（含航向补偿，不是只限基础角速度）

# ---- 闭环增益 ----
K_RADIUS = 1.20               # 半径误差 -> 前后修正
K_HEADING = 1.50              # 航向误差 -> 自转修正
# 起步爬升 0.10/2.0 = 0.05 rad/s^2，低于底盘 0.50 rad/s^2 的角加速度上限；改小时须复核该项
RAMP_TIME_S = 2.0             # 起步角速度爬升时间

# ---- 运行与安全 ----
CONTROL_PERIOD_S = 0.05       # 控制周期
STATE_PERIOD_S = 0.20         # 状态发布周期
# 圆心超时：实车 Odin 的 cloud_raw 实测只有 2.55Hz（周期 0.392s），0.5s 只剩 108ms 余量，
# 一次 USB 抖动就掉进 PAUSED。给到 1.0s 能跨过 1~2 帧丢帧；代价是最多 1s 继续使用旧圆心，
# 低速档按 0.0176m/s 估算约 18mm，但这仍是延迟保护，不是避障或碰撞防护。
CENTER_TIMEOUT_S = 1.00       # 圆心超时
TF_TIMEOUT_S = 0.00           # TF 超时：必须 0，带超时会在单线程执行器里等自己
# 单周期方位角跳变门限：20Hz 下跑满 0.5rad/s 也只有 1.4度。超过即视为圆心被重新
# 识别造成的跳变，不计入圈数，否则一次重识别就能凭空多算小半圈。
MAX_PHI_STEP_RAD = math.radians(15.0)
RADIUS_FAULT_M = 0.025        # 半径偏差故障门限（实车按 25mm 收紧，见 config/orbit_real.yaml）
HEADING_FAULT_RAD = math.radians(10.0)   # 航向偏差故障门限
FAULT_HOLD_S = 1.00           # 故障持续判定时间
# 单边趋势告警：只喊不停车。原来的故障判据只看"这一刻超没超"，
# 而实车更常见的是"每秒钟往柱子方向挪半毫米"，任何瞬间都没超，几十秒后撞上。
# 这里盯的是同一符号的偏差持续存在（滤掉过零抖动），提前十几秒在日志里喊出来。
RADIUS_WARN_M = 0.015         # 告警带：故障线的 60%
RADIUS_WARN_HOLD_S = 1.5      # 同一符号持续这么久才喊
# 柱心定点不变量：柱子在世界里是钉死的，在 odom 里也应该钉死。
# 若柱心估计在 odom 里缓慢平移，说明里程计在被推着走（尺度错/打滑），
# 这时几何本身还是对的（半径是传感器系的量），但里程计不可再被别的模块信任。
CENTER_WANDER_WARN_M = 0.030
# 打滑判据（传感器侧，不经过里程计）：按指令应该转过 expect 弧度，
# 而雷达实测的方位角只推进了 ratio 倍以下，说明轮子在转、车没走。
# 底盘跟随看门狗比的是 odom 位移，打滑时它看不见，这条正好补那个盲区。
SLIP_WINDOW_S = 4.0           # 观察窗
SLIP_RATIO_MIN = 0.40         # 实测/期望低于此值即判定没在绕行
SLIP_MIN_EXPECT_RAD = 0.20    # 窗口内期望至少转过 11 度才判，避免小样本误判
# 雷达折算车速：只用柱心的距离与方位做差分，不经过里程计。窗口取 0.4s 而不是单帧，
# 否则 10Hz 的测距噪声会被差分放大成每秒几十毫米的速度尖峰。
SPEED_WINDOW_S = 0.40
SPEED_OBS_MAX = 40            # 2s @ 20Hz
# 重新捕获后的静默期：柱心丢过一段再回来时，前几帧的圆心估计是偏的
# （实测域 92 替身里，重捕获瞬间柱心估计可跳 51mm，换算成航向误差约 3.4度），
# 而 3deg 门限没有余量吸收这个瞬态。这段时间内不累计故障计时，控制照常。
FAULT_SETTLE_S = 1.00         # 重捕获静默期
# 入场捕获窗口：实车由人推到柱旁，很难一次就把车摆进 25mm/3deg 的包络。
# 首次进入 ORBIT 时先只做"径向靠近 + 航向对齐"，进入包络才开始计圈和故障计时；
# 超过这个时间还进不去就中止——否则"永远进不去"会退化成永远不报错。
CAPTURE_TIMEOUT_S = 12.0      # 入场收敛窗口
# 硬限位：圆心距比目标再近这么多就立即中止，任何状态都不再做转向/绕行。
# 实车 0.785 - 0.125 = 0.660 = 柱半径 0.135 + 车体角半径 sqrt(0.35^2+0.35^2)=0.495
# + 30mm 余量；低于它原地转向就能扫到柱面，而"先转再走"的捕获流程没有别的机会停下。
# 用相对目标而不是绝对值：仿真目标是 0.585（纯运动学、不做碰撞），绝对值会全线误触发。
CAPTURE_MIN_MARGIN_M = 0.125
# 底盘未跟随看门狗：指令非零但车没位移（底盘未使能、门控没转发、低速死区卡住）。
# 没有这条时状态会一直显示 ORBIT、圈数不动、谁也不知道车其实没走。
STALL_TIMEOUT_S = 3.0         # 判定窗口
STALL_MIN_M = 0.02            # 窗口内最小位移，20mm 远小于 0.047m/s x 3s 的正常位移
STALL_MIN_CMD_MPS = 0.01      # 只有真的在指令运动时才判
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
        self.declare_parameter("radius_warn_m", RADIUS_WARN_M)
        self.declare_parameter("slip_ratio_min", SLIP_RATIO_MIN)
        self.declare_parameter("heading_fault_rad", HEADING_FAULT_RAD)
        self.declare_parameter("max_linear_mps", MAX_LINEAR_MPS)
        self.declare_parameter("max_angular_rps", MAX_ANGULAR_RPS)
        # 两个增益：实车基本一定要重调（轮速环、量化、打滑都会改变等效增益）。
        # 做成参数是为了能就地改、就地试，不用改 Python 再重编译。
        self.declare_parameter("k_radius", K_RADIUS)
        self.declare_parameter("k_heading", K_HEADING)
        # 实车互锁：驱动回传未就绪时门控会静默补零，命令发出去车也不动。
        # 打开后本节点在就绪前不进 ORBIT，避免"以为在绕行、其实原地不动"。
        self.declare_parameter("require_gate_ready", False)
        self.declare_parameter("gate_ready_topic", GATE_READY_TOPIC)
        # 台面边界：只有固定系原点等于场地中心时才有意义。
        # 实车默认系是 odom（原点是 Odin 上电位置），越界判据在那里没有物理含义，
        # 会误触发，所以实车档置 0 关闭；用 field/map 时可重新启用。
        self.declare_parameter("platform_limit_m", PLATFORM_LIMIT_M)
        # 入场捕获窗口：人手摆位很难一次进包络，0 表示关闭（一进 ORBIT 就按故障判）
        self.declare_parameter("capture_timeout_s", CAPTURE_TIMEOUT_S)
        # 底盘未跟随看门狗：0 表示关闭
        self.declare_parameter("stall_timeout_s", STALL_TIMEOUT_S)
        self.declare_parameter("stall_min_m", STALL_MIN_M)

        self._radius_des = float(self.get_parameter("orbit_radius_m").value)   # 目标圆心距
        self._omega_des = float(self.get_parameter("orbit_omega_rps").value)   # 目标角速度
        self._laps_target = float(self.get_parameter("target_laps").value)     # 目标圈数
        self._enabled = bool(self.get_parameter("enable").value)               # 总开关
        self._cmd_topic = str(self.get_parameter("cmd_topic").value)           # 速度出口
        self._fixed_frame = str(self.get_parameter("fixed_frame").value)       # 固定系
        self._base_frame = str(self.get_parameter("base_frame").value)         # 车体系
        # 故障门限做成参数：实车定位漂移比仿真大，上线时可能需要放宽
        self._radius_fault = float(self.get_parameter("radius_fault_m").value)
        self._radius_warn = float(self.get_parameter("radius_warn_m").value)
        self._slip_ratio_min = float(self.get_parameter("slip_ratio_min").value)
        self._heading_fault = float(self.get_parameter("heading_fault_rad").value)
        # 限速包络做成参数：默认值 = 实车 heading_hold 授权上限，调高必须有人授权
        self._max_linear = float(self.get_parameter("max_linear_mps").value)
        self._max_angular = float(self.get_parameter("max_angular_rps").value)
        # 两个增益也做成参数：实车重调时不用改代码
        self._k_radius = float(self.get_parameter("k_radius").value)
        self._k_heading = float(self.get_parameter("k_heading").value)
        # 门控就绪互锁：仿真没有这个心跳，靠 require_gate_ready=false 关闭
        self._require_ready = bool(self.get_parameter("require_gate_ready").value)
        self._ready_topic = str(self.get_parameter("gate_ready_topic").value)
        # 0 表示关闭台面边界检查（实车 odom 系用 0）
        self._platform_limit = float(self.get_parameter("platform_limit_m").value)
        self._capture_timeout = float(self.get_parameter("capture_timeout_s").value)
        self._stall_timeout = float(self.get_parameter("stall_timeout_s").value)
        self._stall_min = float(self.get_parameter("stall_min_m").value)

        pub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        self._cmd_pub = self.create_publisher(Twist, self._cmd_topic, pub_qos)
        self._state_pub = self.create_publisher(String, STATE_TOPIC, pub_qos)
        self._marker_pub = self.create_publisher(MarkerArray, MARKER_TOPIC, pub_qos)
        self.create_subscription(PoseStamped, CENTER_TOPIC, self._on_center, pub_qos)
        # Bool 就绪心跳：与门控订阅同一路来源，用同一份超时语义判断"门控是否放行"
        self.create_subscription(Bool, self._ready_topic, self._on_ready, pub_qos)

        self._tf_buffer = Buffer()
        # 这个引用必须留着：TransformListener 靠它保活，删掉后 TF 回调会随对象被回收
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._center = None          # 圆柱轴心（field 系）
        self._center_ns = 0          # 收到轴心的时刻
        self._relock_ns = 0          # 最近一次"重新捕获"的时刻（故障静默期基准）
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
        self._capturing = False      # 入场捕获中：只靠近、不计圈、不判故障
        self._capture_phase = "RADIAL_ALIGN"  # RADIAL_ALIGN/APPROACH/HEADING_ALIGN
        self._orbit_enter_ns = 0     # 首次进入 ORBIT 的时刻（捕获窗口计时）
        self._stall_ref = None       # (时刻, x, y)：底盘跟随判定基准
        self._hold_reason = ""       # 最近一次暂停/等待的原因，随状态发布出去
        self._no_center_since = None # 从何时起没有可用柱心（用于周期性提示）
        self._no_center_hint_s = 0.0 # 上次提示时刻
        self._last_radius_m = None   # 最近一拍算出的半径（随状态发布）
        self._last_heading_deg = None # 最近一拍算出的航向偏差（随状态发布）
        # 单边趋势告警
        self._warn_sign = 0          # 当前偏差符号：+1 偏大 / -1 偏小 / 0 无
        self._warn_s = 0.0           # 同符号持续时长
        self._warned = False         # 这一轮是否已经喊过
        self._trend = ""             # 随状态发布：""/"偏大"/"偏小"
        # 柱心定点不变量 + 打滑判据
        self._center_anchor = None   # 进入包络时的柱心
        self._wander_warned = False
        self._expect_ang = 0.0       # 按指令积分的"应该转过多少"
        self._slip_ref = None        # (实测角度, 期望角度, 窗口起始时刻)
        self._slip_ratio = 1.0       # 最近一个窗口的 实测/期望 角度比
        self._wander_mm = 0.0        # 柱心在 odom 里的漂移量
        # 雷达折算车速（不经过里程计）
        self._obs = deque(maxlen=SPEED_OBS_MAX)   # (t, radius, phi, x, y)
        self._radar_speed = 0.0      # 柱心折算出的合速度
        self._radial_speed = 0.0     # 其中径向分量（正 = 远离柱子）
        self._odom_speed = 0.0       # 同一窗口里里程计报的位移速度
        self._slip_now = 1.0         # 此刻的 雷达/里程计 速度比
        self._nan_center = 0         # 丢弃的非有限柱心次数（排障用）

        self.create_timer(CONTROL_PERIOD_S, self._control)
        self.create_timer(STATE_PERIOD_S, self._publish_state)
        # 启动时把"这轮实际用的几何/限值"打全，YAML 配错时第一行日志就能看出来，
        # 不用等跑到一半才发现目标半径或硬限位不对。
        self.get_logger().info(
            "绕行控制启动：半径 %.3fm，角速度 %.2frad/s（切向 %.4fm/s），目标 %.1f 圈，出口 %s"
            % (self._radius_des, self._omega_des, self._radius_des * self._omega_des,
               self._laps_target, self._cmd_topic))
        self.get_logger().info(
            "保护参数：硬限位 %.3fm（目标内缩 %.0fmm），半径故障 %.0fmm/%.1fs，"
            "航向故障 %.1fdeg，捕获超时 %.0fs，限幅 %.3fm/s 与 %.2frad/s"
            % (self._radius_des - CAPTURE_MIN_MARGIN_M, CAPTURE_MIN_MARGIN_M * 1000.0,
               self._radius_fault * 1000.0, FAULT_HOLD_S, math.degrees(self._heading_fault),
               self._capture_timeout, self._max_linear, self._max_angular))

    # ---- 输入 ----
    def _on_center(self, msg: PoseStamped) -> None:
        now_ns = self.get_clock().now().nanoseconds
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        if not (math.isfinite(x) and math.isfinite(y)):
            # 非有限柱心会一路污染下去：半径/航向变 NaN（比较永远为假，判据全部失效）、
            # clamp 把 NaN 原样放过、最后把 NaN 指令发给底盘，而且会把打滑窗口的基准
            # 一起污染成 NaN，让打滑判据此后彻底失灵。识别侧出问题时宁可丢帧。
            # 日志限流：坏数据可能 10Hz 持续来，不能刷爆。
            self._nan_center += 1
            if self._nan_center == 1 or self._nan_center % 100 == 0:
                self.get_logger().warn(
                    "柱心是非有限值（第 %d 次），已丢弃；检查识别输出与切片参数"
                    % self._nan_center)
            return
        # 距上一次确认超过超时窗口，说明这是"重新捕获"而不是连续跟踪
        if self._center is not None and (now_ns - self._center_ns) / 1e9 > CENTER_TIMEOUT_S:
            self._relock_ns = now_ns
            # 重捕获时柱心估计会跳一下：打滑窗口与速度观测窗都重开，
            # 否则一次跳变会被当成"没在绕行"，也会差出一个假的车速
            self._slip_ref = None
            self._obs.clear()
        self._center = (x, y)
        self._center_ns = now_ns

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
            # 0 超时：控制回调里带超时的 TF 查询会阻塞同一个单线程执行器，
            # TF 回调排在后面，等满超时也等不到。缺位姿就这一拍不动，下一拍再说。
            tf = self._tf_buffer.lookup_transform(
                self._fixed_frame, self._base_frame, rclpy.time.Time(), Duration(seconds=0.0))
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
            # 一直等不到柱心时，把"该去查什么"周期性说出来：现场最常见的原因是
            # 车离柱太远（可见弧不够）、切片带没覆盖 0.9~1.5m、或柱被结构挡住。
            now_s = now_ns / 1e9
            if self._no_center_since is None:
                self._no_center_since = now_s
            elif now_s - self._no_center_since > 10.0 and now_s - self._no_center_hint_s > 10.0:
                self._no_center_hint_s = now_s
                self.get_logger().warn(
                    "已 %.0fs 收不到可用柱心：确认柱在 1.0m 内、切片带覆盖 0.9~1.5m、柱没被结构挡住；"
                    "%s 的 reject 字段给出最近一次拒因"
                    % (now_s - self._no_center_since, STATUS_TOPIC))
            self._hold("无柱心（%s 未确认或已超时 %.1fs）" % (CENTER_TOPIC, CENTER_TIMEOUT_S))
            return
        self._no_center_since = None

        x, y, yaw = pose
        cx, cy = self._center
        if self._state in ("FAULT", "DONE"):
            self._halt()
            return
        radius = math.hypot(x - cx, y - cy)
        phi = math.atan2(y - cy, x - cx)
        # 硬限位先于一切运动分支：捕获期不判半径故障，若这里也不拦，方向或圆心估计
        # 一旦出错，就只能等 capture_timeout（60s x 0.025m/s）撞上去才停。
        min_radius = self._radius_des - CAPTURE_MIN_MARGIN_M
        if radius < min_radius:
            self._trip("离柱过近：圆心距 %.3fm < %.3fm（目标 %.3fm 以内再近 %.0fmm），"
                       "原地转向即可扫到柱面；请人工后移后重启"
                       % (radius, min_radius, self._radius_des, CAPTURE_MIN_MARGIN_M * 1000.0))
            return
        error_radius = radius - self._radius_des
        error_heading = wrap_angle(phi - yaw)
        # 独立的速度观测：只信雷达量到的柱心几何，用来在里程计说谎时还能说话
        self._update_speed_obs(now_ns, radius, phi, x, y)

        if self._platform_limit > 0.0 and max(abs(x), abs(y)) > self._platform_limit:
            self._trip("越出 L2 台面边界（%s 系内 x=%.3f y=%.3f）" % (self._fixed_frame, x, y))
            return

        # 先做状态迁移，再判入场：否则首个周期的包络计时会先跑一拍
        if self._state in ("WAITING", "PAUSED"):
            resumed = self._start_ns is not None
            self._state = "ORBIT"
            self._stall_ref = None
            if not resumed:
                self._capturing = True
                self._capture_phase = "RADIAL_ALIGN"
                # 捕获窗口只从第一次进 ORBIT 起算：中间掉回 WAITING 不能重置它，
                # 否则"识别一直不稳"会让窗口无限续期，变成永远不结束的靠近。
                if self._orbit_enter_ns == 0:
                    self._orbit_enter_ns = now_ns
                self._angle = 0.0
                self._laps = 0.0
                self._slip_ref = None
                self._expect_ang = 0.0
            self._last_phi = phi
            self.get_logger().info(
                "进入绕行（已计 %.2f 圈），半径 %.3fm，方位角 %.1fdeg"
                % (self._laps if resumed else 0.0, radius, math.degrees(phi)))

        # 入场捕获：实车是人推到柱旁的，一上电就偏出 25mm/3deg 很常见。
        # 捕获期只做靠近 + 对齐，不计圈、不判包络故障，超时才中止。
        if self._capturing:
            in_band = (abs(error_radius) <= self._radius_fault
                       and abs(error_heading) <= self._heading_fault)
            if in_band:
                self._capturing = False
                self._capture_phase = "ORBIT"
                # 计圈与斜坡都从"真正进入包络"算起：否则靠近那段也被算进第一圈，
                # 1 圈会在还差十几度的地方就收尾。
                self._start_ns = now_ns
                self._angle = 0.0
                self._laps = 0.0
                self._last_phi = phi
                self._radius_fault_s = 0.0
                self._heading_fault_s = 0.0
                # 单边告警、柱心定点、打滑判据的基准都在"真正进包络"这一刻重置
                self._warn_sign = 0
                self._warn_s = 0.0
                self._warned = False
                self._trend = ""
                self._center_anchor = (cx, cy)
                self._wander_warned = False
                self._expect_ang = 0.0
                self._slip_ref = None
                self.get_logger().info(
                    "已进入包络：半径 %.3fm（偏差 %.0fmm），航向偏差 %.1fdeg，开始计圈"
                    % (radius, error_radius * 1000.0, math.degrees(error_heading)))
            elif (self._capture_timeout > 0.0
                  and (now_ns - self._orbit_enter_ns) / 1e9 > self._capture_timeout):
                self._trip("入场未收敛：%.1fs 内半径仍偏 %.0fmm（目标 %.3fm）"
                           % (self._capture_timeout, error_radius * 1000.0, self._radius_des))
                return

        if not self._capturing:
            settle = (now_ns - self._relock_ns) / 1e9 < FAULT_SETTLE_S
            if settle:
                # 重捕获瞬态：控制照跑，但先不判故障，避免拿偏掉的柱心把自己判死
                self._radius_fault_s = 0.0
                self._heading_fault_s = 0.0
            self._radius_fault_s = self._radius_fault_s + dt if abs(error_radius) > self._radius_fault else 0.0
            self._heading_fault_s = self._heading_fault_s + dt if abs(error_heading) > self._heading_fault else 0.0
            if self._radius_fault_s > FAULT_HOLD_S:
                self._trip("半径偏差 %.3fm 持续超限" % error_radius)
                return
            if self._heading_fault_s > FAULT_HOLD_S:
                self._trip("航向偏差 %.1fdeg 持续超限" % math.degrees(error_heading))
                return

        if not self._capturing:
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

        # 三条旁路观测：只喊不停车（打滑那条除外——车不动就是任务失败，必须停）
        if not self._capturing:
            self._watch_radius_band(error_radius, dt)
            self._watch_center(cx, cy)
            if self._slip_tripped(self._angle, now_ns):
                return

        if self._capturing:
            # 分三段捕获：先原地转到径向方向，再沿径向进/退，最后原地把航向对齐到绕行朝向。
            # 整个捕获期 vy=0 且 omega=0，绝不带着切向速度绕行；半径与航向都进包络后，
            # 下一拍才开始计圈和切向运动。
            # 航向恒为 phi：body x 指向柱心外侧。于是径向速度的符号自己就分开了——
            # 偏远（error>0）vx<0 倒车靠近，偏近（error<0）vx>0 前进远离。两个方向都不需要
            # 把车头调转 180°，也就没有"先转半圈再走"那段扫掠风险。
            radial_heading = wrap_angle(phi)
            radial_error = wrap_angle(radial_heading - yaw)
            heading_deadband = max(0.02, 0.5 * self._heading_fault)
            if abs(error_radius) > self._radius_fault:
                self._capture_phase = "RADIAL_ALIGN"
                if abs(radial_error) > heading_deadband:
                    vx = 0.0
                    heading_cmd = clamp(self._k_heading * radial_error,
                                        -self._max_angular, self._max_angular)
                else:
                    self._capture_phase = "APPROACH"
                    vx = clamp(-self._k_radius * error_radius,
                               -self._max_linear, self._max_linear)
                    heading_cmd = clamp(self._k_heading * radial_error,
                                        -self._max_angular, self._max_angular)
            else:
                # 半径已进带，只剩航向。绕行阶段的航向目标就是 phi（车体 x 轴指向
                # 柱心，切向速度走 body y），所以末段必须对齐 phi，不能对齐"切向"
                # ——两者差 90°，对齐切向会永远进不了 ±3° 包络。
                self._capture_phase = "HEADING_ALIGN"
                vx = 0.0
                heading_cmd = clamp(self._k_heading * error_heading,
                                    -self._max_angular, self._max_angular)
            vy = 0.0
            omega = 0.0
        else:
            elapsed = (now_ns - self._start_ns) / 1e9
            omega = self._omega_des * clamp(elapsed / RAMP_TIME_S, 0.0, 1.0)

            # 平移按合速度限幅：逐轴限幅会让 hypot(vx,vy) 超过单个上限
            vx = -self._k_radius * error_radius
            vy = self._radius_des * omega
            speed = math.hypot(vx, vy)
            if speed > self._max_linear:
                scale = self._max_linear / speed
                vx *= scale
                vy *= scale
            # 角速度上限覆盖基础角速度与航向补偿之和
            heading_cmd = clamp(omega + self._k_heading * error_heading,
                                -self._max_angular, self._max_angular)

        # 底盘跟随看门狗：指令在动、车却没位移，说明底盘没使能 / 门控没转发 /
        # 速度落进死区。没有这条时状态一直显示 ORBIT，人以为在跑。
        speed_cmd = math.hypot(vx, vy)
        if self._stall_timeout > 0.0 and speed_cmd >= STALL_MIN_CMD_MPS:
            if self._stall_ref is None:
                self._stall_ref = (now_ns, x, y)
            else:
                ref_ns, ref_x, ref_y = self._stall_ref
                if (now_ns - ref_ns) / 1e9 >= self._stall_timeout:
                    moved = math.hypot(x - ref_x, y - ref_y)
                    if moved < self._stall_min:
                        self._trip("底盘未跟随指令：%.1fs 内只移动 %.0fmm（指令 %.3fm/s）"
                                   % (self._stall_timeout, moved * 1000.0, speed_cmd))
                        return
                    self._stall_ref = (now_ns, x, y)
        else:
            self._stall_ref = None

        cmd = Twist()
        cmd.linear.x = vx
        cmd.linear.y = vy
        cmd.angular.z = heading_cmd
        self._cmd_pub.publish(cmd)
        self._last_radius_m = round(radius, 4)
        self._last_heading_deg = round(math.degrees(error_heading), 2)
        self._expect_ang += omega * dt

    # ---- 旁路观测 ----
    def _update_speed_obs(self, now_ns: int, radius: float, phi: float, x: float, y: float) -> None:
        """雷达折算车速：由柱心的距离与方位差分得到，全程不问里程计。

        车真的在动时它应该等于 |v|；轮子空转时它会掉到 0，而 odom 照样报有速度。
        这两条放在一起，现场不用打开任何工具就能判断"到底走没走"。
        """
        now_s = now_ns / 1e9
        self._obs.append((now_s, radius, phi, x, y))
        old = None
        for item in self._obs:
            if now_s - item[0] >= SPEED_WINDOW_S:
                old = item
                break
        if old is None:
            return
        span = now_s - old[0]
        if span <= 1e-3:
            return
        self._radial_speed = (radius - old[1]) / span
        self._radar_speed = math.hypot(self._radial_speed,
                                       radius * wrap_angle(phi - old[2]) / span)
        self._odom_speed = math.hypot(x - old[3], y - old[4]) / span
        # 里程计几乎不动时比值没有意义（0/0），按 1 处理，不要把噪声当打滑
        self._slip_now = self._radar_speed / self._odom_speed if self._odom_speed > 0.005 else 1.0

    def _watch_radius_band(self, error_radius: float, dt: float) -> None:
        """单边趋势告警：同向偏差持续存在就喊一次，不动任何停车判据。"""
        sign = 1 if error_radius > self._radius_warn else (-1 if error_radius < -self._radius_warn else 0)
        if sign != self._warn_sign:
            self._warn_sign = sign
            self._warn_s = 0.0
            self._warned = False
        self._trend = "" if sign == 0 else ("偏大" if sign > 0 else "偏小")
        if sign == 0:
            return
        self._warn_s += dt
        if self._warned or self._warn_s < RADIUS_WARN_HOLD_S:
            return
        self._warned = True
        self.get_logger().warn(
            "半径单向%s已持续 %.1fs：偏差 %.0fmm（故障线 %.0fmm，余量 %.0fmm）%s"
            % (self._trend, self._warn_s, error_radius * 1000.0, self._radius_fault * 1000.0,
               (self._radius_fault - abs(error_radius)) * 1000.0,
               "，柱子在远离，车会越绕越靠外" if sign > 0 else "，正在贴近柱子"))

    def _watch_center(self, cx: float, cy: float) -> None:
        """柱心定点不变量：柱子钉死在世界里，也就该钉死在 odom 里。

        半径是传感器系量（柱心与车位同一次 TF 变换，尺度误差会抵消），所以漂移
        不影响绕行几何；但里程计在被推着走这件事，别的模块（导航、计圈）需要知道。
        """
        if self._center_anchor is None:
            self._center_anchor = (cx, cy)
            return
        # 重捕获静默期内柱心本来就会跳，这段时间不计漂移
        if (self.get_clock().now().nanoseconds - self._relock_ns) / 1e9 < FAULT_SETTLE_S:
            return
        self._wander_mm = math.hypot(cx - self._center_anchor[0],
                                     cy - self._center_anchor[1]) * 1000.0
        if self._wander_warned or self._wander_mm < CENTER_WANDER_WARN_M * 1000.0:
            return
        self._wander_warned = True
        self.get_logger().warn(
            "柱心在 odom 里漂了 %.0fmm（已绕 %.2f 圈）：里程计尺度或被推着走；"
            "半径仍是雷达直接测的，但别处不要再信这段里程计" % (self._wander_mm, self._laps))

    def _slip_tripped(self, angle: float, now_ns: int) -> bool:
        """打滑判据：按指令该转过的角度 vs 雷达实测推进的角度。

        底盘跟随看门狗比的是 odom 位移，轮子转、车没走时它看不见；这里比的是
        "指令"与"传感器"，打滑就一定会露馅。
        """
        if self._slip_ref is None:
            self._slip_ref = (angle, self._expect_ang, now_ns)
            return False
        ref_angle, ref_expect, ref_ns = self._slip_ref
        if (now_ns - ref_ns) / 1e9 < SLIP_WINDOW_S:
            return False
        measured = angle - ref_angle
        expected = self._expect_ang - ref_expect
        self._slip_ratio = measured / expected if expected > 1e-6 else 1.0
        self._slip_ref = (angle, self._expect_ang, now_ns)
        if expected < SLIP_MIN_EXPECT_RAD or self._slip_ratio >= self._slip_ratio_min:
            return False
        self._trip("雷达显示未在绕行：%.1fs 内按指令应转 %.0fdeg，实测只推进 %.0fdeg（疑似轮子打滑）"
                   % (SLIP_WINDOW_S, math.degrees(expected), math.degrees(measured)))
        return True

    # ---- 输出辅助 ----
    def _halt(self) -> None:
        self._cmd_pub.publish(Twist())

    def _hold(self, reason: str) -> None:
        previous = self._state
        if self._state not in ("DONE", "FAULT"):
            self._state = "PAUSED" if self._start_ns is not None else "WAITING"
            self._last_phi = None
            # 掉回等待就重置跟随基准：否则恢复后第一拍会拿旧位移做判断
            self._stall_ref = None
        # 状态变化或原因变化时打一条；同一原因持续时不刷屏。
        # 之前在 ORBIT 里掉回 PAUSED 且原因没变（例如连续两次丢柱心）时不会留痕，
        # 事后看日志像是"从没断过"，排障时很误导。
        if self._state != previous or self._hold_reason != reason:
            self._hold_reason = reason
            self.get_logger().info("暂停/等待（%s）：%s" % (self._state, reason))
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
            "radius_m": self._last_radius_m,
            "heading_err_deg": self._last_heading_deg,
            "radius_trend": self._trend,
            "radius_warn_s": round(self._warn_s, 2),
            "center_wander_mm": round(self._wander_mm, 1),
            "radar_speed_mps": round(self._radar_speed, 4),
            "radial_speed_mps": round(self._radial_speed, 4),
            "odom_speed_mps": round(self._odom_speed, 4),
            "slip_now": round(self._slip_now, 2),
            "slip_ratio": round(self._slip_ratio, 2),
            "laps": round(self._laps, 4),
            "angle_deg": round(math.degrees(self._angle), 2),
            "laps_target": self._laps_target,
            "omega_rps": round(self._omega_des, 4),
            "vmax_mps": self._max_linear,
            "wmax_rps": self._max_angular,
            "gate_ready": bool(self._gate_ready()),
            "capturing": bool(self._capturing),
            "capture_phase": self._capture_phase,
            "reason": self._hold_reason if self._state in ("WAITING", "PAUSED") else "",
            "center_age_s": None if self._center is None else
            round((self.get_clock().now().nanoseconds - self._center_ns) / 1e9, 2),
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
            point.z = MARKER_HEIGHT_M
            marker.points.append(point)
        array = MarkerArray()
        array.markers = [marker]
        self._marker_pub.publish(array)


def main() -> None:
    rclpy.init()
    node = OrbitController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C / 外部 shutdown 时 spin 会以异常退出，旧写法在 finally 里再调
        # rclpy.shutdown() 会抛 RCLError 并把退出码拖成 1，看着像节点崩了。
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()