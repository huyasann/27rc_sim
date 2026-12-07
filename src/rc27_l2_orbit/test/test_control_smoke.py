"""控制器的冒烟测试：不用仿真器，直接把 `_control` 空跑起来。

为什么需要它：曾经把 `_control` 里的 `cx` 写成 `center`，控制器进程启动 0.5 秒就崩，
而几何单测全绿——因为它们只调纯函数、不碰 `_control`。

这里用假时钟 + 假 TF + 假柱心把整圈跑完：
- 正常一圈必须收敛到目标半径、计满圈数、结束发零速；
- 四条中止路径（半径/航向/打滑/底盘未跟随）各跑一次，必须都能触发；
- 丢一帧柱心不能凭空多计圈。

世界模型只用两个角度：`phi_true` 决定雷达看到的几何，`phi_odo` 决定里程计报告的车位。
"轮子转、车没走"就是 phi_odo 涨而 phi_true 不涨——车没动，里程计以为动了。
"""
import json
import math

import pytest

rclpy = pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402

from rc27_l2_orbit.orbit_controller import OrbitController  # noqa: E402

DT = 0.05                 # 控制周期 20Hz
RADIUS = 0.585            # 目标圆心距
OMEGA = 0.08              # 目标角速度
TANGENT = RADIUS * OMEGA  # 名义切向速度 0.0468 m/s


# ---- 替身 ----
class FakeTime:
    def __init__(self, ns):
        self.nanoseconds = ns

    def to_msg(self):
        """marker 的 header 要一个真正的 ROS 时间戳。"""
        stamp = Time()
        stamp.sec = self.nanoseconds // 1_000_000_000
        stamp.nanosec = self.nanoseconds % 1_000_000_000
        return stamp


class FakeClock:
    """假时钟：只有步进才走，测试因此与真实耗时无关。"""

    def __init__(self):
        self.ns = 0

    def advance(self, dt=DT):
        self.ns += int(round(dt * 1e9))

    def now(self):
        return FakeTime(self.ns)


class Recorder:
    """替代 logger：把消息留下来给断言用。"""

    def __init__(self):
        self._lines = []

    def _take(self, level, msg, *args):
        self._lines.append((level, msg % args if args else msg))

    def info(self, msg, *args):
        self._take("info", msg, *args)

    def warn(self, msg, *args):
        self._take("warn", msg, *args)

    def error(self, msg, *args):
        self._take("error", msg, *args)

    def debug(self, msg, *args):
        pass

    def at(self, level):
        return [text for kind, text in self._lines if kind == level]

    def errors(self):
        return self.at("error")

    def warns(self):
        return self.at("warn")


class FakeWorld:
    """柱子在原点，车在半径 radius 的圆上绕；真值与 odom 分开算。

    - slip=0：轮子空转，车真的没动。odom 的**位置**照常前进。
    - yaw_from_odom：odom 的**航向**也跟着编码器说谎。这一项决定了打滑能不能被识破：
      航向诚实时（IMU 式）柱心的方位不推进，判据抓得住；航向也跟着撒谎时，
      "位移 + 转角"两笔账互相自洽，柱子的距离和方位双恒定，几何上就分辨不出来了。
    - stuck=True：车彻底卡住。真值、odom 都不动，用来单独测底盘看门狗。

    柱心是"从车上看"的：先算出柱子在真值车体系里的位置，再用 odom 的车位/航向
    把它摆回 odom 系。这样 `yaw` 一变，柱心跟着变，和实车上"雷达跟着车转"一致。
    """

    def __init__(self, radius=RADIUS, slip=1.0, yaw_offset=0.0, stuck=False,
                 yaw_from_odom=False):
        self.radius = radius
        self.slip = slip
        self.yaw_offset = yaw_offset
        self.stuck = stuck
        self.yaw_from_odom = yaw_from_odom
        self.phi_true = 0.0
        self.phi_odo = 0.0
        self.center_jump = (0.0, 0.0)

    def advance(self, dt=DT):
        if self.stuck:
            return
        self.phi_true += OMEGA * dt * self.slip
        self.phi_odo += OMEGA * dt

    def true_pose(self):
        """物理真值：打滑时位置与航向都不动。"""
        if self.stuck:
            return RADIUS, 0.0, self.yaw_offset
        return (self.radius * math.cos(self.phi_true),
                self.radius * math.sin(self.phi_true),
                self.phi_true + self.yaw_offset)

    def pose(self):
        """里程计报的车位（控制器只看这个）。航向可能来自 IMU，也可能来自编码器。"""
        if self.stuck:
            return RADIUS, 0.0, self.yaw_offset
        yaw = self.phi_odo if self.yaw_from_odom else self.phi_true
        return (self.radius * math.cos(self.phi_odo),
                self.radius * math.sin(self.phi_odo),
                yaw + self.yaw_offset)

    def center(self):
        """雷达量到的柱心：真值车体系里的相对位置，按 odom 的车位与航向摆回 odom。"""
        px, py, yaw = self.pose()
        tx, ty, yaw_true = self.true_pose()
        dx, dy = -tx, -ty                      # 柱子在原点
        ct, st = math.cos(yaw_true), math.sin(yaw_true)
        bx, by = ct * dx + st * dy, -st * dx + ct * dy      # 转到车体系
        c, s = math.cos(yaw), math.sin(yaw)
        return (px + c * bx - s * by + self.center_jump[0],
                py + s * bx + c * by + self.center_jump[1])


# ---- 装置 ----
@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def build(world):
    """造一个不带 ROS 运行时的控制器：时钟、TF、日志、出口全部换成替身。"""
    node = OrbitController()
    clock = FakeClock()
    log = Recorder()
    cmds = []

    node.get_clock = lambda: clock
    node.get_logger = lambda: log
    node._lookup_pose = lambda: world.pose()
    node._cmd_pub.publish = lambda msg: cmds.append(
        (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)))
    node._require_ready = False     # 仿真里没有门控心跳，与仿真档一致
    node._platform_limit = 0.0      # odom 系里没有台面边界，与实车档一致
    return node, clock, log, cmds


def shutdown(node):
    try:
        node.destroy_node()
    except Exception:       # TF 监听线程可能已在关闭中，别让它污染断言
        pass


def run(node, world, clock, cmds, steps):
    """步进 steps 拍；返回实际走的拍数。"""
    for index in range(steps):
        world.advance()
        clock.advance()
        cx, cy = world.center()
        msg = PoseStamped()
        msg.pose.position.x = cx
        msg.pose.position.y = cy
        node._on_center(msg)
        node._control()
        if node._state in ("DONE", "FAULT"):
            return index + 1
    return steps


def step(node, world, clock, dt=DT, feed=True):
    """走一拍，dt 可以不成 0.05：用来造时钟抖动 / 回退。

    世界与时钟必须按同一个 dt 前进，否则量到的运动与控制器算的时间对不上，
    测出来的就不是"控制器的鲁棒性"而是"装置的 bug"。
    """
    world.advance(dt)
    clock.advance(dt)
    if feed:
        cx, cy = world.center()
        msg = PoseStamped()
        msg.pose.position.x = cx
        msg.pose.position.y = cy
        node._on_center(msg)
    node._control()


def test_nominal_lap_completes_cleanly():
    """正常一圈：收敛、计满、不中止、指令不越界、结束发零速。"""
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    try:
        steps = run(node, world, clock, cmds, 1700)
        assert node._state == "DONE", (node._state, node._fault_reason)
        assert 0.99 <= node._laps <= 1.05, node._laps
        assert node._fault_reason == ""
        assert log.errors() == []
        # 半径收敛：整圈不该有可见的稳态偏差
        assert abs(node._last_radius_m - RADIUS) < 0.002, node._last_radius_m
        # 指令限幅：合速度与角速度都不许越界
        for vx, vy, wz in cmds:
            assert math.hypot(vx, vy) <= node._max_linear + 1e-6
            assert abs(wz) <= node._max_angular + 1e-6
        # 结束必须发零速，而不是断流
        assert cmds[-1] == (0.0, 0.0, 0.0)
        # 打滑判据不该误报
        assert node._slip_ratio > 0.9, node._slip_ratio
        assert steps >= 1500
    finally:
        shutdown(node)


def test_radar_speed_matches_motion():
    """雷达折算车速要等于真实切向速度，径向分量接近 0，并出现在状态 JSON 里。"""
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    published = []
    node._state_pub.publish = lambda msg: published.append(json.loads(msg.data))
    try:
        run(node, world, clock, cmds, 400)      # 20s，绕开启动瞬态
        assert abs(node._radar_speed - TANGENT) < 0.15 * TANGENT, node._radar_speed
        assert abs(node._radial_speed) < 0.005, node._radial_speed
        assert abs(node._slip_now - 1.0) < 0.2, node._slip_now
        node._publish_state()
        payload = published[-1]
        for key in ("radar_speed_mps", "radial_speed_mps", "odom_speed_mps",
                    "slip_now", "slip_ratio", "center_wander_mm"):
            assert key in payload, key
        assert abs(payload["radar_speed_mps"] - TANGENT) < 0.15 * TANGENT
    finally:
        shutdown(node)


def integrate(node, world, clock, cmds, dt=DT):
    """按上一拍指令积分假世界：先让控制器算指令，再让车体按指令运动。

    dR = vx·cosψ - vy·sinψ，R·dφ = vx·sinψ + vy·cosψ，其中 ψ = yaw - φ。
    这样 RADIAL_ALIGN 的原地转向、APPROACH 的径向进退才有真实响应，
    否则替身永远不动，测出来的只是"假世界不会转"。
    """
    clock.advance(dt)
    cx, cy = world.center()
    msg = PoseStamped()
    msg.pose.position.x = cx
    msg.pose.position.y = cy
    node._on_center(msg)
    node._control()
    vx, vy, wz = cmds[-1]
    px, py, yaw = world.true_pose()
    phi = math.atan2(py, px)
    psi = yaw - phi
    world.radius = max(0.05, world.radius + (vx * math.cos(psi) - vy * math.sin(psi)) * dt)
    world.phi_true += (vx * math.sin(psi) + vy * math.cos(psi)) * dt / max(world.radius, 1e-6)
    world.phi_odo = world.phi_true
    world.yaw_offset += wz * dt


def test_capture_from_arbitrary_radius_and_heading_is_radial_then_orbits():
    """任意半径/航向起步：先原地转向径向、径向收敛、对齐绕行航向，最后才计圈。"""
    world = FakeWorld(radius=RADIUS + 0.20, yaw_offset=math.radians(40.0))
    node, clock, log, cmds = build(world)
    radial_commands = []
    try:
        for _ in range(200):
            integrate(node, world, clock, cmds)
            vx, vy, wz = cmds[-1]
            radial_commands.append((vx, vy, wz))
            assert vy == pytest.approx(0.0)
            if node._capture_phase == "APPROACH":
                break
        assert node._capturing
        assert node._capture_phase == "APPROACH"
        assert radial_commands[0][0] == pytest.approx(0.0)
        assert abs(radial_commands[0][2]) > 0.0
        assert radial_commands[-1][0] < 0.0  # 半径偏大时车体前进方向朝柱心
        assert node._laps == 0.0
        assert world.radius < RADIUS + 0.20

        for _ in range(400):
            integrate(node, world, clock, cmds)
            assert cmds[-1][1] == pytest.approx(0.0)
            assert node._laps == 0.0
            # 半径进带时若航向已在 ±3° 内，控制器会直接结束捕获，不再经过末段对齐
            if not node._capturing or node._capture_phase == "HEADING_ALIGN":
                break
        assert abs(world.radius - RADIUS) < 0.03

        # 末段原地对齐到绕行航向 phi：捕获期间仍无切向平移和圈数累计。
        for _ in range(300):
            if not node._capturing:
                break
            integrate(node, world, clock, cmds)
            assert cmds[-1][1] == pytest.approx(0.0)
            assert node._laps == 0.0
        assert not node._capturing
        assert node._state == "ORBIT"
        assert node._laps == 0.0
        assert abs(world.radius - RADIUS) < 0.03
        step(node, world, clock)
        assert cmds[-1][1] > 0.0
        assert node._laps == pytest.approx(0.0, abs=1e-3)
        assert not log.errors()
    finally:
        shutdown(node)


def test_capture_from_too_close_drives_outward_without_flipping():
    """起始比目标近（但仍在安全下限外）：必须朝外走，且不做 180° 调头。"""
    world = FakeWorld(radius=RADIUS - 0.060, yaw_offset=0.0)
    node, clock, log, cmds = build(world)
    start_radius = world.radius
    try:
        integrate(node, world, clock, cmds)
        assert node._capturing
        assert node._capture_phase == "APPROACH"
        assert cmds[-1][0] > 0.0, "偏近时应前进远离柱心，而不是继续靠近"
        assert cmds[-1][2] == pytest.approx(0.0, abs=1e-9), "航向已对齐，不该出现调头"

        for _ in range(200):
            integrate(node, world, clock, cmds)
            assert cmds[-1][1] == pytest.approx(0.0)
            assert node._laps == 0.0
            if not node._capturing:
                break
        assert not node._capturing
        assert world.radius > start_radius + 0.02, (start_radius, world.radius)
        assert abs(world.radius - RADIUS) < 0.03
        assert not log.errors()
    finally:
        shutdown(node)


def test_too_close_start_trips_before_any_motion():
    """圆心距低于安全转向下限（目标以内 12.5cm）：第一拍就 FAULT 并输出零速。"""
    world = FakeWorld(radius=RADIUS - 0.145, yaw_offset=math.radians(30.0))
    node, clock, log, cmds = build(world)
    try:
        integrate(node, world, clock, cmds)
        assert node._state == "FAULT"
        assert "过近" in node._fault_reason
        assert cmds[-1] == (0.0, 0.0, 0.0)
        assert node._laps == 0.0
        assert world.radius == pytest.approx(RADIUS - 0.145)
    finally:
        shutdown(node)


def test_radius_fault_trips_after_drift():
    """绕到一半半径偏出 40mm：必须在 1s 左右中止，且原因指向半径。"""
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    try:
        run(node, world, clock, cmds, 100)      # 先正常跑进包络
        assert node._state == "ORBIT"
        world.radius = RADIUS + 0.040           # 车往外漂
        run(node, world, clock, cmds, 100)
        assert node._state == "FAULT", node._state
        assert "半径偏差" in node._fault_reason, node._fault_reason
        assert log.errors() and "半径偏差" in log.errors()[-1]
    finally:
        shutdown(node)


def test_heading_fault_trips_when_yaw_drifts():
    """航向偏出 12 度：必须中止，原因指向航向。"""
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    try:
        run(node, world, clock, cmds, 100)
        assert node._state == "ORBIT"
        world.yaw_offset = math.radians(12.0)
        run(node, world, clock, cmds, 100)
        assert node._state == "FAULT", node._state
        assert "航向偏差" in node._fault_reason, node._fault_reason
    finally:
        shutdown(node)


def test_slip_trips_when_wheels_spin_without_motion():
    """轮子空转、车没走：odom 一路前进，雷达一点没转，必须被抓住。"""
    world = FakeWorld(slip=0.0)      # 轮子空转、航向诚实（IMU 式）：位置不动，odom 位置在走
    node, clock, log, cmds = build(world)
    try:
        steps = run(node, world, clock, cmds, 300)      # 15s
        assert node._state == "FAULT", node._state
        assert "打滑" in node._fault_reason, node._fault_reason
        assert steps * DT <= 7.0, steps * DT            # 4s 窗口 + 余量
        assert node._slip_ratio < 0.4, node._slip_ratio
        # 雷达车速应该掉到 0，而 odom 仍报有速度
        assert node._radar_speed < 0.01, node._radar_speed
        assert node._odom_speed > 0.03, node._odom_speed
        # 定点不变量：柱心在 odom 里被推着走，必须喊过
        assert node._wander_warned
        assert any("漂" in line for line in log.warns()), log.warns()
    finally:
        shutdown(node)


def test_stall_watchdog_trips_when_pose_frozen():
    """车彻底卡住（指令在走、谁都没动）：底盘看门狗要在 3s 抓住，别等到打滑判据的 4s。"""
    world = FakeWorld(stuck=True)    # 彻底卡住：真值、odom、航向全停
    node, clock, log, cmds = build(world)
    try:
        steps = run(node, world, clock, cmds, 200)      # 10s
        assert node._state == "FAULT", node._state
        assert "底盘未跟随" in node._fault_reason, node._fault_reason
        assert steps * DT <= 4.5, steps * DT
    finally:
        shutdown(node)


def test_capture_fails_when_started_too_far():
    """摆位偏 150mm 且外部条件让它收不回来：12s 捕获窗口必须中止，而不是永远等。"""
    world = FakeWorld(radius=RADIUS + 0.150)
    node, clock, log, cmds = build(world)
    try:
        steps = run(node, world, clock, cmds, 400)      # 20s
        assert node._state == "FAULT", node._state
        assert "入场未收敛" in node._fault_reason, node._fault_reason
        assert steps * DT <= 13.5, steps * DT
    finally:
        shutdown(node)


def test_single_center_jump_does_not_count_laps():
    """柱心偶发跳变不能凭空多算圈数：一圈的样子得靠真实转动挣出来。"""
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    try:
        run(node, world, clock, cmds, 200)
        before = node._laps
        world.center_jump = (0.200, 0.0)       # 200mm 跳变，远超单周期 15 度门限
        run(node, world, clock, cmds, 1)
        world.center_jump = (0.0, 0.0)
        run(node, world, clock, cmds, 1)
        assert node._laps - before < 0.01, (before, node._laps)
        assert node._state == "ORBIT"
    finally:
        shutdown(node)


def test_dt_jitter_keeps_lap_accurate():
    """控制周期在 20~150ms 之间乱跳（比实车抖动大得多），圈数与收敛都不许变。

    实车的定时器不会正好 50ms：调度抖动、TF 堵塞、日志刷盘都会让它跳。
    圈数是"角度积分"而不是"拍数 × 名义 dt"，所以这里主要验证控制器真的用了
    实际 dt，而不是拿常数当时间。
    """
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    seed = 20261201
    try:
        for _ in range(6000):
            seed = (1103515245 * seed + 12345) % (2 ** 31)
            dt = 0.02 + 0.13 * (seed / 2 ** 31)      # 20~150ms
            step(node, world, clock, dt)
            if node._state in ("DONE", "FAULT"):
                break
        assert node._state == "DONE", (node._state, node._fault_reason)
        assert 0.99 <= node._laps <= 1.05, node._laps
        assert log.errors() == []
        for vx, vy, wz in cmds:
            assert math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz)
            assert math.hypot(vx, vy) <= node._max_linear + 1e-6
    finally:
        shutdown(node)


def test_center_gap_pauses_then_recovers():
    """柱子被挡 2s（识别中断）：停车、进 PAUSED、不判故障；恢复后接上继续绕。

    这里同时守着重捕获逻辑：中断期间实测推进为 0，如果不把打滑窗口的基准重开，
    恢复后的第一个窗口就会算出"没在绕行"而误中止。
    """
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    try:
        run(node, world, clock, cmds, 100)          # 5s，进 ORBIT
        assert node._state == "ORBIT", node._state
        laps_before = node._laps

        # 2s 不喂柱心；车视为已停住，所以世界也不前进
        for _ in range(40):
            clock.advance()
            node._control()
        assert node._state == "PAUSED", node._state
        assert node._fault_reason == ""
        assert cmds[-1] == (0.0, 0.0, 0.0)

        # 恢复后跑 8s（长于 4s 打滑窗口）
        run(node, world, clock, cmds, 160)
        assert node._state == "ORBIT", (node._state, node._fault_reason)
        gain = node._laps - laps_before
        assert 0.04 < gain < 0.14, gain             # 8s 理论约 0.10 圈
    finally:
        shutdown(node)


def test_clock_regression_frame_is_harmless():
    """时间戳回退 300ms：dt 会算出负数。必须钳成 0，不许倒退圈数、不许发出坏指令。"""
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    try:
        run(node, world, clock, cmds, 120)
        expect_before = node._expect_ang
        laps_before = node._laps

        clock.ns -= int(0.3e9)                      # 时钟往回跳
        step(node, world, clock)

        assert node._state == "ORBIT", (node._state, node._fault_reason)
        assert node._expect_ang == pytest.approx(expect_before, abs=1e-9)
        assert node._laps >= laps_before - 1e-9
        assert all(math.isfinite(value) for value in cmds[-1])

        for _ in range(1800):
            step(node, world, clock)
            if node._state in ("DONE", "FAULT"):
                break
        assert node._state == "DONE", (node._state, node._fault_reason)
    finally:
        shutdown(node)


def test_nonfinite_center_is_rejected():
    """NaN/Inf 柱心必须丢帧：它会污染半径、航向、打滑基准，最后把 NaN 发给底盘。"""
    world = FakeWorld()
    node, clock, log, cmds = build(world)
    try:
        run(node, world, clock, cmds, 60)
        good = node._center

        # 12 拍坏数据 = 0.6s，短于 1s 的柱心超时，所以不会转成 PAUSED
        for index in range(12):
            clock.advance()
            world.advance()
            msg = PoseStamped()
            msg.pose.position.x = float("nan") if index % 2 == 0 else float("inf")
            msg.pose.position.y = 0.0
            node._on_center(msg)
            node._control()

        assert node._center == good                 # 估计没被污染
        assert node._nan_center == 12
        assert any("非有限值" in line for line in log.warns()), log.warns()
        assert node._state == "ORBIT", (node._state, node._fault_reason)
        for vx, vy, wz in cmds:
            assert math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz)

        # 恢复后还能跑完整圈：打滑窗口与速度窗都没被 NaN 钉死
        for _ in range(1800):
            step(node, world, clock)
            if node._state in ("DONE", "FAULT"):
                break
        assert node._state == "DONE", (node._state, node._fault_reason)
        assert 0.99 <= node._laps <= 1.05
    finally:
        shutdown(node)


def test_gain_parameters_drive_the_command():
    """增益必须走参数：把 k_radius 置 0，径向修正就得跟着消失。

    实车要重调增益，重调的前提是它真的可调——这条防止有人又把常量写回控制律里。
    """
    world = FakeWorld(radius=RADIUS + 0.010)      # 往外偏 10mm
    node, clock, log, cmds = build(world)
    try:
        run(node, world, clock, cmds, 50)         # 跑过 2s 起步斜坡，切向速度才起来
        assert cmds[-1][0] < -0.005, cmds[-1]     # 偏外 → 径向指令为负
        assert cmds[-1][1] > 0.01, cmds[-1]       # 切向已在走
        cmds.clear()
        node._k_radius = 0.0
        step(node, world, clock)
        assert abs(cmds[-1][0]) < 1e-9, cmds[-1]
        assert abs(cmds[-1][1]) > 0.01            # 切向速度不受影响
    finally:
        shutdown(node)


def test_frozen_pose_with_lying_yaw_is_not_detectable():
    """把边界说清楚：车完全冻住、而 odom 的"位移 + 转角"两笔账互相自洽时，几何分辨不出来。

    这时柱子的距离与方位双恒定——和"正常绕行"看到的画面一模一样（正常绕行时柱子也
    正好在车尾、距离恒定）。任何只看柱子的判据都无法区别，本条测试断言的是现状：
    不中止、也不误报，圈数照样在涨。要兜住它只能靠外部信息（IMU 偏航率、第二个固定
    特征、或底盘回传的实际线速度），不在本包能力范围内。

    反过来说：如果 odom 的航向是诚实的（IMU 融合），同一种打滑就能被抓住——
    见 test_slip_trips_when_wheels_spin_without_motion。
    """
    world = FakeWorld(slip=0.0, yaw_from_odom=True)   # 编码器式航向，跟着位移一起撒谎
    node, clock, log, cmds = build(world)
    try:
        run(node, world, clock, cmds, 400)      # 20s
        assert node._state == "ORBIT"           # 既没中止，也没被识破
        assert node._laps > 0.1                 # 圈数照样在涨：这就是"假成功"的风险
        assert abs(node._radar_speed - TANGENT) < 0.1 * TANGENT
    finally:
        shutdown(node)