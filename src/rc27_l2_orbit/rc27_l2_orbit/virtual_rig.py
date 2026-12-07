"""软件替身：在没有 Gazebo、没有实车的情况下跑通实车入口。

它替代的是这一层（其余全部用真实代码）：

    /odin1/scan          ← 这里按柱面几何算出来
    odom->base_link      ← 这里按收到的 /car_nav2/cmd_vel 积分
    /rc27_serial_driver/control_ready ← 这里持续发 true

识别节点、控制器、launch、实车 YAML 都是真的，所以话题名、QoS、参数名、
TF 链、门控时序一旦有错，这里就会暴露，不需要等硬件。

用法（两个终端）：

    ros2 launch rc27_l2_orbit l2_soft_rig.launch.py
    ros2 topic echo /rc27/l2/orbit_state

注意：本节点只用于软件验证，不得出现在实车运动链路里；它不发门控命令，
也不模拟驱动，`/car_nav2/cmd_vel` 只有它自己在消费。
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64MultiArray
from tf2_ros import TransformBroadcaster


class VirtualRig(Node):
    def __init__(self) -> None:
        super().__init__("rc27_l2_virtual_rig")

        self.declare_parameter("pillar_radius_m", 0.135)
        self.declare_parameter("start_radius_m", 0.900)
        self.declare_parameter("start_yaw_offset_deg", 40.0)
        self.declare_parameter("beams", 730)
        self.declare_parameter("range_min_m", 0.20)
        self.declare_parameter("range_max_m", 3.00)
        self.declare_parameter("scan_rate_hz", 10.0)
        self.declare_parameter("tf_rate_hz", 20.0)
        self.declare_parameter("scan_topic", "/odin1/scan")
        self.declare_parameter("cmd_topic", "/car_nav2/cmd_vel")
        self.declare_parameter("gate_topic", "/rc27_serial_driver/control_ready")
        self.declare_parameter("fixed_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("scan_frame", "odin1")

        self._pillar_r = float(self.get_parameter("pillar_radius_m").value)
        self._radius = float(self.get_parameter("start_radius_m").value)
        self._phi = math.pi / 2.0                     # 柱心在 +y 方向
        # 世界系航向单独积分。注意别把"相对径向的偏角 psi"当成世界航向积分：
        # psi = yaw - phi 会随 phi 一起变，直接 psi += wz*dt 等于把绕圈旋转算两遍。
        self._yaw = self._phi + math.radians(
            float(self.get_parameter("start_yaw_offset_deg").value))
        self._beams = int(self.get_parameter("beams").value)
        self._range_min = float(self.get_parameter("range_min_m").value)
        self._range_max = float(self.get_parameter("range_max_m").value)
        self._fixed = str(self.get_parameter("fixed_frame").value)
        self._base = str(self.get_parameter("base_frame").value)
        self._scan_frame = str(self.get_parameter("scan_frame").value)

        self._cmd = Twist()
        self._cmd_ns = 0
        self._last_ns = self.get_clock().now().nanoseconds

        scan_topic = str(self.get_parameter("scan_topic").value)
        cmd_topic = str(self.get_parameter("cmd_topic").value)
        gate_topic = str(self.get_parameter("gate_topic").value)

        self._scan_pub = self.create_publisher(LaserScan, scan_topic, 10)
        self.create_subscription(Twist, cmd_topic, self._on_cmd, 10)
        self._gate_pub = self.create_publisher(Bool, gate_topic, 10)
        self._tf = TransformBroadcaster(self)

        scan_hz = float(self.get_parameter("scan_rate_hz").value)
        tf_hz = float(self.get_parameter("tf_rate_hz").value)
        self.create_timer(1.0 / scan_hz, self._publish_scan)
        self.create_timer(1.0 / tf_hz, self._publish_tf)
        self.create_timer(1.0 / tf_hz, self._step)
        self._truth_pub = self.create_publisher(Float64MultiArray, "/virtual_rig/truth", 10)
        self.create_timer(0.2, self._publish_truth)

        self.get_logger().info(
            "软件替身启动：柱 r=%.3fm，起点 %.3fm / 偏航 %+.0fdeg，扫描发到 %s，监听 %s"
            % (self._pillar_r, self._radius, math.degrees(self._heading_error()), scan_topic, cmd_topic))

    # ---- 输入 ----
    def _on_cmd(self, msg: Twist) -> None:
        self._cmd = msg
        self._cmd_ns = self.get_clock().now().nanoseconds

    def _current_cmd(self) -> Twist:
        # 300ms 没新指令就按 0 处理：和门控"指令超时补零"的语义一致
        if (self.get_clock().now().nanoseconds - self._cmd_ns) / 1e9 > 0.3:
            return Twist()
        return self._cmd

    # ---- 运动积分（与单测 integrate 同一套运动学）----
    def _step(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        dt = (now_ns - self._last_ns) / 1e9
        self._last_ns = now_ns
        dt = max(0.0, min(dt, 0.2))
        cmd = self._current_cmd()
        vx, vy, wz = cmd.linear.x, cmd.linear.y, cmd.angular.z
        psi = self._heading_error()
        d_radius = vx * math.cos(psi) - vy * math.sin(psi)
        d_phi = vx * math.sin(psi) + vy * math.cos(psi)
        self._radius = max(0.05, self._radius + d_radius * dt)
        if self._radius > 1e-6:
            self._phi = self._phi + d_phi * dt / self._radius
        self._yaw = self._yaw + wz * dt

    def _heading_error(self) -> float:
        delta = self._yaw - self._phi
        return math.atan2(math.sin(delta), math.cos(delta))

    # ---- 输出 ----
    def _publish_tf(self) -> None:
        self._gate_pub.publish(Bool(data=True))
        now = self.get_clock().now().to_msg()
        yaw = self._yaw
        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = self._fixed
        tf.child_frame_id = self._base
        tf.transform.translation.x = self._radius * math.cos(self._phi)
        tf.transform.translation.y = self._radius * math.sin(self._phi)
        tf.transform.rotation.z = math.sin(yaw / 2.0)
        tf.transform.rotation.w = math.cos(yaw / 2.0)
        self._tf.sendTransform(tf)

        # 传感器与车体同轴（本替身不模拟斜装；斜装需要真实外参才能有意义）
        sensor = TransformStamped()
        sensor.header.stamp = now
        sensor.header.frame_id = self._base
        sensor.child_frame_id = self._scan_frame
        sensor.transform.rotation.w = 1.0
        self._tf.sendTransform(sensor)

    def _publish_truth(self) -> None:
        """真值：[x, y, yaw, radius, phi, psi, cmd_vx, cmd_vy, cmd_wz]（调试用）。"""
        yaw = self._yaw
        cmd = self._current_cmd()
        msg = Float64MultiArray()
        msg.data = [self._radius * math.cos(self._phi), self._radius * math.sin(self._phi),
                    yaw, self._radius, self._phi, self._heading_error(),
                    cmd.linear.x, cmd.linear.y, cmd.angular.z]
        self._truth_pub.publish(msg)

    def _publish_scan(self) -> None:
        yaw = self._yaw
        ox = self._radius * math.cos(self._phi)
        oy = self._radius * math.sin(self._phi)
        inc = 2.0 * math.pi / max(1, self._beams - 1)
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self._scan_frame
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = inc
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / float(self.get_parameter("scan_rate_hz").value)
        scan.range_min = self._range_min
        scan.range_max = self._range_max
        r2 = self._pillar_r * self._pillar_r
        ranges = []
        for i in range(self._beams):
            a = scan.angle_min + i * inc
            wa = yaw + a
            dx, dy = math.cos(wa), math.sin(wa)
            b = ox * dx + oy * dy
            disc = b * b - (ox * ox + oy * oy - r2)
            if disc < 0.0:
                ranges.append(float("inf"))
                continue
            t = -b - math.sqrt(disc)
            if t <= 0.02 or t > self._range_max:
                ranges.append(float("inf"))
            else:
                ranges.append(t)
        scan.ranges = ranges
        self._scan_pub.publish(scan)


def main() -> None:
    rclpy.init()
    node = VirtualRig()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
