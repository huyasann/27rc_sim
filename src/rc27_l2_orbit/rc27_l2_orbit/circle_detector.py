"""L2 中心圆柱的二维雷达识别 ROS 节点。

单帧几何计算在 circle_geometry.py（纯 NumPy，不依赖 ROS）；本节点负责
LaserScan/TF 接入、扫描点水平化、跨帧确认、状态与可视化发布。
"""
import json
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .circle_geometry import (angular_clusters, arc_coverage_deg, fit_fixed_radius,
                              quaternion_to_matrix, transform_scan_points, visible_arc_deg)

# ---- 接口 ----
NODE_NAME = "rc27_l2_circle_detector"
SCAN_TOPIC = "/odin1/scan"
CENTER_TOPIC = "/rc27/l2/cylinder_center"
STATUS_TOPIC = "/rc27/l2/cylinder_status"
MARKER_TOPIC = "/rc27/l2/cylinder_markers"
TARGET_FRAME = "odom"
SCAN_FRAME_FALLBACK = "base_link"

# ---- 场地先验 ----
CYLINDER_RADIUS_M = 0.135
CYLINDER_BASE_Z_M = 0.900
CYLINDER_TOP_Z_M = 1.600
MARKER_HEIGHT_M = 1.110

# ---- 识别判据 ----
RANGE_MIN_M = 0.10
RANGE_MAX_M = 1.50
INLIER_TOL_M = 0.030
MAX_RMS_M = 0.020
MIN_INLIER_COUNT = 25
MIN_ARC_DEG = 15.0
CLUSTER_GAP_DEG = 8.0
MAX_CLUSTER_TRIALS = 8
CONFIRM_FRAMES = 5
CONFIRM_TOL_M = 0.010
LOST_TIMEOUT_S = 1.00

# ---- 节点与可视化周期 ----
STATUS_PERIOD_S = 0.20
TF_TIMEOUT_S = 0.00
MARKER_CIRCLE_SAMPLES = 72
MARKER_SCALE_M = 0.02


class CircleDetector(Node):
    """二维雷达圆柱识别节点。"""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)
        self.declare_parameter("cylinder_radius_m", CYLINDER_RADIUS_M)
        self.declare_parameter("range_max_m", RANGE_MAX_M)
        self.declare_parameter("min_inlier_count", MIN_INLIER_COUNT)
        self.declare_parameter("confirm_frames", CONFIRM_FRAMES)
        self.declare_parameter("inlier_tol_m", INLIER_TOL_M)
        self.declare_parameter("max_rms_m", MAX_RMS_M)
        self.declare_parameter("cluster_gap_deg", CLUSTER_GAP_DEG)
        self.declare_parameter("min_arc_deg", MIN_ARC_DEG)
        self.declare_parameter("scan_topic", SCAN_TOPIC)
        self.declare_parameter("target_frame", TARGET_FRAME)
        self.declare_parameter("marker_z_m", MARKER_HEIGHT_M)

        self._radius = float(self.get_parameter("cylinder_radius_m").value)
        self._range_max = float(self.get_parameter("range_max_m").value)
        self._min_inliers = int(self.get_parameter("min_inlier_count").value)
        self._confirm_frames = int(self.get_parameter("confirm_frames").value)
        self._inlier_tol = float(self.get_parameter("inlier_tol_m").value)
        self._max_rms = float(self.get_parameter("max_rms_m").value)
        self._cluster_gap = math.radians(float(self.get_parameter("cluster_gap_deg").value))
        self._min_arc = float(self.get_parameter("min_arc_deg").value)
        self._scan_topic = str(self.get_parameter("scan_topic").value)
        self._target_frame = str(self.get_parameter("target_frame").value)
        self._marker_z = float(self.get_parameter("marker_z_m").value)

        scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST)
        pub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        self._center_pub = self.create_publisher(PoseStamped, CENTER_TOPIC, pub_qos)
        self._status_pub = self.create_publisher(String, STATUS_TOPIC, pub_qos)
        self._marker_pub = self.create_publisher(MarkerArray, MARKER_TOPIC, pub_qos)
        self.create_subscription(LaserScan, self._scan_topic, self._on_scan, scan_qos)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._centers = deque(maxlen=max(self._confirm_frames, 1))
        self._center = None
        self._state = "SEARCHING"
        self._metrics = {"rms_m": None, "inliers": 0, "arc_deg": 0.0, "cap_deg": 0.0,
                         "scan_span_deg": 0.0}
        self._last_good_ns = 0
        self._last_reject = ""
        self._sensor_xy = None
        self._scan_count = 0
        self.create_timer(STATUS_PERIOD_S, self._publish_status)
        self.get_logger().info(
            "圆柱识别启动：输入 %s，半径 %.3fm，输出 %s（%s 系）"
            % (self._scan_topic, self._radius, CENTER_TOPIC, self._target_frame))

    def _scan_to_points(self, msg: LaserScan) -> np.ndarray:
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        if ranges.size == 0:
            return np.zeros((0, 2))
        angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= max(RANGE_MIN_M, msg.range_min)) \
            & (ranges <= min(self._range_max, msg.range_max))
        if not np.any(valid):
            return np.zeros((0, 2))
        selected = ranges[valid]
        return np.column_stack((selected * np.cos(angles[valid]),
                                selected * np.sin(angles[valid])))

    def _scan_points_to_target(self, points: np.ndarray, stamp) -> np.ndarray:
        frame = self._scan_frame
        # 单线程执行器不能在回调里等 TF：TF 回调排在同一执行器后面，会等自己。
        for query in (stamp, rclpy.time.Time()):
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._target_frame, frame, query, Duration(seconds=0.0))
                break
            except Exception:
                tf = None
        if tf is None:
            raise RuntimeError(
                "TF %s -> %s 不可用（确认 rc2026_base_tf 正在运行）" % (frame, self._target_frame))
        q = tf.transform.rotation
        t = tf.transform.translation
        rot = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        translation = np.array([t.x, t.y, t.z])
        self._sensor_xy = translation[:2]
        # LaserScan 的 points 位于 frame 的 z=0 平面。先完整 3D 变换每个点，
        # 再投影到目标系的水平 XY；这样有正确 TF 时可处理扫描面俯仰/横滚。
        return transform_scan_points(points, translation, rot)

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan_count += 1
        self._scan_frame = msg.header.frame_id or SCAN_FRAME_FALLBACK
        points = self._scan_to_points(msg)
        if points.shape[0] < self._min_inliers:
            self._reject("points=%d" % points.shape[0])
            return
        # 必须在雷达原点的传感器系按连续扫描射线分簇，再把每簇点变换到固定系拟合。
        # 先变换再按固定系原点极角分簇，会把近距离目标因视差切成多个伪簇；机器人
        # 离柱 1m 时我们确实观察到整段柱弧被切为 4~5 簇，导致所有拟合失败。
        clusters = angular_clusters(points, self._cluster_gap)
        try:
            fitted = None
            sensor_xy = None
            for cluster in clusters[:MAX_CLUSTER_TRIALS]:
                world_cluster = self._scan_points_to_target(cluster, msg.header.stamp)
                sensor_xy = self._sensor_xy.copy()
                if not np.all(np.isfinite(world_cluster)):
                    continue
                fitted = self._fit_cluster(world_cluster, sensor_xy, scan_cluster=cluster)
                if fitted is not None:
                    break
        except RuntimeError as error:
            self._reject(str(error))
            return
        if fitted is None:
            self._reject("clusters=%d none passed" % len(clusters))
            return
        center = fitted["center"]
        if not (np.isfinite(center[0]) and np.isfinite(center[1])):
            self._reject("center=(%s,%s) 非有限值" % (center[0], center[1]))
            return
        self._metrics = {"rms_m": round(fitted["rms"], 4), "inliers": fitted["inliers"],
                         "arc_deg": round(fitted["arc"], 1), "cap_deg": round(fitted["cap"], 1),
                         "scan_span_deg": round(fitted["scan_span"], 1)}
        self._accept(center, msg.header.stamp)

    def _fit_cluster(self, points: np.ndarray, sensor_xy: np.ndarray | None = None,
                     scan_cluster: np.ndarray | None = None) -> dict | None:
        if points.shape[0] < self._min_inliers:
            return None
        # Use the near-side intersection branch for a short visible arc. The legacy
        # farthest-from-origin rule chooses the opposite circle center after the scan
        # points have been transformed into a fixed frame; that can produce a tiny RMS
        # while shifting the center by twice the sensor distance.
        center = fit_fixed_radius(points, self._radius, sensor_origin=sensor_xy)
        if center is None:
            return None
        residual = np.linalg.norm(points - center, axis=1) - self._radius
        inliers = np.abs(residual) < self._inlier_tol
        count = int(inliers.sum())
        if count < self._min_inliers:
            return None
        refined = fit_fixed_radius(points[inliers], self._radius, sensor_origin=sensor_xy)
        if refined is not None:
            center = refined
        residual = np.linalg.norm(points[inliers] - center, axis=1) - self._radius
        rms = float(np.sqrt(np.mean(residual ** 2)))
        # Quality gate is the cylinder arc coverage at its fitted center. Preserve the
        # original sensor scan span separately for diagnostics; it is not the same angle.
        arc = arc_coverage_deg(points[inliers], center)
        scan_span = (visible_arc_deg(scan_cluster[inliers]) if scan_cluster is not None
                     else visible_arc_deg(points[inliers]))
        cap = arc_coverage_deg(points[inliers], center)
        if rms > self._max_rms or arc < self._min_arc:
            return None
        return {"center": center, "rms": rms, "arc": arc, "cap": cap,
                "scan_span": scan_span, "inliers": count}

    def _accept(self, world: np.ndarray, stamp) -> None:
        if self._centers and float(np.linalg.norm(world - np.array(self._centers[-1]))) > CONFIRM_TOL_M:
            self._centers.clear()
        self._centers.append((float(world[0]), float(world[1])))
        if len(self._centers) >= self._confirm_frames:
            self._state = "CONFIRMED"
            self._center = (float(world[0]), float(world[1]))
            self._last_good_ns = self.get_clock().now().nanoseconds
            self._publish_center(stamp)
        elif self._state == "SEARCHING":
            self._state = "CANDIDATE"

    def _reject(self, reason: str) -> None:
        if not self._expire_if_lost() and self._state != "CONFIRMED":
            self._state = "SEARCHING"
        self._last_reject = reason

    def _expire_if_lost(self) -> bool:
        if self._state == "CONFIRMED" and self._age_s() > LOST_TIMEOUT_S:
            self._state = "LOST"
            self._center = None
            return True
        return False

    def _age_s(self) -> float:
        if not self._last_good_ns:
            return 1e9
        return (self.get_clock().now().nanoseconds - self._last_good_ns) / 1e9

    def _publish_center(self, stamp) -> None:
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self._target_frame
        msg.pose.position.x = self._center[0]
        msg.pose.position.y = self._center[1]
        msg.pose.position.z = self._marker_z
        msg.pose.orientation.w = 1.0
        self._center_pub.publish(msg)

    def _publish_markers(self) -> None:
        array = MarkerArray()
        center = self._center if self._center is not None else (self._centers[-1] if self._centers else None)
        if center is None:
            return
        circle = Marker()
        circle.header.frame_id = self._target_frame
        circle.header.stamp = self.get_clock().now().to_msg()
        circle.ns, circle.id = "cylinder_fit", 0
        circle.type, circle.action = Marker.LINE_STRIP, Marker.ADD
        circle.scale.x = MARKER_SCALE_M
        circle.pose.orientation.w = 1.0
        circle.color.r, circle.color.g, circle.color.b, circle.color.a = 0.0, 1.0, 0.9, 1.0
        for index in range(MARKER_CIRCLE_SAMPLES + 1):
            angle = 2.0 * math.pi * index / MARKER_CIRCLE_SAMPLES
            point = Point()
            point.x = center[0] + self._radius * math.cos(angle)
            point.y = center[1] + self._radius * math.sin(angle)
            point.z = self._marker_z
            circle.points.append(point)
        axle = Marker()
        axle.header = circle.header
        axle.ns, axle.id = "cylinder_fit", 1
        axle.type, axle.action = Marker.CYLINDER, Marker.ADD
        axle.pose.position.x, axle.pose.position.y = center
        axle.pose.position.z = 0.5 * (CYLINDER_BASE_Z_M + CYLINDER_TOP_Z_M)
        axle.pose.orientation.w = 1.0
        axle.scale.x = axle.scale.y = 2.0 * self._radius
        axle.scale.z = CYLINDER_TOP_Z_M - CYLINDER_BASE_Z_M
        axle.color.r, axle.color.g, axle.color.b, axle.color.a = 0.1, 0.9, 1.0, 0.35
        hub = Marker()
        hub.header = circle.header
        hub.ns, hub.id = "cylinder_fit", 2
        hub.type, hub.action = Marker.SPHERE, Marker.ADD
        hub.pose.position.x, hub.pose.position.y = center
        hub.pose.position.z = self._marker_z
        hub.pose.orientation.w = 1.0
        hub.scale.x = hub.scale.y = hub.scale.z = 0.04
        hub.color.r, hub.color.g, hub.color.b, hub.color.a = 1.0, 0.4, 0.0, 1.0
        array.markers = [circle, axle, hub]
        self._marker_pub.publish(array)

    def _publish_status(self) -> None:
        self._expire_if_lost()
        age = self._age_s()
        self._publish_markers()
        payload = {
            "state": self._state, "radius_m": round(self._radius, 4),
            "rms_m": self._metrics["rms_m"], "inliers": self._metrics["inliers"],
            "arc_deg": self._metrics["arc_deg"], "cap_deg": self._metrics["cap_deg"],
            "scan_span_deg": self._metrics["scan_span_deg"],
            "age_s": None if age > 1e8 else round(age, 3), "scans": self._scan_count,
            "center": None if self._center is None else [round(v, 4) for v in self._center],
            "surface_range_m": (None if self._center is None or self._sensor_xy is None
                                 else round(float(np.linalg.norm(self._center - self._sensor_xy)) - self._radius, 3)),
            "reject": self._last_reject,
        }
        self._status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))


def main() -> None:
    rclpy.init()
    node = CircleDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
