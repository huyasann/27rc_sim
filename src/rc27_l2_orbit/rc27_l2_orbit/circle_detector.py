"""L2 中心圆柱的二维雷达识别。

一帧 LaserScan 进来，用"已知半径"的约束求圆柱轴心，
连续若干帧一致后才发布确认结果。已知半径把待求量从三个降到两个。
"""
import json
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# ---- 接口 ----
# 默认值取实车：直接 `ros2 run` 起来就是对的方向。仿真由 launch 显式覆盖。
NODE_NAME = "rc27_l2_circle_detector"          # 节点名
SCAN_TOPIC = "/odin1/scan"                     # 扫描输入（实车为点云切片）
CENTER_TOPIC = "/rc27/l2/cylinder_center"      # 圆柱轴心位姿输出
STATUS_TOPIC = "/rc27/l2/cylinder_status"      # 状态与质量指标输出
MARKER_TOPIC = "/rc27/l2/cylinder_markers"     # RViz 可视化
TARGET_FRAME = "odom"                          # 输出坐标系（实车=odom 恒定可用；map 需导航栈；仿真=field）
SCAN_FRAME_FALLBACK = "base_link"              # 消息没带 frame_id 时的兜底

# ---- 几何先验（来自 rc27_l1_red_v3/models/rc27_l1_red_v3/model.sdf）----
CYLINDER_RADIUS_M = 0.135      # 中心柱半径，⌀270mm
CYLINDER_BASE_Z_M = 0.900      # 中心柱底面高度
CYLINDER_TOP_Z_M = 1.600       # 中心柱顶面高度
SCAN_PLANE_Z_M = 1.110         # 二维扫描平面高度，仅用于可视化

# ---- 拟合与判据 ----
RANGE_MIN_M = 0.10             # 参与拟合的最近距离
RANGE_MAX_M = 1.50             # 参与拟合的最远距离
INLIER_TOL_M = 0.030           # 内点径向残差门限
MAX_RMS_M = 0.020              # 允许的拟合均方根残差
# 内点门限按"最远还希望识别到"的射线数定：底盘 0.70m、圆心距 0.585m 时柱面只占
# 视场 2*asin(0.135/0.585)=26.7°，720 线里约 54 个点，因此门限必须明显低于 54。
# 取 25 可覆盖到约 1.3m；再远射线数不足，交给半径先验与 RMS 判据兜底。
MIN_INLIER_COUNT = 25          # 最少内点数
MIN_ARC_DEG = 20.0             # 最少可见圆弧张角
PAIR_SAMPLES = 42              # 参与点对组合的采样点数
MIN_CHORD_M = 0.005            # 点对最小弦长，太小则交点病态
MIN_PAIR_CANDIDATES = 20       # 最少有效点对数
MAX_FIT_PASSES = 2             # 拟合轮数（首轮全点，次轮只用内点）

# ---- 分簇 ----
# 柱面在扫描里连续张角约 27度；8度空档只会切开不同物体，不会切开柱面本身
CLUSTER_GAP_DEG = 8.0          # 切簇的角度空档门限
MAX_CLUSTER_TRIALS = 3         # 最多尝试几簇，点数从多到少

# ---- 确认逻辑 ----
CONFIRM_FRAMES = 5             # 连续一致帧数
CONFIRM_TOL_M = 0.010          # 相邻帧圆心允许偏差
LOST_TIMEOUT_S = 0.50          # 超时判定丢失

# ---- 运行周期 ----
STATUS_PERIOD_S = 0.20         # 状态发布周期
TF_TIMEOUT_S = 0.20            # TF 查询超时

# ---- 可视化 ----
MARKER_CIRCLE_SAMPLES = 72     # 拟合圆采样点数
MARKER_SCALE_M = 0.02          # 点/线宽度


def angular_clusters(points: np.ndarray, gap_rad: float) -> list:
    """按扫描角度连续性把点云切成若干簇，按点数从多到少返回。

    柱面在扫描里是连续的一段；不同物体之间有角度空档。先切再拟合，避免
    "点最多的那堆东西"把圆心带走。跨 ±π 的首尾两簇若空档小于门限则合并。
    """
    if points.shape[0] < 3:
        return [points]
    angles = np.arctan2(points[:, 1], points[:, 0])
    order = np.argsort(angles)
    ordered = points[order]
    sorted_angles = angles[order]
    # 末尾补一个跨越 ±π 的角，方便一次性算环形相邻差
    gaps = np.diff(np.concatenate((sorted_angles, [sorted_angles[0] + 2.0 * np.pi])))
    break_index = set(np.nonzero(gaps > gap_rad)[0].tolist())

    segments = []
    start = 0
    for index in sorted(break_index):
        segments.append(ordered[start:index + 1])
        start = index + 1
    if start < ordered.shape[0]:
        segments.append(ordered[start:])

    # 首尾跨 ±π 相接的情况合并回一簇
    if len(segments) > 1 and (gaps.size - 1) not in break_index:
        segments[0] = np.vstack((segments[-1], segments[0]))
        segments.pop()

    segments.sort(key=lambda cluster: cluster.shape[0], reverse=True)
    return segments


def fit_fixed_radius(points: np.ndarray, radius: float) -> np.ndarray | None:
    """已知半径求圆心：点对交点取中位数。

    每个点对与已知半径给出两个候选圆心，圆柱在雷达外侧，所以取离雷达更远
    的那个解；对全部候选取中位数即为鲁棒估计。
    这里刻意不用牛顿迭代：贴着柱面时可见圆弧只有约 30°，固定半径问题沿
    径向近乎奇异，最小二乘方向会把圆心甩到天文数字上（实测发散到 1e9）。
    """
    count = points.shape[0]
    if count < 2:
        return None
    index = np.linspace(0, count - 1, min(PAIR_SAMPLES, count)).astype(int)
    candidates = []
    for i in range(index.size):
        first = points[index[i]]
        for j in range(i + 1, index.size):
            second = points[index[j]]
            chord = float(np.linalg.norm(second - first))
            if chord < MIN_CHORD_M or chord > 2.0 * radius:
                continue
            middle = 0.5 * (first + second)
            height = math.sqrt(max(radius * radius - 0.25 * chord * chord, 0.0))
            normal = np.array([-(second[1] - first[1]), second[0] - first[0]]) / chord
            option_a = middle + height * normal
            option_b = middle - height * normal
            candidates.append(option_a if np.linalg.norm(option_a) > np.linalg.norm(option_b)
                              else option_b)
    if len(candidates) < MIN_PAIR_CANDIDATES:
        return None
    return np.median(np.array(candidates), axis=0)


def arc_coverage_deg(points: np.ndarray, center: np.ndarray) -> float:
    """可见圆弧张角：用角度序列的最大空档反推覆盖角度。"""
    if points.shape[0] < 2:
        return 0.0
    angles = np.sort(np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0]))
    gaps = np.diff(angles)
    wrap_gap = angles[0] + 2.0 * math.pi - angles[-1]
    largest = max(float(gaps.max()) if gaps.size else 0.0, float(wrap_gap))
    return math.degrees(2.0 * math.pi - largest)


def quaternion_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """四元数转完整 3D 旋转矩阵。"""
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)],
    ])


def transform_scan_points(points: np.ndarray, translation: np.ndarray,
                          rotation: np.ndarray) -> np.ndarray:
    """将 LaserScan 平面点变换到目标系后投影到水平 XY 平面。"""
    points = np.asarray(points, dtype=np.float64)
    points_3d = np.column_stack((points, np.zeros(points.shape[0])))
    return (rotation @ points_3d.T).T[:, :2] + translation[:2]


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
        # 接口参数：仿真用 launch 覆盖，实车直接取默认值
        self.declare_parameter("scan_topic", SCAN_TOPIC)
        self.declare_parameter("target_frame", TARGET_FRAME)
        self.declare_parameter("marker_z_m", SCAN_PLANE_Z_M)

        self._radius = float(self.get_parameter("cylinder_radius_m").value)  # 拟合用半径
        self._range_max = float(self.get_parameter("range_max_m").value)     # 有效距离上限
        self._min_inliers = int(self.get_parameter("min_inlier_count").value)
        self._confirm_frames = int(self.get_parameter("confirm_frames").value)
        # 拟合判据可调：实车点云切片比仿真稠密且噪声大，需要在车上放宽
        self._inlier_tol = float(self.get_parameter("inlier_tol_m").value)
        self._max_rms = float(self.get_parameter("max_rms_m").value)
        self._cluster_gap = math.radians(float(self.get_parameter("cluster_gap_deg").value))
        self._scan_topic = str(self.get_parameter("scan_topic").value)       # 扫描输入话题
        self._target_frame = str(self.get_parameter("target_frame").value)   # 输出坐标系
        self._marker_z = float(self.get_parameter("marker_z_m").value)       # 可视化高度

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

        self._centers = deque(maxlen=max(self._confirm_frames, 1))  # 待确认圆心
        self._center = None                                        # 已确认圆心（field 系）
        self._state = "SEARCHING"                                  # 当前状态
        self._metrics = {"rms_m": None, "inliers": 0, "arc_deg": 0.0}
        self._last_good_ns = 0                                     # 最近一次成功确认时刻
        self._scan_count = 0
        self.create_timer(STATUS_PERIOD_S, self._publish_status)
        self.get_logger().info(
            "圆柱识别启动：输入 %s，半径 %.3fm，输出 %s（%s 系）"
            % (self._scan_topic, self._radius, CENTER_TOPIC, self._target_frame))

    # ---- 扫描点提取 ----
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

    # ---- 坐标变换 ----
    def _scan_points_to_target(self, points: np.ndarray, stamp) -> np.ndarray:
        frame = self._scan_frame
        for query in (stamp, rclpy.time.Time()):
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._target_frame, frame, query, Duration(seconds=TF_TIMEOUT_S))
                break
            except Exception:
                tf = None
        if tf is None:
            raise RuntimeError(
                "TF %s -> %s 不可用（实车：确认 rc2026_base_tf 在跑，它提供 odom->base_link；"
                "只在 l1_navigation.launch.py 里被拉起，只开传感器时要手动起）"
                % (frame, self._target_frame))
        q = tf.transform.rotation
        t = tf.transform.translation
        rot = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        translation = np.array([t.x, t.y, t.z])
        self._sensor_xy = translation[:2]
        # 先完整 3D 变换每个 z=0 扫描平面点，再投影到目标系水平 XY。
        return transform_scan_points(points, translation, rot)

    # ---- 主回调 ----
    def _on_scan(self, msg: LaserScan) -> None:
        self._scan_count += 1
        self._scan_frame = msg.header.frame_id or SCAN_FRAME_FALLBACK
        points = self._scan_to_points(msg)
        if points.shape[0] < self._min_inliers:
            self._reject("points=%d" % points.shape[0])
            return

        # 先把扫描平面内的每个点按 3D TF 变换至水平目标系，
        # 再聚类与拟合。若先在倾斜扫描平面按水平柱半径拟合会引入几何偏差。
        try:
            points = self._scan_points_to_target(points, msg.header.stamp)
        except RuntimeError as error:
            self._reject(str(error))
            return
        if not np.all(np.isfinite(points)):
            self._reject("变换后的扫描点含非有限值")
            return

        # 实车点云切片会把机械臂、队友车、墙一起投影；按角度分簇后逐簇尝试。
        clusters = angular_clusters(points, self._cluster_gap)
        fitted = None
        for cluster in clusters[:MAX_CLUSTER_TRIALS]:
            fitted = self._fit_cluster(cluster)
            if fitted is not None:
                break
        if fitted is None:
            self._reject("clusters=%d none passed" % len(clusters))
            return
        center = fitted["center"]
        rms = fitted["rms"]
        arc = fitted["arc"]
        count = fitted["inliers"]

        if not (np.isfinite(center[0]) and np.isfinite(center[1])):
            self._reject("center=(%s,%s) 非有限值" % (center[0], center[1]))
            return

        self._metrics = {"rms_m": round(rms, 4), "inliers": count, "arc_deg": round(arc, 1)}
        self._accept(center, msg.header.stamp)

    def _fit_cluster(self, points: np.ndarray) -> dict | None:
        """对一簇点做固定半径拟合；不满足判据返回 None。"""
        if points.shape[0] < self._min_inliers:
            return None
        center = fit_fixed_radius(points, self._radius)
        if center is None:
            return None
        residual = np.linalg.norm(points - center, axis=1) - self._radius
        inliers = np.abs(residual) < self._inlier_tol
        count = int(inliers.sum())
        if count < self._min_inliers:
            return None

        if MAX_FIT_PASSES > 1:
            refined = fit_fixed_radius(points[inliers], self._radius)
            if refined is not None:
                center = refined
        residual = np.linalg.norm(points[inliers] - center, axis=1) - self._radius
        rms = float(np.sqrt(np.mean(residual ** 2)))
        arc = arc_coverage_deg(points[inliers], center)
        if rms > self._max_rms or arc < MIN_ARC_DEG:
            return None
        return {"center": center, "rms": rms, "arc": arc, "inliers": count}

    def _accept(self, world: np.ndarray, stamp) -> None:
        """同一目标连续一致才升级为确认。"""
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
        self._publish_markers()

    def _reject(self, reason: str) -> None:
        if self._state == "CONFIRMED" and self._age_s() > LOST_TIMEOUT_S:
            self._state = "LOST"
            self._center = None
        elif self._state != "CONFIRMED":
            self._state = "SEARCHING"
        self._last_reject = reason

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
        if not self._centers and self._center is None:
            return
        center = self._center if self._center is not None else self._centers[-1]
        array = MarkerArray()

        circle = Marker()
        circle.header.frame_id = self._target_frame
        circle.header.stamp = self.get_clock().now().to_msg()
        circle.ns, circle.id = "pillar_fit", 0
        circle.type, circle.action = Marker.LINE_STRIP, Marker.ADD
        circle.pose.orientation.w = 1.0
        circle.scale.x = MARKER_SCALE_M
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
        axle.ns, axle.id = "pillar_fit", 1
        axle.type, axle.action = Marker.CYLINDER, Marker.ADD
        axle.pose.position.x, axle.pose.position.y = center
        axle.pose.position.z = 0.5 * (CYLINDER_BASE_Z_M + CYLINDER_TOP_Z_M)
        axle.pose.orientation.w = 1.0
        axle.scale.x = axle.scale.y = 2.0 * self._radius
        axle.scale.z = CYLINDER_TOP_Z_M - CYLINDER_BASE_Z_M
        axle.color.r, axle.color.g, axle.color.b, axle.color.a = 0.1, 0.9, 1.0, 0.35

        hub = Marker()
        hub.header = circle.header
        hub.ns, hub.id = "pillar_fit", 2
        hub.type, hub.action = Marker.SPHERE, Marker.ADD
        hub.pose.position.x, hub.pose.position.y = center
        hub.pose.position.z = self._marker_z
        hub.pose.orientation.w = 1.0
        hub.scale.x = hub.scale.y = hub.scale.z = 0.04
        hub.color.r, hub.color.g, hub.color.b, hub.color.a = 1.0, 0.4, 0.0, 1.0
        array.markers = [circle, axle, hub]
        self._marker_pub.publish(array)

    def _publish_status(self) -> None:
        if self._state == "CONFIRMED" and self._age_s() > LOST_TIMEOUT_S:
            self._state = "LOST"
            self._center = None
        age = self._age_s()
        self._publish_markers()
        payload = {
            "state": self._state,
            "radius_m": round(self._radius, 4),
            "rms_m": self._metrics["rms_m"],
            "inliers": self._metrics["inliers"],
            "arc_deg": self._metrics["arc_deg"],
            "age_s": None if age > 1e8 else round(age, 3),
            "scans": self._scan_count,
            "center": None if self._center is None else [round(v, 4) for v in self._center],
            "reject": self._last_reject,
        }
        self._status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))


def main() -> None:
    rclpy.init()
    node = CircleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
