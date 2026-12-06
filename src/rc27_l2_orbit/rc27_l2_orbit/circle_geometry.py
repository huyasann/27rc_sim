"""纯几何识别函数，不依赖 ROS。

输入为单帧 scan 平面坐标点；输出为圆柱圆心候选及几何质量指标。
ROS 节点负责扫描过滤、TF、跨帧确认和发布。
"""
import math

import numpy as np

PAIR_SAMPLES = 42
MIN_CHORD_M = 0.005
MIN_PAIR_CANDIDATES = 20


def angular_clusters(points: np.ndarray, gap_rad: float) -> list:
    """按扫描角度连续性切簇并按点数降序排列；处理 ±pi 环绕。"""
    if points.shape[0] < 3:
        return [points]
    angles = np.arctan2(points[:, 1], points[:, 0])
    order = np.argsort(angles)
    ordered = points[order]
    sorted_angles = angles[order]
    gaps = np.diff(np.concatenate((sorted_angles, [sorted_angles[0] + 2.0 * np.pi])))
    break_index = set(np.nonzero(gaps > gap_rad)[0].tolist())

    segments = []
    start = 0
    for index in sorted(break_index):
        segments.append(ordered[start:index + 1])
        start = index + 1
    if start < ordered.shape[0]:
        segments.append(ordered[start:])
    if len(segments) > 1 and (gaps.size - 1) not in break_index:
        segments[0] = np.vstack((segments[-1], segments[0]))
        segments.pop()
    segments.sort(key=lambda cluster: cluster.shape[0], reverse=True)
    return segments


def fit_fixed_radius(points: np.ndarray, radius: float) -> np.ndarray | None:
    """已知半径求圆心：点对圆心候选的逐轴中位数，适合短弧。"""
    count = points.shape[0]
    if count < 2 or not math.isfinite(radius) or radius <= 0.0:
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
    center = np.median(np.asarray(candidates), axis=0)
    return center if np.all(np.isfinite(center)) else None


def _span_deg(angles: np.ndarray) -> float:
    """计算角度覆盖跨度：360° 减去最大空档。"""
    angles = np.sort(angles)
    gaps = np.diff(angles)
    wrap_gap = angles[0] + 2.0 * math.pi - angles[-1]
    largest = max(float(gaps.max()) if gaps.size else 0.0, float(wrap_gap))
    return math.degrees(2.0 * math.pi - largest)


def visible_arc_deg(points: np.ndarray) -> float:
    """传感器视角看到的弧张角。"""
    if points.shape[0] < 2:
        return 0.0
    return _span_deg(np.arctan2(points[:, 1], points[:, 0]))


def arc_coverage_deg(points: np.ndarray, center: np.ndarray) -> float:
    """以拟合圆心观察的弧张角，仅作诊断。"""
    if points.shape[0] < 2:
        return 0.0
    return _span_deg(np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0]))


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
    translation = np.asarray(translation, dtype=np.float64)
    rotation = np.asarray(rotation, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("points must have shape (N, 2)")
    if translation.shape != (3,) or rotation.shape != (3, 3):
        raise ValueError("translation and rotation must have shape (3,) and (3, 3)")
    points_3d = np.column_stack((points, np.zeros(points.shape[0])))
    return (rotation @ points_3d.T).T[:, :2] + translation[:2]
