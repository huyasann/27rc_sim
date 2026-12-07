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


def fit_fixed_radius(points: np.ndarray, radius: float,
                     sensor_origin: np.ndarray | None = None) -> np.ndarray | None:
    """Fit circle with known radius using every scan return and robust least squares.

    Deterministic multi-start uses pair-defined circle centers as seeds. The exact-radius
    fit objective is then minimized over the complete arc with a Huber IRLS step, and the
    best finite solution is returned. sensor_origin selects the physically visible branch.
    """
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or points.shape[0] < 3:
        return None
    if not math.isfinite(radius) or radius <= 0.0 or not np.all(np.isfinite(points)):
        return None
    count = points.shape[0]
    sample = np.linspace(0, count - 1, min(PAIR_SAMPLES, count)).astype(int)
    origin = np.zeros(2) if sensor_origin is None else np.asarray(sensor_origin, dtype=float)
    if origin.shape != (2,) or not np.all(np.isfinite(origin)):
        return None
    seeds = []
    for ii in range(sample.size):
        p1 = points[sample[ii]]
        for jj in range(ii + 1, sample.size):
            p2 = points[sample[jj]]
            chord_vec = p2 - p1
            chord = float(np.linalg.norm(chord_vec))
            if chord < MIN_CHORD_M or chord > 2.0 * radius:
                continue
            midpoint = 0.5 * (p1 + p2)
            height = math.sqrt(max(radius * radius - 0.25 * chord * chord, 0.0))
            normal = np.array([-chord_vec[1], chord_vec[0]]) / chord
            c1, c2 = midpoint + height * normal, midpoint - height * normal
            # For visible near-side surface, the center is farther from the sensor
            # than the measured surface. This resolves the two-circle ambiguity.
            seeds.append(c1 if np.linalg.norm(c1-origin) > np.linalg.norm(c2-origin) else c2)
    if len(seeds) < MIN_PAIR_CANDIDATES:
        return None
    best = None
    best_cost = math.inf
    for seed in seeds[::max(1, len(seeds)//80)]:
        center = seed.copy()
        for _ in range(30):
            delta = center[None, :] - points
            ranges = np.linalg.norm(delta, axis=1)
            if np.any(ranges < 1e-8):
                break
            residual = ranges - radius
            jac = delta / ranges[:, None]
            # Huber weights, 5 mm transition, to limit isolated noisy/dropout edges.
            weights = np.ones_like(residual)
            mask = np.abs(residual) > 0.005
            weights[mask] = 0.005 / np.abs(residual[mask])
            lhs = jac.T @ (weights[:, None] * jac)
            rhs = jac.T @ (weights * residual)
            try:
                step = np.linalg.solve(lhs + 1e-12*np.eye(2), rhs)
            except np.linalg.LinAlgError:
                break
            if not np.all(np.isfinite(step)):
                break
            center -= step
            if np.linalg.norm(step) < 1e-8:
                break
        residual = np.linalg.norm(points-center, axis=1) - radius
        # Visible-branch guard: all sensor-to-surface range vectors point toward center.
        surface = points - origin
        toward = center[None, :] - points
        if np.mean(np.sum(surface*toward, axis=1) > 0.0) < 0.8:
            continue
        cost = float(np.median(np.abs(residual))) + 0.25*float(np.sqrt(np.mean(residual**2)))
        if math.isfinite(cost) and cost < best_cost:
            best, best_cost = center.copy(), cost
    return best if best is not None and np.all(np.isfinite(best)) else None


def _span_deg(angles: np.ndarray) -> float:
    angles = np.sort(angles)
    gaps = np.diff(angles)
    wrap_gap = angles[0] + 2.0 * math.pi - angles[-1]
    largest = max(float(gaps.max()) if gaps.size else 0.0, float(wrap_gap))
    return math.degrees(2.0 * math.pi - largest)


def visible_arc_deg(points: np.ndarray) -> float:
    if points.shape[0] < 2:
        return 0.0
    # Historical public metric is angular coverage of the scan returns around their
    # origin (used by standalone scan-plane fixtures). Fixed-frame detector calls this
    # with center-translated points to measure cylinder arc at its fitted center.
    return _span_deg(np.arctan2(points[:, 1], points[:, 0]))


def arc_coverage_deg(points: np.ndarray, center: np.ndarray) -> float:
    if points.shape[0] < 2:
        return 0.0
    return _span_deg(np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0]))


def quaternion_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ])


def transform_scan_points(points: np.ndarray, translation: np.ndarray,
                          rotation: np.ndarray) -> np.ndarray:
    points = np.asarray(points, dtype=np.float64)
    translation = np.asarray(translation, dtype=np.float64)
    rotation = np.asarray(rotation, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("points must have shape (N, 2)")
    if translation.shape != (3,) or rotation.shape != (3, 3):
        raise ValueError("translation and rotation must have shape (3,) and (3, 3)")
    points_3d = np.column_stack((points, np.zeros(points.shape[0])))
    return (rotation @ points_3d.T).T[:, :2] + translation[:2]
