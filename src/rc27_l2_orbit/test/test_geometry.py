"""几何纯函数的离线测试：不需要 ROS 图、不需要仿真。

覆盖分簇、固定半径拟合、可见弧和跨 ±pi 环绕等关键几何行为。
"""
import math

import numpy as np
import pytest

from rc27_l2_orbit.circle_geometry import (arc_coverage_deg, angular_clusters,
                                          fit_fixed_radius, quaternion_to_matrix,
                                          transform_scan_points, visible_arc_deg)

RADIUS = 0.135          # 柱半径
RANGE = 0.585           # 仿真圆心距；实车首轮为 0.785m
GAP = math.radians(8.0)  # 分簇门限，与节点默认一致


def ring_points(center, count=54, span_deg=26.7, radius=RADIUS, facing_deg=-90.0):
    """在圆上采一段弧，模拟"从雷达能看到的柱面那半边"。

    关键：可见弧是**朝向雷达**的一侧（雷达在原点），弧中点离原点最近。
    拟合时"两个候选圆心取更远的那个"这条判据正是靠这个几何成立；
    把弧画到背对雷达的一侧会得到对称但错误的解，那不是算法的问题。
    """
    facing = math.radians(facing_deg)
    half = math.radians(span_deg) / 2.0
    angles = facing + np.linspace(-half, half, count)
    return np.column_stack((center[0] + radius * np.cos(angles),
                            center[1] + radius * np.sin(angles)))


@pytest.mark.parametrize("roll_deg,pitch_deg", [(0.0, 10.0), (0.0, -15.0),
                                                 (12.0, 0.0), (-10.0, 8.0)])
def test_tilted_scan_points_transform_back_to_horizontal_circle(roll_deg, pitch_deg):
    """已知斜装外参时，逐点变换后仍应恢复水平柱体圆心。"""
    truth = np.array([0.0, RANGE])

    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    # 合成 R = Ry(pitch) Rx(roll)，再提取四元数。
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    qx, qy, qz, qw = sr * cp, cr * sp, -sr * sp, cr * cp
    rotation = quaternion_to_matrix(qx, qy, qz, qw)

    # 在 sensor frame 中逐角度投射射线，与水平无限圆柱侧面求最近正交点。
    # 变换到水平系后，使用 LaserScan 每束量测的 3D 端点，再比较其水平投影。
    translation = np.array([0.0, 0.0, 1.2])
    center_3d = np.array([truth[0], truth[1], 1.2])
    angles = np.linspace(math.radians(76.65), math.radians(103.35), 721)
    directions_sensor = np.column_stack((np.cos(angles), np.sin(angles),
                                         np.zeros(angles.size)))
    directions_level = (rotation @ directions_sensor.T).T
    offset = translation - center_3d
    a = np.sum(directions_level[:, :2] ** 2, axis=1)
    b = 2.0 * np.sum(directions_level[:, :2] * offset[:2], axis=1)
    c = float(np.dot(offset[:2], offset[:2]) - RADIUS ** 2)
    discriminant = b * b - 4.0 * a * c
    hits = discriminant >= 0.0
    hit_angles = angles[hits]
    hit_directions_sensor = directions_sensor[hits]
    hit_directions_level = directions_level[hits]
    hit_b = b[hits]
    hit_a = a[hits]
    hit_disc = discriminant[hits]
    ranges = (-hit_b - np.sqrt(hit_disc)) / (2.0 * hit_a)
    directions_sensor = hit_directions_sensor
    directions_level = hit_directions_level
    assert ranges.size >= 25
    scan_points = ranges[:, None] * directions_sensor[:, :2]
    level_points = transform_scan_points(scan_points, translation, rotation)
    fit = fit_fixed_radius(level_points, RADIUS)
    assert fit is not None
    assert np.linalg.norm(fit - truth) < 1e-6

    # 变换后的点须确实落在水平圆柱截面上。
    assert np.max(np.abs(np.linalg.norm(level_points - truth, axis=1) - RADIUS)) < 1e-10


def test_quaternion_to_matrix_matches_roll_pitch_yaw_convention():
    """TF 的 x/y/z 轴旋转矩阵按 ROS 四元数右手系约定生成。"""
    roll, pitch, yaw = map(math.radians, (12.0, -9.0, 31.0))
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    rotation = quaternion_to_matrix(qx, qy, qz, qw)

    rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)],
                   [0, math.sin(roll), math.cos(roll)]])
    ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0],
                   [-math.sin(pitch), 0, math.cos(pitch)]])
    rz = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                   [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    assert np.allclose(rotation, rz @ ry @ rx, atol=1e-12)


def test_fit_recovers_center_on_short_arc():
    """只给 26.7 度的短弧，也要把圆心找回到毫米级。"""
    truth = np.array([0.0, RANGE])
    points = ring_points(truth)
    center = fit_fixed_radius(points, RADIUS)
    assert center is not None
    assert np.linalg.norm(center - truth) < 0.005


def test_fit_survives_noise():
    truth = np.array([0.0, RANGE])
    rng = np.random.default_rng(7)
    points = ring_points(truth) + rng.normal(0.0, 0.005, (54, 2))
    center = fit_fixed_radius(points, RADIUS)
    assert center is not None
    assert np.linalg.norm(center - truth) < 0.02


def test_arc_coverage_matches_visible_span():
    truth = np.array([0.0, RANGE])
    points = ring_points(truth, span_deg=26.7)
    # 弧长张角按"点相对圆心的角度"算，应接近采样跨度
    assert arc_coverage_deg(points, truth) == pytest.approx(26.7, abs=2.0)
    # Scan-bearing span around the sensor differs from arc coverage at the cylinder center.
    assert visible_arc_deg(points) == pytest.approx(7.86, abs=0.1)
    assert visible_arc_deg(points) != pytest.approx(26.7, abs=2.0)


def test_clusters_separate_pillar_from_clutter():
    """柱面一段 + 旁边一段杂物，最大簇必须是柱面。"""
    truth = np.array([0.0, RANGE])
    pillar = ring_points(truth)
    clutter = np.column_stack((np.full(20, -0.8), np.full(20, 0.6)))  # 角度上离柱面很远
    points = np.vstack((pillar, clutter))
    clusters = angular_clusters(points, GAP)
    assert len(clusters) == 2
    largest = clusters[0]
    assert largest.shape[0] == pillar.shape[0]
    center = fit_fixed_radius(largest, RADIUS)
    assert np.linalg.norm(center - truth) < 0.005


def test_clusters_keep_single_object_whole():
    """单纯一段弧不能被切碎。"""
    points = ring_points(np.array([0.0, RANGE]))
    clusters = angular_clusters(points, GAP)
    assert len(clusters) == 1
    assert clusters[0].shape[0] == points.shape[0]


def test_clusters_merge_across_pi_wrap():
    """跨越 ±180 度的一段连续弧，必须合并成一簇而不是被拆成两段。"""
    truth = np.array([0.0, 0.0])
    angles = np.linspace(math.pi - 0.2, math.pi + 0.2, 40)  # 横跨 wrap
    points = np.column_stack((RANGE + RADIUS * np.cos(angles),
                              RADIUS * np.sin(angles)))
    clusters = angular_clusters(points, GAP)
    assert len(clusters) == 1
    assert clusters[0].shape[0] == 40