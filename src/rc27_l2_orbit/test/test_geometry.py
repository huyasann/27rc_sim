"""几何纯函数的离线测试：不需要 ROS、不需要仿真，直接跑。

覆盖两处最容易悄悄回退的地方：
1. 分簇——实车点云切片有杂物时，必须能把柱面单独切出来；
2. 固定半径拟合——贴着柱面时可见弧很短，拟合不能发散。
"""
import math

import numpy as np
import pytest

from rc27_l2_orbit.circle_detector import arc_coverage_deg, angular_clusters, fit_fixed_radius

RADIUS = 0.135          # 柱半径
RANGE = 0.585           # 圆心距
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