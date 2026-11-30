"""scoped 协议帧的离线测试：不需要 ROS 图，也不碰任何设备。

覆盖的是最容易在上线时"静默卡死"的几处：
序号/源戳单调、起轮帧必须零速、identity 恒为零、钳位不放大、
以及 `ordinary`/`stop` 两种模式不允许带角误差或方向。
"""
import json
import unittest

from rc27_l2_orbit.scoped_protocol import ACTION, RequestStream, clamp_velocity

COUNTERS = ("round_id", "goal_id", "segment_id", "seq", "stamp_ns", "operator_event")


class RequestStreamTest(unittest.TestCase):
    def setUp(self):
        self.stream = RequestStream("l2_orbit", 1_700_000_000, 1_700_000_001)

    def _frame(self, frame):
        # 直接走 JSON 往返，确保类型到了对端仍是 int/float/None，而不是 numpy 类型
        return json.loads(json.dumps(frame))

    def test_seq_and_stamp_strictly_increase(self):
        frames = [self._frame(self.stream.start(1_000_000_000)),
                  self._frame(self.stream.ordinary((0.01, 0.04, 0.08), 1_050_000_000)),
                  self._frame(self.stream.stop(1_100_000_000))]
        self.assertEqual([f["seq"] for f in frames], [1, 2, 3])
        self.assertEqual([f["stamp_ns"] for f in frames], [1_000_000_000, 1_050_000_000, 1_100_000_000])
        for frame in frames:
            for key in COUNTERS:
                self.assertIs(type(frame[key]), int, key)

    def test_start_frame_is_exact_zero_and_ordinary(self):
        frame = self._frame(self.stream.start(1_000_000_000))
        self.assertEqual(frame["mode"], "ordinary")
        self.assertEqual(frame["operator_action"], ACTION)
        self.assertEqual((frame["vx"], frame["vy"], frame["wz"]), (0.0, 0.0, 0.0))
        self.assertEqual(frame["direction"], 0)
        self.assertIsNone(frame["yaw_error_rad"])
        self.assertEqual((frame["goal_id"], frame["segment_id"]), (0, 0))

    def test_identity_never_moves(self):
        self.stream.start(1_000_000_000)
        for index in range(20):
            frame = self._frame(self.stream.ordinary((0.0, 0.0468, 0.08), 1_000_000_000 + index * 50_000_000))
            self.assertEqual(frame["round_id"], 1_700_000_000)
            self.assertEqual(frame["operator_event"], 1_700_000_001)
            self.assertEqual((frame["goal_id"], frame["segment_id"]), (0, 0))
            self.assertEqual(frame["operator_action"], ACTION)

    def test_zero_velocity_stays_ordinary(self):
        # 暂停时应保持轮次打开，不能偷偷换成 stop（那会结束本轮，无法原地续跑）
        frame = self._frame(self.stream.ordinary((0.0, 0.0, 0.0), 1_000_000_000))
        self.assertEqual(frame["mode"], "ordinary")

    def test_stop_frame_carries_no_velocity(self):
        frame = self._frame(self.stream.stop(1_000_000_000))
        self.assertEqual(frame["mode"], "stop")
        self.assertEqual((frame["vx"], frame["vy"], frame["wz"]), (0.0, 0.0, 0.0))

    def test_rejects_empty_session(self):
        with self.assertRaises(ValueError):
            RequestStream("  ", 1, 1)

    def test_rejects_non_positive_counters(self):
        with self.assertRaises(ValueError):
            RequestStream("s", 0, 1)
        with self.assertRaises(ValueError):
            RequestStream("s", 1, 0)

    def test_rejects_non_integer_stamp(self):
        with self.assertRaises(ValueError):
            self.stream.start(1.5)


class ClampTest(unittest.TestCase):
    def test_keeps_direction_when_clamping_translation(self):
        vx, vy, wz = clamp_velocity((0.03, 0.04, 0.0), 0.05, 0.10)  # 合速正好 0.05，不该缩放
        self.assertAlmostEqual(vx, 0.03)
        self.assertAlmostEqual(vy, 0.04)

    def test_scales_oversized_translation(self):
        vx, vy, _ = clamp_velocity((0.06, 0.08, 0.0), 0.05, 0.10)  # 合速 0.1 -> 0.05
        self.assertAlmostEqual((vx * vx + vy * vy) ** 0.5, 0.05)
        self.assertAlmostEqual(vx / vy, 0.06 / 0.08)  # 方向不变

    def test_clamps_angular_symmetrically(self):
        self.assertAlmostEqual(clamp_velocity((0, 0, 0.5), 0.05, 0.10)[2], 0.10)
        self.assertAlmostEqual(clamp_velocity((0, 0, -0.5), 0.05, 0.10)[2], -0.10)

    def test_zero_limit_disables_that_axis(self):
        self.assertEqual(clamp_velocity((0.2, 0.0, 0.3), 0.0, 0.0)[0], 0.2)
        self.assertEqual(clamp_velocity((0.2, 0.0, 0.3), 0.0, 0.0)[2], 0.3)


if __name__ == "__main__":
    unittest.main()