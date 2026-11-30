"""四塔 scoped 门控的请求帧构造，不依赖 ROS，便于离线测。

协议来源：`car_nav2/tower_fence_guard_20261123/runtime_algorithm2/scoped_gate.py`。
门控只接受一条消息里的"速度 + 身份 + 序号 + 源戳"，并要求：

- `seq` 严格递增，`stamp_ns` 用**门控同一时钟**（ROS clock），新鲜度 200 ms；
- `session_id` 必须等于门控进程的 `--session-id`；
- 起轮那一帧必须是 `operator_action='start'`、`mode='ordinary'`、速度精确为零，
  且 `round_id` 比门控内部记录的大、`goal_id`/`segment_id` 为零；
- 起轮被受理后，后续帧的 `operator_action` 必须**保持不变**，变了直接判故障；
- `ordinary` 模式要求 `direction=0`、`yaw_error_rad=None`、`tf_yaw_error_rad=None`。

绕行只用 `ordinary` 与 `stop` 两种模式：不选塔，因此 `goal_id`/`segment_id` 恒为 0，
不会触碰转角看门狗（SpinGuard）那套分段几何证据。
"""

ACTION = "start"  # 起轮动作名；门控在受理后要求全程不变
MODE_ORDINARY = "ordinary"
MODE_STOP = "stop"
ZERO_VELOCITY = (0.0, 0.0, 0.0)


def clamp_velocity(velocity, max_linear_mps, max_angular_rps):
    """保方向地限幅：平移按合速缩放到上限，角速度直接截断。

    实车上门控自身的上限是 0.3 m/s / 2.0 rad/s（四塔 gate.yaml），比绕行需要的
    0.05 / 0.10 宽得多，所以这道钳位是本包在 scoped 路径上的唯一硬约束，不能省。
    """
    vx, vy, wz = velocity
    if max_linear_mps > 0.0:
        norm = (vx * vx + vy * vy) ** 0.5
        if norm > max_linear_mps:
            scale = max_linear_mps / norm
            vx, vy = vx * scale, vy * scale
    if max_angular_rps > 0.0:
        wz = max(-max_angular_rps, min(max_angular_rps, wz))
    return (vx, vy, wz)


class RequestStream:
    """一路 scoped 请求的序号与身份持有者。

    序号、轮次、人工事件在一次会话内只增不减；`round_id`/`operator_event` 用时间戳
    取值，保证同一个门控进程里第二次起轮也能满足"比上次大"。
    """

    def __init__(self, session_id, round_id, operator_event):
        if not isinstance(session_id, str) or not session_id.strip():
            raise ValueError("session_id 必须非空，且与门控 --session-id 一致")
        if not isinstance(round_id, int) or round_id <= 0:
            raise ValueError("round_id 必须为正整数")
        if not isinstance(operator_event, int) or operator_event <= 0:
            raise ValueError("operator_event 必须为正整数")
        self.session_id = session_id
        self.round_id = round_id
        self.operator_event = operator_event
        self._seq = 0

    @property
    def seq(self):
        """已发出的最后序号，供状态输出与排障使用。"""
        return self._seq

    def _frame(self, mode, velocity, now_ns):
        if not isinstance(now_ns, int) or now_ns <= 0:
            raise ValueError("now_ns 必须为门控同一时钟的正整数纳秒")
        self._seq += 1
        vx, vy, wz = velocity
        return {
            "session_id": self.session_id,
            "round_id": self.round_id,
            "goal_id": 0,          # 不选塔
            "segment_id": 0,       # 不分段
            "seq": self._seq,
            "stamp_ns": int(now_ns),
            "operator_event": self.operator_event,
            "operator_action": ACTION,
            "mode": mode,
            "direction": 0,        # ordinary/stop 都必须为 0
            "yaw_error_rad": None,  # 非转向模式不许带角误差
            "vx": float(vx),
            "vy": float(vy),
            "wz": float(wz),
            "return_event_ns": 0,  # 绕行不是返程
        }

    def start(self, now_ns):
        """起轮帧：零速度 + start 动作。门控只在"门控关闭且实测停稳"时受理。"""
        return self._frame(MODE_ORDINARY, ZERO_VELOCITY, now_ns)

    def ordinary(self, velocity, now_ns):
        if tuple(velocity) == ZERO_VELOCITY:
            # 零速度仍走 ordinary：轮次保持打开，暂停后可原地续跑，不必重新起轮。
            return self._frame(MODE_ORDINARY, ZERO_VELOCITY, now_ns)
        return self._frame(MODE_ORDINARY, velocity, now_ns)

    def stop(self, now_ns):
        """结束帧：门控收到后清空缓存目标并立即零输出。"""
        return self._frame(MODE_STOP, ZERO_VELOCITY, now_ns)