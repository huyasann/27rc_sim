# L2 上车前检查单（软件部分）

硬件没到位时，下面这些都能先在电脑上做完；它们覆盖的是"代码/接线/参数"层面的错误，
不覆盖雷达外参、轮速死区、真实底盘跟随——那几项必须在车上量。

## 1. 离线测试

```bash
cd ~/rc27_team/members/02/submit/27rc_sim
bash src/rc27_l2_orbit/test/tools/run_tests.sh
```

期望 `40 passed`（111 上是 `47 passed`，多出的是 scoped 相关用例），且**不允许有 skipped**。
脚本会在 rclpy 不可用时直接失败——`importorskip` 曾把整个控制器测试文件静默跳过。

## 2. 软件闭环（真实 launch + 真实 YAML + 替身传感器）

```bash
ROS_DOMAIN_ID=230 ROS_LOCALHOST_ONLY=1 \
  bash src/rc27_l2_orbit/test/tools/soft_rig_check.sh 0.90 40 340
```

替身节点 `virtual_rig` 顶替三样东西：`/odin1/scan`、`odom->base_link`、门控心跳
`/rc27_serial_driver/control_ready`。识别与控制器走的是 `l2_orbit_launch` 实车入口，
所以话题名、QoS、参数名、TF 链、门控时序都会真实经过一遍。它会消费 `/car_nav2/cmd_vel`
并按指令积分位姿，**不会**驱动任何真实硬件。

期望输出结尾 `FINAL laps≈1.0000 radius≈0.785 herr≈0 fault=`，脚本退出码 0。
`herr` 稳态应接近 0；若长期停在 1° 以上，先怀疑替身或 TF 时延，而不是控制律。

退出码含义：0 通过；1 指标不合格；3 FAULT；4 超时未完成；5 完全没收到状态
（话题/TF/门控没接上，最常见是门控心跳缺失或 `fixed_frame` 不对）。

可换起点验证分支：

```bash
# 偏近起步：应向外走，不做 180° 调头
bash src/rc27_l2_orbit/test/tools/soft_rig_check.sh 0.72 0 340

# 低于硬限位：应立刻 FAULT、零速、不动
bash src/rc27_l2_orbit/test/tools/soft_rig_check.sh 0.62 0 60
```

## 3. 静止感知（上车第一天就能做，不需要运动）

```bash
ros2 launch rc27_l2_orbit l2_orbit_real.launch.py perception_only:=true use_rviz:=true
```

看三件事：

- `/rc27/l2/cylinder_center` 是否稳定，`center_wander_mm` 应远小于 25 mm；
- `/rc27/l2/cylinder_status` 的 `inliers`、`rms_m`、`arc_deg`、`scan_span_deg` 是否落在
  `arc_deg` 明显大于 `scan_span_deg`（圆心弧角 vs 传感器视场，别混用）；
- 移动柱子或挪车后，重新确认时间是否在 `confirm_frames`（5 帧）量级。

## 4. 硬件到位后必须量的四件事

| 项 | 怎么量 | 判据 |
|---|---|---|
| 低速死区 | 架空，逐步下发 0.005/0.01/0.02/0.025 m/s 与 0.01/0.02/0.03/0.04 rad/s | 0.0236 m/s 与 0.03 rad/s 必须真能动；若最小可动速度 > 0.0067 m/s，`stall_timeout 3s / 20mm` 会误停 |
| 底盘尺寸 | 卷尺量含保险杠的长宽 | 半深 0.35 m、角半径 0.495 m 是 0.30 m 间隙与 0.66 m 硬限位的前提 |
| 窄带切片高度 | 柱前静止，扫 `slice_min_height` 0.80~1.20、`slice_max_height` 1.30~1.70 | 切片后 `inliers` 稳定、`arc_deg` 接近理想值的 60~90% |
| 门控心跳 | 起 control.launch.py 后 `ros2 topic echo /rc27_serial_driver/control_ready` | 有 Bool 且为 true；缺失时控制器会一直 `WAITING: GATE_NOT_READY` |

量完把结果写回 `config/orbit_real.yaml` 的注释里，别只留在聊天记录。
