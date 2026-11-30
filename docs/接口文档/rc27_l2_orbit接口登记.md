# rc27_l2_orbit 接口登记（L2 中心圆柱识别与贴边绕行）

**登记时点声明（按 `README.md` §5「先登记再写代码」的要求，如实标注）**

本包的话题是**先写代码、后补登记**，违反了 §5 规定的顺序。补登记时按
[接口与数据规范](接口与数据规范.md) 第 1 节格式回填，字段名与语义以当前源码为准，
不追溯改写历史。后续该类接口一律先登记。按 R9/R10，状态分列如下：

| 阶段 | 状态 |
|---|---|
| 设计 | 2026-11-29 |
| 源码已实现 | `27rc_sim` 分支 `feat/l2-pillar-orbit`，提交 `02a85b0`（登记回填时的 head） |
| MIX 仿真已验 | 是。208 域 / 11642 端口，`l2_orbit.sdf`，RTF≈0.85，单圈 81.9s |
| 111 实车已验 | **否**。接口按实车对齐，未上过车 |
| scoped 门控对接待验 | 用 111 上真实的 `tower_motion_gate.py` 在隔离域（92）跑通：起轮→使能→转发→收尾→关闸，另验会话名写错与故障回路。仍属代码级验证，**不是实车** |

包与节点：

| 项 | 值 |
|---|---|
| 包 | `rc27_l2_orbit`（`27rc_sim` 仿真仓 + `27rc_ws_msg/car_nav2/src` 实车仓，同源） |
| 节点 | `rc27_l2_circle_detector`、`rc27_l2_orbit_controller`、`rc27_l2_scoped_adapter`（B 路径才用） |
| 仿真入口 | `ros2 launch rc27_l2_orbit l2_orbit.launch.py [sim_domain:=208] [use_rviz:=false]` |
| 实车入口 A | `ros2 launch rc27_l2_orbit l2_orbit_real.launch.py [use_rviz:=true]` |
| 实车入口 B | `ros2 launch rc27_l2_orbit l2_orbit_scoped.launch.py session_id:=<门控 --session-id>` |
| 配置 | 仿真 `config/orbit.yaml`；实车 `config/orbit_real.yaml`；B 路径 `config/scoped.yaml` |

---

## 1. 话题总表

| 话题 | 类型 | 方向 | 生产 | 消费 | frame / 时钟 | QoS |
|---|---|---|---|---|---|---|
| `/rc27/l2/cylinder_center` | `geometry_msgs/msg/PoseStamped` | 输出 | `rc27_l2_circle_detector` | `rc27_l2_orbit_controller`、可视化 | `odom`（可选 `map`；仿真 `field`）/ 源扫描戳 | RELIABLE, depth 5 |
| `/rc27/l2/cylinder_status` | `std_msgs/msg/String`（JSON） | 输出 | `rc27_l2_circle_detector` | 排障、监控 | 无 frame / 发布时刻 | RELIABLE, depth 5 |
| `/rc27/l2/cylinder_markers` | `visualization_msgs/msg/MarkerArray` | 输出 | `rc27_l2_circle_detector` | RViz | `odom`（可选 `map`；仿真 `field`） | RELIABLE, depth 5 |
| `/rc27/l2/orbit_state` | `std_msgs/msg/String`（JSON） | 输出 | `rc27_l2_orbit_controller` | 排障、监控、验收脚本 | 无 frame / 发布时刻 | RELIABLE, depth 5 |
| `/rc27/l2/orbit_markers` | `visualization_msgs/msg/MarkerArray` | 输出 | `rc27_l2_orbit_controller` | RViz | `odom`（可选 `map`；仿真 `field`） | RELIABLE, depth 5 |
| `/odin1/scan` | `sensor_msgs/msg/LaserScan` | **输入** | `pointcloud_to_laserscan` | `rc27_l2_circle_detector` | `base_link`（读 `header.frame_id`）/ 源戳 | BEST_EFFORT, depth 5 |
| `/car_nav2/cmd_vel` | `geometry_msgs/msg/Twist` | **输出** | `rc27_l2_orbit_controller` | `rc27_motion_gate`（A 路径）/ `rc27_l2_scoped_adapter`（B 路径） | 车身约定 `base_link` / 无戳 | RELIABLE, depth 5 |
| `/rc27/l2/scoped_state` | `std_msgs/msg/String`（JSON） | 输出 | `rc27_l2_scoped_adapter` | 排障、监控 | 无 frame / 发布时刻 | RELIABLE, depth 1, TRANSIENT_LOCAL |
| `/rc27/l1/scoped_motion_request` | `std_msgs/msg/String`（JSON） | **输出**（协议属门控） | `rc27_l2_scoped_adapter` | 四塔门控 `tower_motion_gate` | 无 frame；`stamp_ns` 用 ROS 时钟纳秒 | RELIABLE, depth 10 |
| `/rc27/l1/tower_gate_ack` | `std_msgs/msg/String`（JSON） | **输入**（消费他人） | 四塔门控 | `rc27_l2_scoped_adapter` | 无 frame / 门控时刻 | RELIABLE, depth 10 |
| `/rc27/l1/tower_spin_fault` | `std_msgs/msg/String` | **输入**（消费他人） | 四塔门控 | `rc27_l2_scoped_adapter` | 无 frame / 门控时刻 | RELIABLE, depth 10 |

> `/car_nav2/cmd_vel` 是**门控输入**，不是驱动入口。按 `AGENTS.md`「底盘功能节点接线规范」，
> 功能节点一律 `→ rc27_motion_gate → rc27_serial_driver`，驱动最终速度话题只由门控发布。
>
> B 路径下四塔门控**删掉了 Twist 订阅**，所以 `/car_nav2/cmd_vel` 只是观察/录包用；
> 有执行权的是 `/rc27/l1/scoped_motion_request`。该协议不属于本包，本包只是按它写帧。

---

## 2. 登记卡：`/rc27/l2/cylinder_center`

| 登记项 | 内容 |
|---|---|
| **用途与权限** | 观测。只读几何输出，不代表执行许可；消费者不得据此直接驱动底盘，须自行判定新鲜度与安全条件。 |
| **名称与类型** | `/rc27/l2/cylinder_center`；topic；`geometry_msgs/msg/PoseStamped`。节点 `rc27_l2_circle_detector`，无命名空间，参数可 remap。 |
| **字段** | `header.frame_id`：输出坐标系名（实车默认 `odom`，有定位时 `map`，仿真 `field`）。`header.stamp`：产生该结果的扫描源戳，非发布时刻。`pose.position.x/y`：柱轴心在该坐标系下的水平位置，单位 m。`pose.position.z`：**固定为 1.110 的可视化高度，不代表柱心真实高度**，消费方不得用于几何计算。`pose.orientation`：恒为单位四元数，不携带姿态信息。 |
| **空间与时间** | 右手系 X 前 Y 左 Z 上。原点为该坐标系原点；柱心由雷达点云经 TF 变到该系。时间用源扫描戳，与 `/odin1/scan` 头一致；仿真为 `/clock`。配对：消费方按 `header.stamp` 查 TF，配不上按各自超时处理（本包 0.2s）。 |
| **传输与重复** | 事件驱动：确认后每帧扫描都发（仿真 10 Hz）。`confirm_frames=5` 连续一致才首次发布；`CONFIRM_TOL_M=0.010` 内视为同一目标，超过则清空重确认。丢帧不影响语义，但消费方须用 `cylinder_status.age_s` 判断是否仍在测到。 |
| **执行与结果** | 无动作能力。有效范围：`RANGE_MIN_M=0.10`～`range_max_m`（仿真 1.50 / 实车 1.50）。柱面可见张角 `2·asin(0.135/d)`，d=0.585m 时为 26.7°。目标丢失超过 0.5s 后不再发布，最终进入 `LOST`。 |
| **复核依据** | 源定义 `rc27_l2_orbit/circle_detector.py`；配置见上表；`ros2 topic echo /rc27/l2/cylinder_center --once`；仿真真值柱心即 `field` 原点，可直接比误差。已验证环境见文首状态表。 |

## 3. 登记卡：`/rc27/l2/cylinder_status`

| 登记项 | 内容 |
|---|---|
| **用途与权限** | 观测/诊断。用于判断识别是否可用、质量如何；不构成运动许可。 |
| **名称与类型** | `/rc27/l2/cylinder_status`；topic；`std_msgs/msg/String`，内容为 JSON 文本（`ensure_ascii=False`）。 |
| **字段** | `state`：`SEARCHING`/`CANDIDATE`/`CONFIRMED`/`LOST` 四态。`radius_m`：已知柱半径（0.135，回填以便消费方自检）。`rms_m`：内点径向残差 RMS，m。`inliers`：内点数（仿真 0.585m 处上限约 54）。`arc_deg`：可见弧张角。`age_s`：距上次确认的秒数，从未确认时为 `null`。`scans`：累计扫描帧数。`center`：`[x, y]`，未确认时 `null`。`reject`：最近一次拒绝原因字符串，供排障。 |
| **空间与时间** | 无 frame（`center` 的坐标系同 `cylinder_center`）。时间为发布时刻，5 Hz（`STATUS_PERIOD_S=0.2`）。`age_s` 用节点时钟，仿真受 `/clock` 影响。 |
| **传输与重复** | 周期 5 Hz，与扫描无关；重复帧无副作用。迟加入者可在 0.2s 内取得完整状态。 |
| **执行与结果** | 无动作。`CONFIRMED` 且 `age_s` 小表示当前可用；`LOST` 表示曾确认但已超时。**`rms_m` 是拟合残差，不等于轴心的绝对定位精度**（R10）。 |
| **复核依据** | 同 `cylinder_center`；`ros2 topic echo /rc27/l2/cylinder_status --once`。仿真实测 `rms_m≈0.0037`、`inliers=54`、`arc_deg≈131`。 |

## 4. 登记卡：`/rc27/l2/orbit_state`

| 登记项 | 内容 |
|---|---|
| **用途与权限** | 观测/诊断。绕行进度与偏差，供验收与监控；不是执行许可，也不替代门控就绪。 |
| **名称与类型** | `/rc27/l2/orbit_state`；topic；`std_msgs/msg/String`，JSON 文本。节点 `rc27_l2_orbit_controller`。 |
| **字段** | `state`：`WAITING`/`ORBIT`/`PAUSED`/`DONE`/`FAULT`。`radius_des_m`：目标圆心距（0.585）。`radius_m`：当前实测圆心距，m，未进入绕行时为 `null`。`heading_err_deg`：车尾指向与径向的偏差，度。`laps`：已完成圈数（有符号累计角度绝对值 ÷ 2π）。`angle_deg`：累计转角度，度。`laps_target`：目标圈数。`omega_rps`：目标轨道角速度。`vmax_mps`/`wmax_rps`：当前生效的限速（供消费方核对授权包络）。`gate_ready`：门控是否放行（`require_gate_ready` 关闭时恒为 `true`）。`fault`：故障原因，空串表示无。 |
| **空间与时间** | 无 frame；`heading_err_deg` 与 `radius_m` 都在固定系下计算（实车默认 `odom`，仿真 `field`）。发布时刻，5 Hz（`STATE_PERIOD_S=0.2`）。 |
| **传输与重复** | 周期 5 Hz。**`PAUSED`/`DONE`/`FAULT` 期间本节点仍以 20Hz 向 `/car_nav2/cmd_vel` 发零 Twist**，作为显式停车意图，不依赖门控上游超时兜底。 |
| **执行与结果** | `FAULT` 条件：圆心距偏差 > `radius_fault_m` 或航向偏差 > `heading_fault_rad`，持续 `FAULT_HOLD_S=1.0` 秒。实车档取 `radius_fault_m=0.035`、`heading_fault_rad=0.0524`（3°），依据 `AGENTS.md` 第 114 行「向外偏角达到 3° 中止本轮」；仿真档仍为 0.05 / 10°，仅用于演示。`DONE` 表示 `laps ≥ laps_target`，随即停发非零速度。 |
| **复核依据** | 源定义 `rc27_l2_orbit/orbit_controller.py`；参数见两套 YAML；`ros2 topic echo /rc27/l2/orbit_state --once`。单圈耗时尚需独立复核：真值航向积分（窗口计时会因起点偏移给出假数）。 |

## 5. 登记卡：`/rc27/l2/scoped_state`

| 登记项 | 内容 |
|---|---|
| **用途与权限** | 观测/诊断。适配层的握手与转发状态，供排障与验收判断"为什么车不动"；不构成运动许可。 |
| **名称与类型** | `/rc27/l2/scoped_state`；topic；`std_msgs/msg/String`，JSON 文本。节点 `rc27_l2_scoped_adapter`。 |
| **字段** | `state`：`IDLE`/`CLOSING`/`WAIT_START`/`ENABLING`/`RUNNING`/`STOPPING`/`DISABLING`/`FINISHED`/`FAULT`。`reason`：当前状态的中文原因。`session_id`：门控会话名，必须与门控 `--session-id` 一致。`round_id`：本轮编号（unix 秒）。`seq`：已发出的最后请求序号。`frames`：累计发帧数。`orbit_state`：上游控制器状态（`WAITING/ORBIT/PAUSED/DONE/FAULT`）。`laps`：转发时的圈数。`cmd`：最近一次收到并钳位前的 `[vx, vy, wz]`。`gate_enabled_by_us`：门控的 `enabled` 是否由本节点打开（决定收尾时是否由本节点关闭）。 |
| **空间与时间** | 无 frame。发布时刻，20 Hz（`publish_period_sec=0.05`）；状态变化时立即额外发布一次。 |
| **传输与重复** | 周期 20 Hz，`TRANSIENT_LOCAL` 保留最近一条，迟加入者可立刻拿到当前状态。重复帧无副作用。 |
| **执行与结果** | 不直接产生速度。`RUNNING` 表示起轮已被门控受理且门控已使能；`WAIT_START` 持续超过 5 s 通常意味着 `session_id` 不匹配或门控未关闭/车未停稳；`FAULT` 为锁存态，需重启节点。 |
| **复核依据** | 源定义 `rc27_l2_orbit/scoped_adapter.py`；`ros2 topic echo /rc27/l2/scoped_state --once`；对照门控侧 `ros2 topic echo /rc27_motion_gate/state --once` 与 `/rc27/l1/tower_gate_ack`。已验证：正常起轮/收尾、会话名写错、故障回路三场景（隔离域 92）。 |

## 6. 输入依赖

| 依赖 | 说明 |
|---|---|
| `/odin1/scan` | 实车为 3D 点云切片（`pointcloud_to_laserscan`，`target_frame: base_link`，`min_height 0.0`／`max_height 1.5`，`angle_increment 0.0043`，`range_min 0.2`，`range_max 15`）。**该带会投影 0–1.5m 内所有物体**，识别侧按角度分簇剔除杂物。仿真为 `ray` 传感器 360°/720 线/10Hz。消费者 QoS 为 BEST_EFFORT，兼容 RELIABLE/BEST_EFFORT 两种发布方。 |
| `/rc27/l2/scan` | **可选，本包自己发布**：`start_slicer:=true` 时另起一个 `pointcloud_to_laserscan`（读 `/odin1/cloud_raw`，`target_frame: base_link`，高度带由 `slice_min_height`/`slice_max_height` 传入，相对 `base_link` 须上车标定，`range_max 3.0`）。**共享的切片配置一字不改**，不影响导航。 |
| `/rc27_serial_driver/control_ready` | **输入，消费他人接口**（`std_msgs/msg/Bool`）：驱动回传就绪心跳，与门控同一路、同一判据（值为真且未超时 0.5s）。`require_gate_ready:=true` 时未就绪不进 `ORBIT`，运行中失就绪转 `PAUSED` 并发零速。不新增、不改动该接口。 |
| TF `目标系 → base_link` | 消费 `cylinder_center` 与计算半径都依赖；超时 0.2s。**实车默认 `odom`**：`map` 只在导航栈运行时存在，Odin 驱动恒定发 `odom->base_link`。仿真用 `field`。odom 累积漂移会被直接算成半径误差。 |
| `/car_nav2/cmd_vel` | 输出到门控输入（A 路径）。门控限速 0.10 m/s / 0.25 rad/s，比本包 0.0468 / 0.08 更宽，故本包限速是实际约束。 |
| `/rc27/l1/tower_gate_ack` | **输入，消费他人接口**（B 路径）：起轮受理回执。只接受 `session_id`/`round_id`/`operator_event` 三项与本轮完全一致、且 `state=start_accepted`、`goal_id=segment_id=0` 的记录，其余一律忽略。 |
| `/rc27/l1/tower_spin_fault` | **输入，消费他人接口**（B 路径）：门控故障回路。收到任意内容即转 `FAULT`、发 stop 帧并关闭由本包打开的门控。 |
| `/rc27_motion_gate/set_parameters` | **服务，消费他人接口**（B 路径）：`auto_arm:=true` 时用于开关门控 `enabled`。**注意四塔 `gate.yaml` 的限速是 0.30 m/s / 2.00 rad/s，比本包宽 6 倍**，此时唯一的速度包络是本包 `scoped_adapter` 的 `clamp_velocity`。 |
| `/rc27/l1/scoped_motion_request` | **输出，但协议属门控**（B 路径）：帧字段与约束见「转接文档」五之二；写错任一硬约束都会静默不动。 |
| `/clock` | 仿真必需。gzserver 未加载 `libgazebo_ros_init.so` 时无 `/clock`，`use_sim_time` 下的定时器不触发，表现为"节点活着但不发消息"。 |

## 7. 与统一入口的关系

本包是**统一入口之后的一环**，不自建控制链：

- 实车须先由 `car_nav2` 的 `rc27_robot_bringup/control.launch.py`（或 `navigation.launch.py`，完整导航用 `run_navigation.sh`）拉起门控与驱动，再启动本包；
- 本包只发布 `/car_nav2/cmd_vel`，**不发布驱动最终话题**，也不启动门控、驱动、雷达；
- 与导航不得同时持有门控输入：`l2_orbit_real.launch.py` 是独立入口，**不能与 `run_navigation.sh` 并行**，否则两条链抢同一个门控输入。互斥由操作者按本轮授权保证。
- 停车形态：`PAUSED`/`DONE`/`FAULT` 期间本包仍以 20 Hz 发零 Twist，是显式停车意图；门控上游超时（0.2s）只作兜底。
- **B 路径（scoped）的自负其责项**：四塔门控把限速放宽到 0.30 m/s / 2.00 rad/s 且删掉 Twist 订阅，速度包络、起轮顺序、会话名匹配三件事全部由 `scoped_adapter` 自己保证。它会在起轮受理后调 `/rc27_motion_gate/set_parameters` 打开门控（与 `real_route.py` 同一做法），收尾或故障时再关回去；若不允许程序开门控，用 `auto_arm:=false` 改为人工 `ros2 param set /rc27_motion_gate enabled true`。

## 8. 复核命令

```bash
# 实车顺序：先统一入口，再本包
ros2 launch rc27_robot_bringup control.launch.py          # 门控 + 驱动
ros2 launch rc27_l2_orbit l2_orbit_real.launch.py         # 识别 + 绕行（fixed_frame 默认 odom）
# 可选：自带窄带切片（高度带须上车标定）
ros2 launch rc27_l2_orbit l2_orbit_real.launch.py start_slicer:=true slice_min_height:=0.4 slice_max_height:=0.6

# 前置条件自查：这两个必须先成立
ros2 topic echo /rc27_serial_driver/control_ready --once   # 应为 true
ros2 topic hz /odin1/scan                                   # 应有稳定帧率

# 状态与识别
ros2 topic echo /rc27/l2/cylinder_status --once             # state/inliers/rms_m/center
ros2 topic echo /rc27/l2/orbit_state --once                 # state/gate_ready/laps/fault

# 离线几何测试（不需要 ROS 图）
cd src/rc27_l2_orbit && python3 -m pytest test/test_geometry.py -q
# 限速自查：指令与真值两路峰值都要在 vmax_mps/wmax_rps 内
```

B 路径（走四塔门控）的复核命令：

```bash
ros2 launch rc27_l2_orbit l2_orbit_scoped.launch.py session_id:=<与门控一致>

ros2 topic echo /rc27/l2/scoped_state --once        # 适配层状态：RUNNING 才算真的在转发
ros2 topic echo /rc27_motion_gate/state --once      # 门控侧：forwarding 才算真的在输出
ros2 topic echo /rc27/l1/tower_gate_ack --once      # 起轮受理回执（一次性）
ros2 param get /rc27_motion_gate enabled            # 收尾后应为 false

# 离线协议测试（12 项，不需要 ROS 图）
cd src/rc27_l2_orbit && python3 -m pytest test/test_scoped_protocol.py -q
```

**变更记录**

| 日期 | 变更 | 验证 |
|---|---|---|
| 2026-11-29 | 首次登记（补登，代码先行）：5 个输出、2 个输入依赖、TF 与时钟依赖 | MIX 仿真已验；111 实车未验 |
| 2026-11-29 | 按 `robot/use` 实车代码对齐：固定系默认 `map`→`odom`；新增 `/rc27/l2/scan`（可选自带切片）与 `control_ready` 输入；`orbit_state` 增 `gate_ready` 字段 | 合成实车参数链路柱心误差 0.0 mm、门控互锁双向验证；111 实车仍未验 |
| 2026-11-30 | 新增 B 路径（scoped 四塔门控）：`rc27_l2_scoped_adapter` 节点、`/rc27/l2/scoped_state`、`l2_orbit_scoped.launch.py`、`config/scoped.yaml`；消费 `/rc27/l1/tower_gate_ack`、`/rc27/l1/tower_spin_fault` 与 `/rc27_motion_gate/set_parameters`；登记卡新增第 5 节 | 111 隔离域 92 + 真实 `tower_motion_gate.py`：起轮/转发（vy 0.0468、wz 0.08）/收尾/关闸、会话名写错 fail-safe、故障回路三场景通过；离线协议测试 12 项通过 |