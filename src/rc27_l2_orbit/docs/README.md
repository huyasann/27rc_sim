# rc27_l2_orbit — L2 中心圆柱识别与贴边绕行

在仿真中给小车底盘加一台水平二维雷达，用它识别 L2 台面中心的圆柱（⌀270mm），
然后让小车以该圆柱为圆心、车尾始终朝向圆柱做贴边绕行。

## 一、这个包做了什么

| 环节 | 实现 |
|---|---|
| 二维雷达 | 世界文件里在 `base_link` 上加 `lidar_2d` 连杆与 `ray` 传感器，360°/720 线/10 Hz |
| 圆柱识别 | `circle_detector`：先按角度分簇剔除杂物，再用已知半径 0.135m 的点对交点中位数法求轴心，连续 5 帧一致才确认 |
| 绕行控制 | `orbit_controller`：机身恒速"横移+自转"产生精确圆轨迹，叠加半径与航向修正 |
| 场景 | `rc27_mix_sim/worlds/l2_orbit.sdf`：车直接出生在 L2 台面，不动共用世界 |
| 离线测试 | `test/test_geometry.py`：6 个纯 numpy 用例，覆盖分簇与短弧拟合；`test/test_control_smoke.py`：14 个用例用假时钟/假 TF 把 `_control` 空跑整圈，覆盖正常收敛、四条中止路径，以及时钟抖动/回退、柱心中断、NaN 柱心这些时间与数值鲁棒性；`test/test_scoped_protocol.py`：12 个协议用例；`test/test_scoped_adapter.py`：7 个状态迁移用例。`python3 -m pytest test/ -q` 共 39 个。 |

> **接手/上车先读 [`转接文档.md`](转接文档.md)**：里面有设计决策的理由、实车与仿真的差异、
> 上车步骤和踩过的坑。本文件偏"这个包有什么"，转接文档偏"为什么这么做、接手怎么办"。

### 识别为什么要先分簇

实车的扫描是 3D 点云切片，会把机械臂、队友车、墙一起拍平在同一高度带上。若直接对全部点
做点对拟合，"点最多的那堆东西"会把圆心带走。所以先按扫描角度把点切成若干簇（默认 8° 空档），
再按点数从多到少逐簇尝试拟合，最多试 3 簇，第一簇通过判据即采用。仿真里只有柱面一簇，
这一步不改变结果；它只为实车的杂物场景准备。

### 为什么绕行指令是一个常量

车尾朝向圆柱时，车的朝向就等于"从圆心指向车的方向"。此时沿圆绕行在**机身坐标系**
里就是恒定的一组速度：

```
linear.y  = R · ω     # 向机身左侧横移（全向底盘）
angular.z = ω         # 与轨道角速度同步自转
```

这组常量喂进去，得到的轨迹半径严格不变、车尾严格对准轴心，不是近似。控制器只在这
之上叠加两项修正，用来消除起步偏差与仿真漂移。

## 二、启动

```bash
cd <27rc_sim 工作区>
source /opt/ros/humble/setup.bash
source install/local_setup.bash

# 默认 208 域、11642 端口，可与 206/207 上的场景并存
ros2 launch rc27_l2_orbit l2_orbit.launch.py

# 换域（端口自动顺延：端口 = 11640 + 域 - 206）
ros2 launch rc27_l2_orbit l2_orbit.launch.py sim_domain:=209
```

**必须有图形桌面**：本入口由带 `DISPLAY` 的标准用户启动，不接受远程无头运行。

## 三、话题

| 方向 | 话题 | 类型 |
|---|---|---|
| 出 | `/sep_sim/scan2d` | `sensor_msgs/LaserScan`（frame `sim_lidar_2d`） |
| 出 | `/rc27/l2/cylinder_center` | `geometry_msgs/PoseStamped`（frame `field`） |
| 出 | `/rc27/l2/cylinder_status` | `std_msgs/String`，JSON |
| 出 | `/rc27/l2/cylinder_markers` | `visualization_msgs/MarkerArray` |
| 出 | `/rc27/l2/orbit_state` | `std_msgs/String`，JSON |
| 出 | `/rc27/l2/orbit_markers` | `visualization_msgs/MarkerArray` |
| 入 | `/sep_sim/executed_cmd_vel` | `geometry_msgs/Twist` |

状态 JSON 字段：`state`（`SEARCHING/CANDIDATE/CONFIRMED/LOST`、`WAITING/ORBIT/PAUSED/DONE/FAULT`）、
`rms_m`、`inliers`、`arc_deg`、`radius_m`、`heading_err_deg`、`laps`、`angle_deg`、`fault`。

### 走四塔门控时多出来的话题（`l2_orbit_scoped.launch.py`）

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 出 | `/rc27/l1/scoped_motion_request` | `std_msgs/String`，JSON | **真正有执行权的速度入口**（门控只认这个） |
| 出 | `/rc27/l2/scoped_state` | `std_msgs/String`，JSON | 适配层状态：`state`/`reason`/`seq`/`frames`/`gate_enabled_by_us` |
| 入 | `/rc27/l1/tower_gate_ack` | `std_msgs/String` | 起轮受理回执，是"能不能动"的唯一凭据 |
| 入 | `/rc27/l1/tower_spin_fault` | `std_msgs/String` | 门控故障，收到即 `FAULT` 并关闸 |
| 服务 | `/rc27_motion_gate/set_parameters` | `rcl_interfaces/SetParameters` | 开关门控 `enabled`（`auto_arm:=true` 时才用） |

这四个话题都不是本包拥有的：它们属于四塔门控，本包只是**消费方**。
`/rc27/l2/scoped_state` 才是本包新出的接口，已登记在 `docs/接口文档/`。

## 四、参数（`config/orbit.yaml`）

| 参数 | 默认 | 含义 |
|---|---|---|
| `orbit_radius_m` | 0.585 | 圆心距 = 0.135 柱半径 + 0.10 间隙 + 0.35 车半深（底盘 0.70×0.70） |
| `orbit_omega_rps` | 仿真 0.08 / 实车首轮 0.03 | 实车首轮低速约 1.76 cm/s；全圈约 210 s（提速见上方三值联动表） |
| `max_linear_mps` | 仿真 0.05 / 实车首轮 0.025 | 平移合速度上限 |
| `max_angular_rps` | 仿真 0.10 / 实车首轮 0.04 | 角速度上限，含航向补偿 |
| `k_radius` | 1.20 | 半径误差 → 径向修正（mm/s per mm），实车大概率要重调 |
| `k_heading` | 1.50 | 航向误差 → 自转修正（rad/s per rad），同上 |
| `target_laps` | 1.0 | 绕行圈数，到点自停 |
| `cylinder_radius_m` | 0.135 | 拟合用的已知半径 |
| `radius_fault_m` | 0.025 | 半径偏差持续 1 s 超过此值即 `FAULT`；实车档 25 mm，仿真档同值（见下） |
| `radius_warn_m` | 0.015 | 单边趋势告警带：偏差同向持续 1.5 s 超过此值，日志 `WARN` 一次（不停车） |
| `slip_ratio_min` | 0.40 | 打滑判据：4 s 内雷达实测角推进不足指令积分的 40% 就中止 |
| `heading_fault_rad` | 0.175 / **0.0524** | 航向偏差门限：仿真 10°，**实车 3°**；持续 1 s 才判故障 |
| `require_gate_ready` | `false` / **`true`** | 是否要求驱动回传就绪心跳；仿真无此话题故关闭 |
| `gate_ready_topic` | — / `/rc27_serial_driver/control_ready` | 与门控订阅同一路心跳，判据一致 |
| `platform_limit_m` | 1.40 / **0.0** | 台面越界检查。只在固定系原点=场地中心时有意义；`odom` 系下必须关（否则按上电位置误判） |

> **实车档的中止门限来自授权，不是性能参数。** `27rc_ws_msg/AGENTS.md` 第 114 行对平移航向
> 补偿类混合运动写明「实际或预测向外偏角达到 3° 中止本轮」，故 `orbit_real.yaml` 取
> `heading_fault_rad=0.0524`（3°）。半径侧按同一句话的位置口径换算约 31 mm，实车取
> **25 mm**：低速横向运动下摩擦、打滑都会让圆心距偏，宁可早 10 mm 停——一次误停只是重跑，
> 撞柱子是整轮报废。仿真档同值，便于用同一套用例回归。
> 频繁 `FAULT` 应先查定位、切片与增益，**不得直接调大门限**。

### 速度怎么调

仿真默认走**授权档**：`ω = 0.08 rad/s`、`R·ω = 0.0468 m/s`。
实车首轮配置另降为 `ω = 0.03 rad/s`、线速约 `0.0176 m/s`，并将平移合速限幅设为
`0.025 m/s`、合成角速度限幅设为 `0.04 rad/s`。此低速配置供首轮受控调试，
不代表已完成实车防撞或运动验证。

需要更快时，**三个值必须一起改**，只改 `orbit_omega_rps` 会被合速度限幅静默拉回：

| 档位 | `orbit_omega_rps` | `max_linear_mps` | `max_angular_rps` | `R·ω` | 单圈 |
|---|---|---|---|---|---|
| 实车首轮低速 | 0.03 | 0.025 | 0.04 | 0.0176 m/s | 约 210 s |
| 仿真授权档 | 0.08 | 0.05 | 0.10 | 0.0468 m/s | 78 s |
| 两倍档（已验证，需授权） | 0.16 | 0.10 | 0.20 | 0.0936 m/s | 39 s |

> 两倍档实测单圈 40.8 s（真值航向积分复核）、半径偏差 3.5 mm、航向 0.52°，
> 轨迹精度与授权档同级，所以"翻倍会不会贴不住"这个担心可以排除。
> 唯一的问题是 `0.0936 m/s / 0.16 rad/s` **超出上述授权包络**，且文档写明
> 「不得额外提高上限」，因此默认不采用：**上车前不要把它带进实车档**，
> 确有需要须先取得授权。

### 限速与底盘约束对齐

数值对齐 `27rc_ws_msg/AGENTS.md` 中底盘混运动（`heading_hold`）的同一套限速：
**平移合速度 ≤ 0.05 m/s、角速度 ≤ 0.10 rad/s、角加速度 ≤ 0.50 rad/s²**。

| 项 | 上限 | 本包取值 | 说明 |
|---|---|---|---|
| 平移合速度 | 0.05 m/s | 实车首轮限幅 **0.025 m/s**；仿真档 **0.0468 m/s** | `R·ω`，按向量长度限幅，不逐轴限幅 |
| 角速度 | 0.10 rad/s | 实车首轮限幅 **0.04 rad/s**；仿真档基础值 **0.08 rad/s**、总限幅 0.10 | 实车首轮留更大余量 |
| 角加速度 | 0.50 rad/s² | 仿真基础爬升 **0.04 rad/s²** | `0.08 / 2.0 s`；实车实际斜率还受门控配置影响 |

> 底盘放大到 0.70 m 后绑定约束从角速度换成了合速度：`R·ω ≤ 0.05` 给出
> `ω ≤ 0.0855 rad/s`，取 0.08 同时保住角速度余量与合速余量。
>
> 基础角速度不贴上限：贴住时航向修正只剩"减速"单向权限，一旦出现系统性滞后
> 就没有纠回手段。实测贴 0.10 上限时航向误差涨到 1.12°，留余量后回落到 0.57°。
>
> 本包是**仿真入口**，出口 `/sep_sim/executed_cmd_vel` 不经过 `rc27_motion_gate`。
> 对齐的是数值包络，不是门控本身；搬到实车必须改走门控。

> 本包默认出口**是门控输入** `/car_nav2/cmd_vel`，不是驱动入口。仿真入口把出口覆盖成
> `/sep_sim/executed_cmd_vel` 以直通底盘；实车入口走门控。

## 五、上真车（移植清单）

三个接口名字是仿真与实车的**唯一差别**，代码里没有任何 `if 仿真` 分支：

| 项 | 仿真（`l2_orbit.launch.py`） | 实车（`l2_orbit_real.launch.py`） |
|---|---|---|
| `scan_topic` | `/sep_sim/scan2d`（SDF 里的 ray 传感器） | `/odin1/scan`（`pointcloud_to_laserscan` 切片） |
| `cmd_topic` | `/sep_sim/executed_cmd_vel`（直通底盘） | `/car_nav2/cmd_vel`（**门控输入**） |
| `fixed_frame` | `field` | `odom`（有定位时可 `map`） |
| `require_gate_ready` | `false` | `true` |
| `use_sim_time` | `true` | `false` |

实车还有第三个入口 `l2_orbit_scoped.launch.py`：前置接口与上表相同，
只多一个 `session_id`（必须等于四塔门控的 `--session-id`），速度改走 scoped 请求流。
该 scoped 入口当前没有 perception-only 参数；静止检查请使用 `l2_orbit_real.launch.py perception_only:=true`。

节点默认值取的是**实车**那一列，所以直接在车上 `ros2 run` 或走实车 launch 就是对的；
仿真必须由 launch 覆盖。已按实车切片参数（0.0043 增量、108 内点）造数据加 `odom->base_link`
TF 验证过这条路径：柱心误差 0.0 mm，`CONFIRMED` 稳定。

### 实车必须自己确认的 7 件事

1. **切片高度**。现有 `/odin1/scan` 的 `min_height:0.0 / max_height:1.5` 是相对 `base_link`
   的高带投影，会把该高度带里**所有**东西都拍平（机械臂、队友车、墙）。静止检查可先直接观察；需要更干净的点云时再用
   `start_slicer:=true` 让本包自带一路窄带切片（发 `/rc27/l2/scan`，**不改共享配置**），
   高度带用 `slice_min_height` / `slice_max_height` 传，必须上车标定。
2. **`odom` 系漂移**。默认用 `odom` 是为了"不开导航也能跑"。注意这里容易想错：半径是
   **传感器系的量**（柱心与车位走同一次 TF 变换，尺度误差会抵消），慢漂不会直接变成半径误差；
   真正会被漂移吃坏的是"柱心在 odom 里应该不动"这条不变量——所以状态里给了
   `center_wander_mm`，漂到 30 mm 就 `WARN` 一次，提示别的模块不要再信这段里程计。
   已有 `map` 定位时用 `fixed_frame:=map` 覆盖。
3. **没有独立防撞层**。控制器会在门控未就绪、TF/柱心丢失、半径/航向故障或底盘不跟随时发零 Twist；但它不检测车、人或新障碍物。柱心超时容许短时间沿用旧估计，零 Twist 的实际停车距离由门控和底盘决定。因此这些保护不能代替实体急停、清空运动区或独立避障。
4. **柱面能否被扫到**。实车扫描是点云切片，柱面只有 26.7° 张角、几十个点，
   且 `range_min=0.2`、`range_max=15`，与仿真 720 线不同 —— 首次上车先看 `inliers`
   与 `rms_m` 是否落在合理区间（本文档第六节给了仿真基准值）。
5. **门控行为**。速度持续 20 Hz 发布，不会触发门控 0.2 s 上游超时；门控自身上限
   0.10 m/s / 0.25 rad/s 比本包实车首轮低速上限 0.025 / 0.04 更宽，所以本包的限速才是实际约束。
   不绕行时持续发零速心跳，停车是显式意图而不是靠断流兜底。
   **驱动未就绪时门控静默补零**，所以实车档开了 `require_gate_ready:=true`：心跳不来
   就停在 `WAITING` 并打 `GATE_NOT_READY`，不会假装在绕行。先确认
   `/rc27_serial_driver/control_ready` 在发 `true`。
6. **RViz 固定系**：`rviz/l2_orbit.rviz` 写的是 `field`（仿真）。实车看不到 `field`，
   `use_rviz:=true` 时请把 Fixed Frame 改成 `odom`（或 `map`），否则界面报
   `Fixed Frame [field] does not exist`。
7. **打滑盲区**。`stall_timeout_s` 那条看门狗比的是 odom 位移，**轮子转、车没走时它看不见**。
   所以另加了传感器侧判据：4 s 内雷达实测的绕行角推进不足指令积分的 40% 就 `FAULT`
   （`slip_ratio_min`）。首次上车请让车在真实地面上跑一圈，确认 `orbit_state.slip_ratio`
   稳定在 0.9 以上、且没有 `雷达显示未在绕行` 的中止。
   状态里另有三项**纯观测**（不参与停车）：`radar_speed_mps`、`radial_speed_mps`、逐拍的
   `slip_now`——它们由柱心差分而来、不经过里程计，上车可以先只看不判。
   注意这条判据的**前提是 odom 的航向诚实**（我们的 `/odom` 来自 Odin，含 IMU 融合）：
   若车完全冻住、而 odom 的位移与转角按同一比例一起撒谎，柱子的距离与方位会双恒定，
   几何上和正常绕行无法区分，需要 IMU 偏航率或第二个固定特征才能兜住。

## 六、验证方法

```bash
export ROS_DOMAIN_ID=208 ROS_LOCALHOST_ONLY=1
ros2 topic hz /sep_sim/scan2d                    # 应约 8~10 Hz
ros2 topic echo /rc27/l2/cylinder_status         # 应进入 CONFIRMED
ros2 topic echo /rc27/l2/cylinder_center         # 轴心应≈(0,0)，误差毫米级
ros2 topic echo /rc27/l2/orbit_state             # ORBIT → DONE，laps 停在 1.0
```

**真值就在原点**：L2 台面中心即 `field` 系原点，所以识别精度可以直接和 `(0,0)` 比对，
不需要额外标定。实车上没有这个便利，第一次上线请先静止对着柱子，把
`cylinder_center` 和卷尺量的柱心坐标对一次，再开绕行。

实车静止感知检查（只启动识别器，不创建速度发布者）：

```bash
ros2 launch rc27_l2_orbit l2_orbit_real.launch.py perception_only:=true use_rviz:=true
```

只有完成静止感知核验、清空运动区域并确认独立急停后，才考虑进入运动入口。
实车配置当前是首轮低速档（`omega=0.03 rad/s`、合速≤0.025 m/s、角速≤0.04 rad/s），
但控制器存在 `enable: true`，运动入口满足条件后会自动开始捕获/绕行，必须把它当作真实运动启动。

## 七、本轮实测（仿真，208 域 / 11642 端口，RTF 0.85，底盘 0.70×0.70，授权档 ω=0.08）

| 指标 | 结果 |
|---|---|
| 识别轴心误差 | 约 4 mm（真值原点） |
| 拟合 RMS | 3.7 mm，内点 54，可见弧 131° |
| 圆心距 | 均值 **0.5849 m**，最大偏差 **6.5~7.9 mm**（多次运行区间） |
| 车尾外沿到柱面 | 约 **10 cm** |
| 航向误差 | 最大 **0.57~0.71°**，均值 0.11~0.22° |
| 指令合速度峰值 | **0.0471 m/s**（上限 0.05） |
| 指令角速度峰值 | **0.0879 rad/s**（上限 0.10） |
| 实测峰值（真值） | 0.0459 m/s / 0.0845 rad/s |
| 单圈耗时 | **81.9 s**（真值航向积分复核；ω=0.08 理论 78.5 s + 2 s 爬升） |
| 结束状态 | `DONE`，`laps=1.0002`，无 `FAULT` |

> 单圈耗时以**真值航向积分**为准，不采信控制节点自己的圈数，也不采信"从某个时刻
> 开始计时"的窗口值——早期两次都因为窗口起点不对得出过 34 s / 36 s 的假数。
> 两倍档（ω=0.16）用同样方法实测 40.8 s，验证完按用户要求已改回 0.08。

另有一套**实车参数**的闭环回归（111 域 92，门限 25 mm / 3°，假上游 + 假 odom，11 例），
结果在 [`转接文档.md`](转接文档.md) 第七节：单圈 79.6 s、半径误差 0.4 mm、四条中止路径
各自触发、丢帧与偏航入场不误报。两套环境不能混着比单圈时间——仿真主场 RTF 只有 0.85。

## 八、已知边界

1. **车必须已经在 L2 台面上。** L2 台面比 L1 高 0.30 m 且整块场地没有坡道，仿真车
   无法自行上去；本世界把出生点直接放在台面。若以后要"从 L1 开上去"，需要另做坡道
   与爬坡验证。
2. **雷达必须切到柱体高度区间。** 中心柱只存在于 z 0.90–1.60；雷达装在底盘顶面
   1.11 m 处。若装得更低（例如车还在 L1 台面上，底盘顶只有 0.80 m），柱子会被台面
   侧壁完全挡住，识别必然失败。
3. **依赖全向底盘。** 恒速方案里的 `linear.y` 横移需要全向底盘；换到差速底盘需要
   改成"前后 + 原地转"的分段动作，本包的控制器不适用。
4. **固定半径先验。** 只识别直径 0.27 m 的圆柱；换尺寸要改 `cylinder_radius_m`。
   圆柱被遮挡超过一半、或台面上出现半径接近的其它柱状物时，需重新评估判据。
5. **底盘尺寸与识别门限是耦合的。** 底盘按实车取 0.70×0.70，圆心距随之变成 0.585 m；
   此时柱面只占视场 `2·asin(0.135/0.585)=26.7°`，720 线里只有约 54 个点，
   所以 `min_inlier_count` 必须低于 54（现取 25）。**改底盘尺寸或圆心距后，
   若识别不再 CONFIRMED，先查这一项**，别急着怀疑拟合算法。
6. **仿真专用。** 出口是 `/sep_sim/executed_cmd_vel`，没有经过 `rc27_motion_gate`
   门控。速度数值已按门控包络对齐（见上表），但**对齐数值不等于经过门控**：缓入缓出、
   反馈断流、失联撤权、源数据龄这些门控行为本包都没有。上实车前必须改走门控。
7. **本轮未做**：多圈连续绕行、绕行中动态遮挡恢复、与 `rc27_tree` 黑板的对接。