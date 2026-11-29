# RC27 红蓝半场仿真

在 Ubuntu 22.04 的桌面终端运行红方交接区场景。Gazebo Classic 显示车、35 cm 地基块和场地，RViz 显示同一场景的原始雷达点云、红方 V3 模型及关键坐标系。车开场已停在 L1 观测位，可以切换 RViz 的「仿真 RGB」观察蓝箱。

## 安装与启动

使用 ROS 2 Humble 和 Gazebo Classic 11。首次准备 Ubuntu 时先配置 ROS 2 Humble 软件源和 rosdep。已有 Humble 环境时执行以下命令。

```bash
git clone https://github.com/huyasann/27rc_sim.git
cd 27rc_sim
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep gazebo ros-humble-gazebo-ros-pkgs ros-humble-rviz2
rosdep update
rosdep install --from-paths src/rc27_l1_red_v3 src/rc27_l1_blue_v3 src/rc27_mix_sim --ignore-src -r -y
colcon build --packages-up-to rc27_mix_sim rc27_l1_blue_v3
source install/setup.bash
export ROS_DOMAIN_ID=206 ROS_LOCALHOST_ONLY=1
ros2 launch rc27_mix_sim transfer.launch.py
```

启动终端需在图形桌面可见。关闭 Gazebo 或 RViz 窗口，或在启动终端按 Ctrl+C，等待 launch 退出再重开。该入口为本机 Gazebo 独占 11640 端口。红蓝方纯场地另有独立入口，在同一套环境中运行 `ros2 launch rc27_l1_red_v3 field.launch.py` 或 `ros2 launch rc27_l1_blue_v3 field.launch.py`。

## L2 圆柱识别与贴边绕行

`rc27_l2_orbit` 给底盘加了一台水平二维雷达，用它在 L2 台面上识别中心圆柱（⌀270mm），
并让小车以该圆柱为圆心、车尾始终朝向圆柱绕行一圈。这是独立入口，**不占用 11640**：
默认 208 域、11642 端口，可与 206 域的场景同时运行。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rc27_l2_orbit l2_orbit.launch.py                    # 默认 208 域 / 11642 端口
ros2 launch rc27_l2_orbit l2_orbit.launch.py sim_domain:=209   # 端口随域顺延
```

该入口使用独立世界 `l2_orbit.sdf`，车出生在 L2 台面上（台面比地面高 0.30 m 且全场无
坡道，仿真车无法自行上去），底盘按实车取 0.70×0.70 m，圆心距 0.585 m（车尾外沿留
10 cm）。共用世界 `red_transfer.sdf` 不受影响。包内 `docs/README.md` 给出话题、参数、
验证方法与已知边界。

## 红方交接区场景

车身初始 XY 为 (−2.08, −0.54) m，航向约 −139.3°。箱心 XY 为 (−3.31, −1.31) m，边长 0.35 m。RViz 使用 `world` 作固定坐标系，`world → base_link` 来自 Gazebo 物理真值；`world → field → key_handover` 来自同一份场地模型。导航算法评估时请把估计位姿与真值分开。仿真传感器可在第二个终端检查。

```bash
cd 27rc_sim
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=206 ROS_LOCALHOST_ONLY=1
ros2 topic echo /sep_sim/cloud_raw --field width --once --qos-reliability best_effort
ros2 topic echo /parked_sim_camera/parked_rgb/image_raw --field width --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo world key_handover
```

| 仿真输出 | 用途 |
| --- | --- |
| `/sep_sim/cloud_raw` | Gazebo 射线生成的 PointCloud2，坐标系 `lidar` |
| `/parked_sim_camera/parked_rgb/image_raw` | 相机实际发布的 RGB 图像 |
| `/sep_sim/imu` | 车身 IMU |
| `/sep_sim/truth` | 含仿真时戳的车身真值里程计 |
| `/clock`、`/tf`、`/tf_static` | 仿真时钟、车身和场地参考轴 |

## 包及工具

- `src/rc27_l1_red_v3`、`src/rc27_l1_blue_v3` 来自队内红蓝 V3 场地包，包括 URDF、SDF、关键 TF 和网格。两套场地共享布局，使用各自的队色。
- `src/rc27_mix_sim` 使用 2026-11-28 MIX 拾取位试验的现有 Gazebo 世界。为在 RViz 同步显示点云，公开版开启其平面运动插件的 `publish_odom_tf`，在红方 RViz 入口增加显示配置选择。物理与传感器参数以及箱体摆位沿用原世界。
- `src/rc27_l2_orbit` 是 L2 台面圆柱识别与贴边绕行的独立入口：新增世界 `l2_orbit.sdf`（含底盘二维雷达、出生点位于 L2 台面），以及 `circle_detector`、`orbit_controller` 两个节点。出口为 `/sep_sim/executed_cmd_vel`，属仿真专用，未经过运动门控。
- `src/fishbot_terrain_planner` 是可选 Nav2 规划器插件。需要时额外执行 `rosdep install --from-paths src/fishbot_terrain_planner --ignore-src -y` 和 `colcon build --packages-up-to fishbot_terrain_planner`。
- `tools/field_conversion` 提供场地资源转换工具，改场地几何时使用。现成场景启动直接读取仓库中的模型。插件的 YAML 示例和转换步骤见[仿真场地工具](docs/simulation_tools.md)。
- 现场控制、Odin 闭源 SDK、设备校准、检测权重和实车 bag 单独管理。这里的点云、RGB 和 IMU 均由 Gazebo 插件生成。默认入口提供仿真环境和传感器，感知、定位、规划和控制算法可作为独立节点接入。

## 复现基线

2026-11-29 的 MIX 环境使用 Ubuntu 22.04.5、Gazebo 11.10.2、ROS 2 Humble、gazebo_ros/gazebo_plugins 3.9.0 和 RViz 11.2.29。11 月 28 日原始场景 SDF 的 SHA-256 为 `975dece68c8c7963afb90efc0cc20d58e945af92d78ca49a8e65d2351cd6efae`。红方场地模型 SDF 的来源 SHA-256 为 `4abf77194cedfa124e84fab052c32522b192bc9af1d9cc2989e457ccaae7f7f8`。这些校验值对应导入时的原文件字节。

场地可视与碰撞几何源自队内生成的 V3 模型，中央托座网格由几何脚本生成。系统依赖 Gazebo、ROS 和 RViz 通过软件包管理器安装。各包的许可见其 `package.xml`。

## 团队协作

使用区在干净的 `main` 上执行 `git pull --ff-only`。修改场景时，在另一个开发检出中从最新 `origin/main` 创建分支，提交 PR。请在 PR 中附上测试时的 `git rev-parse HEAD`、启动命令和 Gazebo、RViz 观察结果，队友可以检出相同提交复验。
