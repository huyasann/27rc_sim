"""实车入口：只起识别与绕行，不碰 Gazebo、不建伪 TF、不启门控与驱动。

与仿真入口的差别全部落在参数上，代码里没有"仿真/实车"分支。

**接线位置（照 27rc_ws_msg/AGENTS.md「底盘功能节点接线规范」）**

    rc27_robot_bringup/control.launch.py   ← 先起：门控 + 串口驱动
              ↓ 订阅 /car_nav2/cmd_vel
         rc27_motion_gate
              ↓ /rc27/control/cmd_vel
         rc27_serial_driver → 底盘 MCU

本包只写 `/car_nav2/cmd_vel`（门控输入），**不得**与 `run_navigation.sh` 并行，
否则两条链抢同一个门控输入。

**固定系为什么默认 odom 而不是 map**

`map` 只在导航栈（Nav2/定位）运行后才存在；本包常在只开传感器的场合使用。
Odin 驱动恒定发布 `odom->base_link`（`control_command.yaml` 的
`send_odom_baselink_tf=1`），所以 odom 是实车上唯一开箱即用的固定系。
已有 `map` 定位时用 `fixed_frame:=map` 覆盖。

**扫描为什么可以自带一路窄带切片**

`/odin1/scan` 是 `pointcloud_to_laserscan` 的全高带切片（`min_height 0.0` /
`max_height 1.5`），会把该高度带内的一切拍平；识别侧靠角度分簇兜底。
若希望更干净的柱面点，可用 `start_slicer:=true` 让本包另起一路窄带切片，
输出到 `/rc27/l2/scan`——**共享的切片配置一字不改**，因此不影响导航。
窄带高度必须在车上实测标定（见 `config/l2_scan_slice.yaml`）。默认值 0.90~1.50 的依据：
2026-11-30 在 111 上实测 `odom->base_link` 的 z≈0.018 m，即 base_link 在地面附近，
而 L2 柱体在场地坐标里是 0.900~1.600 m，换到 base_link 就是 0.88~1.58 m。
早期给的 0.30~0.90 落在柱子下方，是错的。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = "orbit_real.yaml"
RVIZ_CONFIG = "l2_orbit.rviz"
SLICE_CONFIG = "l2_scan_slice.yaml"

# 实车接口（与 27rc_ws_msg/robot/use 实际代码一致）
SCAN_TOPIC = "/odin1/scan"                     # pointcloud_to_laserscan 的全高带输出
L2_SCAN_TOPIC = "/rc27/l2/scan"                # 本包自带窄带切片的输出
CMD_TOPIC = "/car_nav2/cmd_vel"                # 门控输入，不是驱动入口
FIXED_FRAME = "odom"                           # Odin 恒定发布的固定系；有定位时可换 map
CLOUD_TOPIC = "/odin1/cloud_raw"               # 切片输入（实测配置里的真名）


def _flag(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes")


def _build(context, *args, **kwargs) -> list:
    package_share = get_package_share_directory("rc27_l2_orbit")
    config = os.path.join(package_share, "config", CONFIG)
    start_slicer = _flag(context, "start_slicer")
    use_rviz = _flag(context, "use_rviz")
    perception_only = _flag(context, "perception_only")
    fixed_frame = LaunchConfiguration("fixed_frame").perform(context)
    scan_topic = L2_SCAN_TOPIC if start_slicer else SCAN_TOPIC

    actions = [
        LogInfo(msg="L2 实车入口：扫描 %s，固定系 %s" % (scan_topic, fixed_frame)),
        LogInfo(msg=("感知-only 模式：不启动绕行控制器，不创建 /car_nav2/cmd_vel 发布者。"
                     if perception_only else
                     "运动模式：控制器会向 %s 发命令；门控与驱动须先就绪，且不得与导航并行。"
                     % CMD_TOPIC)),
        LogInfo(msg=("提示：控制器未启动，当前模式不会输出速度命令。" if perception_only else
                     "提示：绕行会在检测稳定、位姿与门控条件满足后自动开始。")),
    ]
    if start_slicer:
        # 自带窄带切片：只读点云、只发本包自己的话题，不碰共享配置。
        # 高度带必须上车标定，所以走启动参数覆盖，不改 YAML 当"已标定"。
        actions.append(LogInfo(msg="自带窄带切片已启用：高度带 %s ~ %s m（相对 base_link，须上车标定）"
                                    % (LaunchConfiguration("slice_min_height").perform(context),
                                       LaunchConfiguration("slice_max_height").perform(context))))
        actions.append(Node(
            package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node",
            name="rc27_l2_scan_slicer", output="screen",
            parameters=[os.path.join(package_share, "config", SLICE_CONFIG),
                        {"use_sim_time": False,
                         "min_height": float(LaunchConfiguration("slice_min_height").perform(context)),
                         "max_height": float(LaunchConfiguration("slice_max_height").perform(context))}],
            remappings=[("cloud_in", CLOUD_TOPIC), ("scan", L2_SCAN_TOPIC)],
        ))
    actions.append(Node(
        package="rc27_l2_orbit", executable="circle_detector", output="screen",
        parameters=[config, {"use_sim_time": False, "scan_topic": scan_topic,
                             "target_frame": fixed_frame}],
    ))
    if not perception_only:
        actions.append(Node(
            package="rc27_l2_orbit", executable="orbit_controller", output="screen",
            parameters=[config, {"use_sim_time": False, "cmd_topic": CMD_TOPIC,
                                 "fixed_frame": fixed_frame, "require_gate_ready": True}],
        ))
    if use_rviz:
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(package_share, "rviz", RVIZ_CONFIG)],
                            parameters=[{"use_sim_time": False}]))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("fixed_frame", default_value=FIXED_FRAME,
                              description="固定坐标系：odom（默认，恒定可用）或 map（需定位栈）"),
        DeclareLaunchArgument("start_slicer", default_value="false",
                              description="是否自带一路窄带切片到 %s（不动共享切片配置）" % L2_SCAN_TOPIC),
        DeclareLaunchArgument("slice_min_height", default_value="0.90",
                              description="窄带切片下限，相对 base_link，须上车按柱高复核"),
        DeclareLaunchArgument("slice_max_height", default_value="1.50",
                              description="窄带切片上限，相对 base_link，须上车按柱高复核"),
        DeclareLaunchArgument("use_rviz", default_value="false",
                              description="是否同时启动 RViz（实车默认不启）"),
        DeclareLaunchArgument("perception_only", default_value="false",
                              description="只启动雷达识别与可视化；不创建绕行控制器或速度发布者"),
        OpaqueFunction(function=_build),
    ])