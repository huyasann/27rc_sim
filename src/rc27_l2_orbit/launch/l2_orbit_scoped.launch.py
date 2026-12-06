"""实车入口（scoped 版）：速度经四塔门控的 scoped 请求流到底盘。

和 `l2_orbit_real.launch.py` 的差别只有"速度怎么进底盘"这一条：

    A（默认入口）  控制器 → /car_nav2/cmd_vel → 基础门控 rc27_motion_gate → 驱动
    B（本入口）    控制器 → /car_nav2/cmd_vel → scoped_adapter → /rc27/l1/scoped_motion_request
                                                     → 四塔门控 tower_motion_gate → 驱动

四塔门控把 Twist 订阅删掉了，所以 B 路径下 `/car_nav2/cmd_vel` 只是观察/录包用的，
真正有执行权的是本包发出的 scoped 请求帧。

**起轮顺序由 scoped_adapter 负责**（门控只在这个顺序下受理）：

    关闭门控 → 车实测停稳 → 受理 start 帧并回执 start_accepted → 使能 → 普通速度帧

`session_id` 必须等于门控进程的 `--session-id`，否则回执永远不来——这是本入口最容易
配错的一处，日志会打印"仍在等门控受理起轮"。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = "orbit_real.yaml"
SCOPED_CONFIG = "scoped.yaml"
RVIZ_CONFIG = "l2_orbit.rviz"
SLICE_CONFIG = "l2_scan_slice.yaml"

SCAN_TOPIC = "/odin1/scan"
L2_SCAN_TOPIC = "/rc27/l2/scan"
CMD_TOPIC = "/car_nav2/cmd_vel"
FIXED_FRAME = "odom"
CLOUD_TOPIC = "/odin1/cloud_raw"
SCOPED_TOPIC = "/rc27/l1/scoped_motion_request"


def _flag(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes")


def _build(context, *args, **kwargs) -> list:
    package_share = get_package_share_directory("rc27_l2_orbit")
    config = os.path.join(package_share, "config", CONFIG)
    scoped = os.path.join(package_share, "config", SCOPED_CONFIG)
    start_slicer = _flag(context, "start_slicer")
    use_rviz = _flag(context, "use_rviz")
    fixed_frame = LaunchConfiguration("fixed_frame").perform(context)
    session_id = LaunchConfiguration("session_id").perform(context)
    scan_topic = L2_SCAN_TOPIC if start_slicer else SCAN_TOPIC

    actions = [
        LogInfo(msg="L2 绕行 scoped 入口：扫描 %s，速度经 %s 交四塔门控，固定系 %s"
                    % (scan_topic, SCOPED_TOPIC, fixed_frame)),
        LogInfo(msg="会话名必须是 %s —— 门控进程的 --session-id 要与此一致，否则收不到起轮回执"
                    % session_id),
        LogInfo(msg="前提：四塔门控与串口驱动已在运行；本入口默认 auto_arm=false，门控启停必须由唯一指定的操作者负责；且没有导航在写 /rc27/control/cmd_vel"),
    ]
    if start_slicer:
        actions.append(LogInfo(msg="自带窄带切片已启用：高度带 %s ~ %s m（相对 base_link）"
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
    actions.append(Node(
        package="rc27_l2_orbit", executable="orbit_controller", output="screen",
        parameters=[config, {"use_sim_time": False, "cmd_topic": CMD_TOPIC,
                             "fixed_frame": fixed_frame, "require_gate_ready": True}],
    ))
    actions.append(Node(
        package="rc27_l2_orbit", executable="scoped_adapter", output="screen",
        parameters=[scoped, {"use_sim_time": False, "session_id": session_id,
                             "auto_arm": _flag(context, "auto_arm")}],
    ))
    if use_rviz:
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(package_share, "rviz", RVIZ_CONFIG)],
                            parameters=[{"use_sim_time": False}]))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("fixed_frame", default_value=FIXED_FRAME,
                              description="固定坐标系：odom（默认）或 map（需定位栈）"),
        DeclareLaunchArgument("session_id", default_value="l2_orbit",
                              description="必须与门控进程 --session-id 完全一致"),
        DeclareLaunchArgument("auto_arm", default_value="false",
                              description="默认不自动写门控 enabled，避免与现场路线双写；独占门控时显式设 true"),
        DeclareLaunchArgument("start_slicer", default_value="false",
                              description="是否自带一路窄带切片到 %s" % L2_SCAN_TOPIC),
        DeclareLaunchArgument("slice_min_height", default_value="0.90",
                              description="窄带切片下限，相对 base_link（实测 base_link 在地面附近）"),
        DeclareLaunchArgument("slice_max_height", default_value="1.50",
                              description="窄带切片上限，相对 base_link"),
        DeclareLaunchArgument("use_rviz", default_value="false",
                              description="是否同时启动 RViz"),
        OpaqueFunction(function=_build),
    ])