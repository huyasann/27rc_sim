"""实车入口：只起识别与绕行两个节点，不碰 Gazebo、不建任何伪 TF。

与仿真入口的差别全部落在三个参数上（`scan_topic` / `cmd_topic` / `fixed_frame`），
所以这里只做一件事——把它们指到实车实际的接口。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = "orbit_real.yaml"
RVIZ_CONFIG = "l2_orbit.rviz"

# 实车接口（与 27rc_ws_msg 一致）
SCAN_TOPIC = "/odin1/scan"                     # pointcloud_to_laserscan 的输切片
CMD_TOPIC = "/car_nav2/cmd_vel"                # 门控输入，不是驱动入口
FIXED_FRAME = "map"                            # 柱心在其中静止的坐标系


def _build(context, *args, **kwargs) -> list:
    package_share = get_package_share_directory("rc27_l2_orbit")
    config = os.path.join(package_share, "config", CONFIG)
    use_rviz = LaunchConfiguration("use_rviz").perform(context).lower() in ("1", "true", "yes")

    actions = [
        LogInfo(msg="L2 绕行实车入口：扫描 %s，速度出口 %s（经门控），固定系 %s"
                    % (SCAN_TOPIC, CMD_TOPIC, FIXED_FRAME)),
        Node(package="rc27_l2_orbit", executable="circle_detector", output="screen",
             parameters=[config, {"use_sim_time": False, "scan_topic": SCAN_TOPIC,
                                  "target_frame": FIXED_FRAME}]),
        Node(package="rc27_l2_orbit", executable="orbit_controller", output="screen",
             parameters=[config, {"use_sim_time": False, "cmd_topic": CMD_TOPIC,
                                  "fixed_frame": FIXED_FRAME}]),
    ]
    if use_rviz:
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(package_share, "rviz", RVIZ_CONFIG)],
                            parameters=[{"use_sim_time": False}]))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="false",
                              description="是否同时启动 RViz（实车默认不启）"),
        OpaqueFunction(function=_build),
    ])