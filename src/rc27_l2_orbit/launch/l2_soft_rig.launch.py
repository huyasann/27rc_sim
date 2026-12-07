"""软件闭环入口：真实 launch + 真实配置 + 替身传感器。

与 l2_orbit_real.launch.py 的唯一差别是多了 virtual_rig 这一个节点：它顶替
/odin1/scan、odom->base_link 和门控心跳。识别与控制器仍是实车代码路径。

    ros2 launch rc27_l2_orbit l2_soft_rig.launch.py start_radius:=0.90 start_yaw_deg:=40

验证用，不得用于实车运动。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("rc27_l2_orbit")
    real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "l2_orbit_real.launch.py")),
        launch_arguments={"perception_only": "false", "use_rviz": "false"}.items(),
    )
    rig = Node(
        package="rc27_l2_orbit", executable="virtual_rig", output="screen",
        parameters=[{
            "start_radius_m": ParameterValue(LaunchConfiguration("start_radius"), value_type=float),
            "start_yaw_offset_deg": ParameterValue(LaunchConfiguration("start_yaw_deg"), value_type=float),
            "pillar_radius_m": ParameterValue(LaunchConfiguration("pillar_radius"), value_type=float),
        }],
    )
    return LaunchDescription([
        LogInfo(msg="软件闭环：替身提供 /odin1/scan、odom->base_link 与门控心跳；"
                    "识别与控制器走实车路径，不发任何真实驱动命令。"),
        DeclareLaunchArgument("start_radius", default_value="0.900",
                              description="替身起始圆心距（m）"),
        DeclareLaunchArgument("start_yaw_deg", default_value="40.0",
                              description="替身起始航向相对径向的偏角（deg）"),
        DeclareLaunchArgument("pillar_radius", default_value="0.135",
                              description="柱半径（m），须与识别参数一致"),
        real,
        rig,
    ])
