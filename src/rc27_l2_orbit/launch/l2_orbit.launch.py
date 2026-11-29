"""L2 圆柱识别与贴边绕行的一键启动。

与仓库原有 transfer.launch.py 的区别：本入口自带域/端口参数化，
默认 208 域、11642 端口，因此可以和 206/207 上正在跑的场景并存。
"""
import os
import socket

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---- 约定 ----
FIRST_SIM_DOMAIN = 206        # 团队最低仿真域
FIRST_GAZEBO_PORT = 11640     # 团队基准 Gazebo 端口
WORLD_FILE = "l2_orbit.sdf"   # 本入口专用世界
FIELD_MODEL_PACKAGE = "rc27_l1_red_v3"
SIM_PACKAGE = "rc27_mix_sim"
RVIZ_CONFIG = "l2_orbit.rviz"
NODE_CONFIG = "orbit.yaml"
SCAN_FRAME = "sim_lidar_2d"   # 二维雷达坐标系
SCAN_OFFSET_Z_M = 0.070       # 雷达相对 base_link 的安装高度

# 仿真与实车的接口只在三个名字上不同，这里显式覆盖节点里"默认取实车"的取值
SIM_SCAN_TOPIC = "/sep_sim/scan2d"              # 仿真扫描话题
SIM_CMD_TOPIC = "/sep_sim/executed_cmd_vel"     # 仿真底盘直通入口（不过门控）
SIM_FIXED_FRAME = "field"                       # 仿真固定系（实车是 map）


def _port_for(domain_text: str) -> int:
    """域号到 Gazebo 端口的映射，与团队现有多实例约定一致。"""
    return FIRST_GAZEBO_PORT + int(domain_text) - FIRST_SIM_DOMAIN


def _check_port_free(port: int) -> None:
    """启动前确认端口没有被占用，否则给出可读错误而不是 Gazebo 崩溃。"""
    probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    # 必须开 SO_REUSEADDR：上一次实例被强杀后端口会留 TIME_WAIT，
    # 那并不妨碍 gzserver 重新绑定（它自己也开这个选项），不能误判为被占用。
    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        probe.bind(("127.0.0.1", port))
    except OSError as error:
        raise RuntimeError(
            "Gazebo 端口 %d 已被占用（%s）。请换一个 sim_domain，例如 209。"
            % (port, error)) from error
    finally:
        probe.close()


def _build(context, *args, **kwargs):
    domain_text = LaunchConfiguration("sim_domain").perform(context).strip()
    use_rviz = LaunchConfiguration("use_rviz").perform(context).lower() in ("1", "true", "yes")
    start_gazebo = LaunchConfiguration("start_gazebo").perform(context).lower() in ("1", "true", "yes")

    if not domain_text.isascii() or not domain_text.isdecimal():
        raise RuntimeError("sim_domain 必须是十进制整数，收到：%r" % domain_text)
    domain = int(domain_text)
    if domain < FIRST_SIM_DOMAIN:
        raise RuntimeError("sim_domain 不能小于 %d" % FIRST_SIM_DOMAIN)
    if not os.environ.get("DISPLAY"):
        raise RuntimeError("没有 DISPLAY，仿真入口必须由带图形桌面的标准用户启动。")

    port = _port_for(domain_text)
    world = os.path.join(get_package_share_directory(SIM_PACKAGE), "worlds", WORLD_FILE)
    models = os.path.join(get_package_share_directory(FIELD_MODEL_PACKAGE), "models")
    rviz_file = os.path.join(get_package_share_directory("rc27_l2_orbit"), "rviz", RVIZ_CONFIG)
    node_config = os.path.join(get_package_share_directory("rc27_l2_orbit"), "config", NODE_CONFIG)

    if start_gazebo:
        _check_port_free(port)

    actions = [
        LogInfo(msg="L2 绕行实例：域 %d，Gazebo 端口 %d，世界 %s" % (domain, port, WORLD_FILE)),
        SetEnvironmentVariable("ROS_DOMAIN_ID", str(domain)),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        SetEnvironmentVariable("GAZEBO_MASTER_URI", "http://127.0.0.1:%d" % port),
        SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", models),
    ]

    if start_gazebo:
        gzserver = ExecuteProcess(
            # 必须加载 libgazebo_ros_init.so，否则 /clock 无人发布，
            # 所有 use_sim_time 的节点时钟冻结、定时器不触发。
            cmd=["gzserver", "--verbose", "-s", "libgazebo_ros_init.so", world],
            output="screen", name="l2_gzserver")
        gzclient = ExecuteProcess(cmd=["gzclient"], output="screen", name="l2_gzclient")
        actions.extend([
            gzserver,
            gzclient,
            RegisterEventHandler(OnProcessExit(target_action=gzserver,
                                               on_exit=[EmitEvent(event=Shutdown())])),
            RegisterEventHandler(OnProcessExit(target_action=gzclient,
                                               on_exit=[EmitEvent(event=Shutdown())])),
        ])

    actions.extend([
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="l2_field_tf", output="log",
             arguments=["--frame-id", "world", "--child-frame-id", "field"],
             parameters=[{"use_sim_time": True}]),
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="l2_scan_frame_tf", output="log",
             arguments=["--x", "0", "--y", "0", "--z", str(SCAN_OFFSET_Z_M),
                        "--frame-id", "base_link", "--child-frame-id", SCAN_FRAME],
             parameters=[{"use_sim_time": True}]),
        Node(package="rc27_l2_orbit", executable="circle_detector", output="screen",
             parameters=[node_config, {"use_sim_time": True,
                                       "scan_topic": SIM_SCAN_TOPIC,
                                       "target_frame": SIM_FIXED_FRAME}]),
        Node(package="rc27_l2_orbit", executable="orbit_controller", output="screen",
             parameters=[node_config, {"use_sim_time": True,
                                       "cmd_topic": SIM_CMD_TOPIC,
                                       "fixed_frame": SIM_FIXED_FRAME}]),
    ])

    if use_rviz:
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", rviz_file],
                            parameters=[{"use_sim_time": True}]))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("sim_domain", default_value="208",
                              description="仿真域号，决定 ROS_DOMAIN_ID 与 Gazebo 端口"),
        DeclareLaunchArgument("use_rviz", default_value="true",
                              description="是否同时启动 RViz"),
        DeclareLaunchArgument("start_gazebo", default_value="true",
                              description="是否由本入口启动 Gazebo"),
        OpaqueFunction(function=_build),
    ])