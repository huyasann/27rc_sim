"""MIX 红方交接区有头场景。仿真车真值在 world 下发布。"""

import os
import socket
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.actions import RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter

SIM_PACKAGE = "rc27_mix_sim"  # 当前仿真包
FIELD_PACKAGE = "rc27_l1_red_v3"  # 全队共享的红方场地资产
GAZEBO_PORT = 11640  # 专用本机端口，多个团队成员各自在自己的主机运行
SIM_DOMAIN = "206"  # 仿真隔离域
POSE_FLAGS = ("--x", "--y", "--z", "--roll", "--pitch", "--yaw")  # SDF位姿字段顺序，米和弧度


def static_transform(name, parent, child, values):
    arguments = ["--frame-id", parent, "--child-frame-id", child]  # 输入父子坐标系
    for flag, value in zip(POSE_FLAGS, values):
        arguments.extend([flag, value])
    return Node(package="tf2_ros", executable="static_transform_publisher", name=name,
                arguments=arguments, parameters=[{"use_sim_time": True}], output="screen")


def check_desktop(context):
    if not os.environ.get("DISPLAY"):
        raise RuntimeError("请在 MIX 图形桌面的可见终端启动，需要 DISPLAY。")
    if os.environ.get("ROS_DOMAIN_ID") != SIM_DOMAIN or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("请先设置 ROS_DOMAIN_ID=206 ROS_LOCALHOST_ONLY=1。")
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        probe.bind(("127.0.0.1", GAZEBO_PORT))


def generate_launch_description():
    sim_share = Path(get_package_share_directory(SIM_PACKAGE))  # 仿真包共享目录
    field_share = Path(get_package_share_directory(FIELD_PACKAGE))  # 场地包共享目录
    world_path = sim_share / "worlds" / "red_transfer.sdf"  # 当前场景SDF
    lidar_pose = ET.parse(world_path).findtext(
        "./world/model[@name='sep_nav_robot']/link[@name='lidar']/pose"
    ).split()  # 仿真雷达安装位姿
    if len(lidar_pose) != len(POSE_FLAGS):
        raise ValueError("场景中的雷达位姿必须包含六个数值")

    server = ExecuteProcess(cmd=["gzserver", "--verbose", "-s", "libgazebo_ros_init.so", str(world_path)],
                            output="screen")
    client = ExecuteProcess(cmd=["gzclient", "--verbose"], output="screen")  # Gazebo 桌面窗口
    field_tf = static_transform("sim_world_field", "world", "field", ("0",) * len(POSE_FLAGS))  # 场景原点
    lidar_tf = static_transform("sim_base_lidar", "base_link", "lidar", lidar_pose)  # 雷达安装TF
    field_view = GroupAction(actions=[
        SetParameter(name="use_sim_time", value=True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(field_share / "launch" / "rviz.launch.py")),
            launch_arguments={"rviz_config": str(sim_share / "rviz" / "transfer.rviz")}.items(),
        ),
    ])  # 复用场地包的模型、关键坐标系与 RViz 前台生命周期
    owned_nodes = [server, client, field_tf, lidar_tf]  # 本次会话的直接子进程

    actions = [
        OpaqueFunction(function=check_desktop),
        SetEnvironmentVariable("GAZEBO_MASTER_URI", f"http://127.0.0.1:{GAZEBO_PORT}"),
        SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", str(field_share / "models")
                               + os.pathsep + os.environ.get("GAZEBO_MODEL_PATH", "")),
    ]  # 全部操作只在本launch及其子进程生效
    for process in owned_nodes:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=process, on_exit=[EmitEvent(event=Shutdown(reason="MIX scene process exited"))],
        )))
    return LaunchDescription(actions + owned_nodes + [field_view])
