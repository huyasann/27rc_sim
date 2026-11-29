"""独立纯场地预览；关闭GUI或Ctrl+C统一停止本次服务器。"""

import os
import socket
from pathlib import Path
from urllib.parse import urlsplit
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


PACKAGE_NAME = 'rc27_l1_blue_v3'  # 本场景资源包
DEFAULT_MASTER_URI = 'http://127.0.0.1:11415'  # 与另一配色独立的仿真端口
STOP_TIMEOUT_SEC = '8'  # launch正常停止等待时间，秒
PORT_CHECK_TIMEOUT_SEC = 0.3  # 启动前检查已有会话，秒
LOCAL_MASTER_HOSTS = ('127.0.0.1', 'localhost')  # 仅预览本机独立场景，不接入其他机器服务器


def verify_master_port(context):
    address = urlsplit(LaunchConfiguration('gazebo_master_uri').perform(context))  # 输入：本次仿真URI
    if address.hostname not in LOCAL_MASTER_HOSTS or address.port is None:
        raise RuntimeError('gazebo_master_uri must use an explicit localhost port')
    with socket.socket() as probe:
        probe.settimeout(PORT_CHECK_TIMEOUT_SEC)
        if probe.connect_ex((address.hostname,address.port)) == 0:
            raise RuntimeError('Gazebo port already in use; stop that scene through its original launch')
    return []


def generate_launch_description():
    # 输入：当前安装资源位置与可选GUI/端口参数。
    share = Path(get_package_share_directory(PACKAGE_NAME))  # 不依赖账户绝对目录
    gui = LaunchConfiguration('gui')  # true显示Gazebo窗口
    master_uri = LaunchConfiguration('gazebo_master_uri')  # 本次会话专用服务地址

    # 中间：两个受launch管理的前台进程，不加载ROS机器人插件。
    server = ExecuteProcess(cmd=['gzserver','--verbose',str(share/'worlds/field.world')], output='screen',sigterm_timeout=STOP_TIMEOUT_SEC)
    client = ExecuteProcess(cmd=['gzclient','--verbose'],output='screen',condition=IfCondition(gui),sigterm_timeout=STOP_TIMEOUT_SEC)

    # 输出：任何一个设备进程退出均统一终止本次launch，不影响其他端口场景。
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('gazebo_master_uri',default_value=DEFAULT_MASTER_URI),
        SetEnvironmentVariable('GAZEBO_MASTER_URI',master_uri),
        SetEnvironmentVariable('IGN_PARTITION',PACKAGE_NAME),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH',str(share/'models')+os.pathsep+os.environ.get('GAZEBO_MODEL_PATH','')),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI',''),
        OpaqueFunction(function=verify_master_port),
        RegisterEventHandler(OnProcessExit(target_action=server,on_exit=[EmitEvent(event=Shutdown(reason='Field server exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=client,on_exit=[EmitEvent(event=Shutdown(reason='Field window closed'))])),
        server,client,
    ])
