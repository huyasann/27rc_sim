"""静态场地与关键TF预览；无机器人控制、无field到odom变换。"""

import json
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PACKAGE_NAME = 'rc27_l1_red_v3'  # 本场地资源包
KEY_JOINT_PREFIX = 'reference_'  # 临时描述中的参考关节名，不改变物理模型资产


def generate_launch_description():
    # 输入：本包URDF和模型参考点。
    share = Path(get_package_share_directory(PACKAGE_NAME))  # 本机已安装资源目录
    robot = ET.parse(share/'urdf/field.urdf').getroot()  # 静态场地树
    frames = json.loads((share/'config/key_frames.json').read_text())['frames']  # 已从模型提取的参考轴
    for name,entry in frames.items():
        ET.SubElement(robot,'link',name=name)
        joint = ET.SubElement(robot,'joint',name=KEY_JOINT_PREFIX+name,type='fixed')  # 参考轴直接落在父构件中心
        ET.SubElement(joint,'parent',link=entry['parent_model_link'])
        ET.SubElement(joint,'child',link=name)
        ET.SubElement(joint,'origin',xyz='0 0 0',rpy='0 0 0')

    # 中间：所有轴仅是场地模型参考，不伪造车辆的实际位置。
    description = ParameterValue(ET.tostring(robot,encoding='unicode'),value_type=str)  # 防止XML被参数层当YAML解释
    publisher = Node(package='robot_state_publisher',executable='robot_state_publisher',namespace=PACKAGE_NAME,name='field_model',parameters=[{'robot_description':description}],output='screen')
    viewer = Node(package='rviz2',executable='rviz2',name='field_key_view',arguments=['-d',LaunchConfiguration('rviz_config')],output='screen')

    # 输出：关闭RViz或模型进程退出，统一清理本次预览。
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value=str(share/'config/field_keys.rviz')),
        RegisterEventHandler(OnProcessExit(target_action=viewer,on_exit=[EmitEvent(event=Shutdown(reason='Field RViz closed'))])),
        RegisterEventHandler(OnProcessExit(target_action=publisher,on_exit=[EmitEvent(event=Shutdown(reason='Field model publisher exited'))])),
        publisher,viewer,
    ])
