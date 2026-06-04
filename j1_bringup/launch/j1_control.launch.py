#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    # 获取 URDF 文件路径
    urdf_file = os.path.join(
        get_package_share_directory('buaa_ieir_j1_description'),
        'urdf',
        'ieir_j1_humanoid.urdf'
    )
    
    # 获取控制器配置文件路径
    controllers_config = os.path.join(
        get_package_share_directory('j1_bringup'),
        'config',
        'j1_controllers.yaml'
    )
    
    # 读取 URDF 内容
    with open(urdf_file, 'r') as file:
        robot_description_content = file.read()

    # Robot description parameter
    robot_description = {'robot_description': robot_description_content}

    # 获取控制频率参数
    update_rate = LaunchConfiguration('update_rate').perform(context)

    # Controller Manager Node
    # 注意: 虽然会有弃用警告，但这是目前最稳定的方式
    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            robot_description,     # 直接传递 URDF（虽然有弃用警告但功能正常）
            controllers_config,    # 加载控制器配置
            {'update_rate': int(update_rate)},
        ],
        output='screen',
    )

    # Joint State Broadcaster Spawner (轮询等待 Controller Manager 就绪，最多30秒)
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
    )

    # J1 Whole Body Controller Spawner (轮询等待 Controller Manager 就绪，最多30秒)
    whole_body_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'j1_whole_body_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
    )

    return [
        controller_manager_node,
        joint_state_broadcaster_spawner,
        whole_body_controller_spawner,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'update_rate',
            default_value='200',
            description='Controller Manager update rate (Hz)'
        ),
        OpaqueFunction(function=launch_setup),
    ])
