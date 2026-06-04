#!/usr/bin/env python3
"""
J1 Humanoid Robot MuJoCo Simulation Launch File
Starts the MuJoCo simulator for the J1 humanoid robot.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get package share directory
    pkg_share = get_package_share_directory('j1_mujoco')
    
    # Get default configuration file path
    # Note: 配置文件路径在 simulate_bridge.cpp 中通过环境变量读取
    # 这里不需要作为参数传递
    
    # MuJoCo simulator node
    mujoco_sim = Node(
        package='j1_mujoco',
        executable='simulate',
        name='mujoco_simulator',
        output='screen',
        parameters=[{
            'use_sim_time': False,
        }]
    )

    return LaunchDescription([
        mujoco_sim,
    ])
