#!/usr/bin/env python3
"""启动 J1 策略推理节点 (可选附带 stub motion_cmd 发布器)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('j1_policy')
    default_params = os.path.join(pkg_share, 'config', 'policy.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to policy.yaml parameter file',
    )
    ckpt_arg = DeclareLaunchArgument(
        'ckpt_path',
        default_value='/root/j1_ros2_ws/model_2400.onnx',
        description='Absolute path to exported ONNX policy',
    )
    device_arg = DeclareLaunchArgument(
        'device',
        default_value='cpu',
        description='Inference device: cpu or cuda',
    )
    run_stub_arg = DeclareLaunchArgument(
        'run_stub',
        default_value='false',
        description='Also start stub_motion_cmd publisher (stand pose)',
    )
    run_replay_arg = DeclareLaunchArgument(
        'run_replay',
        default_value='false',
        description='Also start motion_replay publisher (reads .pkl and replays at 50Hz)',
    )
    replay_pkl_arg = DeclareLaunchArgument(
        'replay_pkl',
        default_value='/root/j1_ros2_ws/sub1_clothesstand_009.pkl',
        description='Absolute path to motion .pkl file',
    )
    replay_time_scale_arg = DeclareLaunchArgument(
        'replay_time_scale',
        default_value='1.0',
        description='Playback speed multiplier (<1 slow motion)',
    )
    replay_settle_hold_arg = DeclareLaunchArgument(
        'replay_settle_hold',
        default_value='3.0',
        description='[SETTLE phase] publish stand cmd for N seconds (let robot drop + settle)',
    )
    replay_ramp_arg = DeclareLaunchArgument(
        'replay_ramp',
        default_value='2.0',
        description='[RAMP phase] smoothly lerp from stand cmd to motion[0] over N seconds',
    )
    replay_stand_z_arg = DeclareLaunchArgument(
        'replay_stand_z',
        default_value='0.72',
        description='Stand-phase z_ref (estimated natural pelvis height with default_dof_pos on ground)',
    )

    policy_node = Node(
        package='j1_policy',
        executable='policy_node',
        name='j1_policy_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'ckpt_path': LaunchConfiguration('ckpt_path'),
                'device': LaunchConfiguration('device'),
            },
        ],
    )

    stub_node = Node(
        package='j1_policy',
        executable='stub_motion_cmd',
        name='stub_motion_cmd_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('run_stub')),
    )

    replay_node = Node(
        package='j1_policy',
        executable='motion_replay',
        name='motion_replay_node',
        output='screen',
        parameters=[{
            'pkl_path': LaunchConfiguration('replay_pkl'),
            'time_scale': LaunchConfiguration('replay_time_scale'),
            'settle_hold_s': LaunchConfiguration('replay_settle_hold'),
            'ramp_s': LaunchConfiguration('replay_ramp'),
            'stand_z_ref': LaunchConfiguration('replay_stand_z'),
        }],
        condition=IfCondition(LaunchConfiguration('run_replay')),
    )

    return LaunchDescription(
        [
            params_file_arg,
            ckpt_arg,
            device_arg,
            run_stub_arg,
            run_replay_arg,
            replay_pkl_arg,
            replay_time_scale_arg,
            replay_settle_hold_arg,
            replay_ramp_arg,
            replay_stand_z_arg,
            policy_node,
            stub_node,
            replay_node,
        ]
    )
