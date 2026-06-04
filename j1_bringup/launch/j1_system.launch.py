#!/usr/bin/env python3
"""
完整系统启动文件 - 按顺序启动 MuJoCo 仿真器和 Controller Manager
确保 MuJoCo 先初始化完成后再启动 Hardware Interface
"""

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    DeclareLaunchArgument,
    TimerAction,
    RegisterEventHandler
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 声明参数
    update_rate_arg = DeclareLaunchArgument(
        'update_rate',
        default_value='200',
        description='Controller Manager update rate (Hz)'
    )
    
    startup_delay_arg = DeclareLaunchArgument(
        'startup_delay',
        default_value='3.0',
        description='Delay (seconds) before starting Controller Manager to allow MuJoCo to initialize'
    )

    enable_policy_arg = DeclareLaunchArgument(
        'enable_policy',
        default_value='false',
        description='If true, also launch j1_policy (RL 推理节点, 50Hz)'
    )

    policy_delay_arg = DeclareLaunchArgument(
        'policy_delay',
        default_value='4.5',
        description='Delay (seconds) before starting j1_policy (wait for MuJoCo+WBC ready); '
                    'should be > startup_delay (default 3) + ~1s for WBC spawn'
    )

    ckpt_path_arg = DeclareLaunchArgument(
        'ckpt_path',
        default_value='/root/j1_ros2_ws/model_2400.onnx',
        description='Absolute path to exported ONNX policy'
    )

    device_arg = DeclareLaunchArgument(
        'device',
        default_value='cpu',
        description='Inference device: cpu / cuda'
    )

    run_stub_arg = DeclareLaunchArgument(
        'run_stub',
        default_value='false',
        description='Also start stub_motion_cmd publisher (stand pose)'
    )

    run_replay_arg = DeclareLaunchArgument(
        'run_replay',
        default_value='false',
        description='Also start motion_replay publisher (.pkl -> /motion_cmd @50Hz)'
    )

    replay_pkl_arg = DeclareLaunchArgument(
        'replay_pkl',
        default_value='/root/j1_ros2_ws/sub1_clothesstand_009.pkl',
        description='Absolute path to motion .pkl file'
    )

    # 1. 包含 MuJoCo 仿真器启动文件（先启动）
    mujoco_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('j1_mujoco'),
                'launch',
                'j1_mujoco_sim.launch.py'
            ])
        ])
    )

    # 2. 包含 Controller Manager 启动文件（延迟启动）
    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('j1_bringup'),
                'launch',
                'j1_control.launch.py'
            ])
        ]),
        launch_arguments={
            'update_rate': LaunchConfiguration('update_rate'),
        }.items()
    )
    
    # 使用 TimerAction 延迟启动 Controller Manager
    # 等待 MuJoCo 初始化并开始发布 /joint_states
    delayed_control_launch = TimerAction(
        period=LaunchConfiguration('startup_delay'),
        actions=[control_launch]
    )

    # 3. (可选) 包含 j1_policy (RL 策略推理节点)
    policy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('j1_policy'),
                'launch',
                'j1_policy.launch.py'
            ])
        ]),
        launch_arguments={
            'ckpt_path': LaunchConfiguration('ckpt_path'),
            'device': LaunchConfiguration('device'),
            'run_stub': LaunchConfiguration('run_stub'),
            'run_replay': LaunchConfiguration('run_replay'),
            'replay_pkl': LaunchConfiguration('replay_pkl'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_policy')),
    )

    delayed_policy_launch = TimerAction(
        period=LaunchConfiguration('policy_delay'),
        actions=[policy_launch],
    )

    return LaunchDescription([
        update_rate_arg,
        startup_delay_arg,
        enable_policy_arg,
        policy_delay_arg,
        ckpt_path_arg,
        device_arg,
        run_stub_arg,
        run_replay_arg,
        replay_pkl_arg,
        mujoco_launch,
        delayed_control_launch,
        delayed_policy_launch,
    ])
