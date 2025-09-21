#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 声明启动参数
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Start RViz GUI'
    )
    
    projectile_velocity_arg = DeclareLaunchArgument(
        'projectile_velocity', default_value='800.0',
        description='Initial velocity of projectile in m/s'
    )
    
    debug_ballistic_arg = DeclareLaunchArgument(
        'debug_ballistic', default_value='false',
        description='Enable ballistic solver debug output'
    )

    # 获取配置
    gui = LaunchConfiguration('gui')
    projectile_velocity = LaunchConfiguration('projectile_velocity')
    debug_ballistic = LaunchConfiguration('debug_ballistic')

    # 包含 pfa_control 的 bringup
    pfa_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('pfa_control'),
                'launch',
                'bringup.launch.py'
            ])
        ]),
        launch_arguments={
            'gui': gui,
        }.items()
    )

    # 包含弹道解算器
    ballistic_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('pfa_ballistic'),
                'launch',
                'ballistic_solver.launch.py'
            ])
        ]),
        launch_arguments={
            'projectile_velocity': projectile_velocity,
            'debug_output': debug_ballistic,
        }.items()
    )

    # 可选：创建一个简单的目标发布器用于测试
    test_target_publisher = Node(
        package='pfa_ballistic',
        executable='test_target_publisher',
        name='test_target_publisher',
        condition=IfCondition(LaunchConfiguration('test_mode', default='false')),
        output='screen'
    )

    return LaunchDescription([
        gui_arg,
        projectile_velocity_arg,
        debug_ballistic_arg,
        DeclareLaunchArgument('test_mode', default_value='false', 
                             description='Enable test target publisher'),
        
        pfa_control_launch,
        ballistic_launch,
        test_target_publisher,
    ])