#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    # 声明启动参数
    projectile_velocity_arg = DeclareLaunchArgument(
        'projectile_velocity',
        default_value='800.0',
        description='Initial velocity of projectile in m/s'
    )
    
    gravity_arg = DeclareLaunchArgument(
        'gravity',
        default_value='9.81',
        description='Gravity acceleration in m/s²'
    )
    
    barrel_length_arg = DeclareLaunchArgument(
        'barrel_length',
        default_value='0.15',
        description='Barrel length in meters'
    )
    
    debug_output_arg = DeclareLaunchArgument(
        'debug_output',
        default_value='false',
        description='Enable debug output'
    )
    
    use_composition_arg = DeclareLaunchArgument(
        'use_composition',
        default_value='true',
        description='Use component composition'
    )

    # 获取启动配置
    projectile_velocity = LaunchConfiguration('projectile_velocity')
    gravity = LaunchConfiguration('gravity')
    barrel_length = LaunchConfiguration('barrel_length')
    debug_output = LaunchConfiguration('debug_output')
    use_composition = LaunchConfiguration('use_composition')

    # 组件容器方式启动（推荐）
    ballistic_container = ComposableNodeContainer(
        name='ballistic_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='pfa_ballistic',
                plugin='pfa_ballistic::BallisticSolverComponent',
                name='ballistic_solver',
                parameters=[{
                    'projectile_velocity': projectile_velocity,
                    'gravity': gravity,
                    'barrel_length': barrel_length,
                    'barrel_frame': 'barrel',
                    'world_frame': 'world',
                    'debug_output': debug_output,
                }],
                remappings=[
                    # 如果需要重映射话题，可以在这里添加
                ]
            ),
        ],
        output='screen',
    )

    # 独立节点方式启动（备选）
    ballistic_node = Node(
        package='pfa_ballistic',
        executable='ballistic_solver_node',
        name='ballistic_solver',
        parameters=[{
            'projectile_velocity': projectile_velocity,
            'gravity': gravity,
            'barrel_length': barrel_length,
            'barrel_frame': 'barrel',
            'world_frame': 'world',
            'debug_output': debug_output,
        }],
        output='screen'
    )

    return LaunchDescription([
        projectile_velocity_arg,
        gravity_arg,
        barrel_length_arg,
        debug_output_arg,
        use_composition_arg,
        ballistic_container,  # 默认使用组件容器
        # ballistic_node,     # 取消注释以使用独立节点
    ])