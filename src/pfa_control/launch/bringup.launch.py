#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gui = LaunchConfiguration('gui', default='true')

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ', PathJoinSubstitution([FindPackageShare('pfa_control'), 'urdf', 'pfa_gimbal.urdf.xacro'])
    ])
    robot_description = { 'robot_description': robot_description_content }

    controllers = PathJoinSubstitution([FindPackageShare('pfa_control'), 'config', 'controllers.yaml'])
    rviz_config = PathJoinSubstitution([FindPackageShare('pfa_control'), 'rviz', 'pfa_view.rviz'])

    control_node = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=[robot_description, controllers],
        remappings=[('/controller_manager/robot_description', '/robot_description')],
        output='screen')

    state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[robot_description], output='screen')

    jsb = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'])

    jtc = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager'])

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', rviz_config], condition=IfCondition(gui))

    delay_jtc = RegisterEventHandler(
        OnProcessExit(target_action=jsb, on_exit=[jtc, rviz])
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        control_node,
        state_pub,
        jsb,
        delay_jtc,
    ])
