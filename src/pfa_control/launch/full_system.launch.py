#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, Command, FindExecutable, PathJoinSubstitution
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
        'projectile_velocity', default_value='30.0',
        description='Initial velocity of projectile in m/s'
    )
    
    debug_ballistic_arg = DeclareLaunchArgument(
        'debug_ballistic', default_value='true',
        description='Enable ballistic solver debug output'
    )
    
    test_mode_arg = DeclareLaunchArgument(
        'test_mode', default_value='true',
        description='Enable test target publisher'
    )

    # 获取配置
    gui = LaunchConfiguration('gui')
    projectile_velocity = LaunchConfiguration('projectile_velocity')
    debug_ballistic = LaunchConfiguration('debug_ballistic')
    test_mode = LaunchConfiguration('test_mode')

    # 机器人描述和控制系统
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ', PathJoinSubstitution([FindPackageShare('pfa_control'), 'urdf', 'pfa_gimbal.urdf.xacro'])
    ])
    robot_description = { 'robot_description': robot_description_content }

    controllers = PathJoinSubstitution([FindPackageShare('pfa_control'), 'config', 'controllers.yaml'])
    rviz_config = PathJoinSubstitution([FindPackageShare('pfa_control'), 'rviz', 'pfa_view.rviz'])

    # ros2_control 节点
    control_node = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=[robot_description, controllers],
        remappings=[('/controller_manager/robot_description', '/robot_description')],
        output='screen')

    # 机器人状态发布器
    state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[robot_description], output='screen')

    # 控制器生成器
    jsb = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'])

    jtc = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager'])

    # 弹道解算器
    ballistic_solver = Node(
        package='pfa_ballistic',
        executable='ballistic_solver_node',
        name='ballistic_solver',
        parameters=[{
            'projectile_velocity': projectile_velocity,
            'gravity': 9.81,
            'barrel_length': 0.15,
            'barrel_frame': 'barrel',
            'world_frame': 'world',
            'debug_output': debug_ballistic,
        }],
        output='screen'
    )

    # 测试目标发布器
    test_target_publisher = Node(
        package='pfa_ballistic',
        executable='test_target_publisher',
        name='test_target_publisher',
        condition=IfCondition(test_mode),
        output='screen'
    )

    # RViz
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', rviz_config], 
        condition=IfCondition(gui),
        output='screen')

    # 事件处理：确保控制器按顺序启动
    delay_jtc_and_ballistic = RegisterEventHandler(
        OnProcessExit(target_action=jsb, on_exit=[jtc, ballistic_solver])
    )
    
    delay_rviz_and_test = RegisterEventHandler(
        OnProcessExit(target_action=jtc, on_exit=[rviz, test_target_publisher])
    )

    return LaunchDescription([
        gui_arg,
        projectile_velocity_arg, 
        debug_ballistic_arg,
        test_mode_arg,
        
        # 核心系统
        control_node,
        state_pub,
        jsb,
        
        # 延迟启动的组件
        delay_jtc_and_ballistic,
        delay_rviz_and_test,
    ])