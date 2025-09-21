#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, Command, FindExecutable, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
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
    
    camera_params_file_arg = DeclareLaunchArgument(
        'camera_params_file', 
        default_value=PathJoinSubstitution([FindPackageShare('hik_camera'), 'config', 'camera_params.yaml']),
        description='Path to camera parameters file'
    )
    
    auto_aim_params_file_arg = DeclareLaunchArgument(
        'auto_aim_params_file',
        default_value=PathJoinSubstitution([FindPackageShare('pfa_control'), 'config', 'auto_aim_params.yaml']),
        description='Path to auto aim (detector/tracker) parameters file'
    )
    
    camera_info_url_arg = DeclareLaunchArgument(
        'camera_info_url',
        default_value='package://hik_camera/config/camera_info.yaml',
        description='Camera info URL'
    )
    
    use_sensor_data_qos_arg = DeclareLaunchArgument(
        'use_sensor_data_qos', default_value='false',
        description='Use sensor data QoS'
    )

    # 获取配置
    gui = LaunchConfiguration('gui')
    projectile_velocity = LaunchConfiguration('projectile_velocity')
    debug_ballistic = LaunchConfiguration('debug_ballistic')
    camera_params_file = LaunchConfiguration('camera_params_file')
    camera_info_url = LaunchConfiguration('camera_info_url')
    use_sensor_data_qos = LaunchConfiguration('use_sensor_data_qos')
    auto_aim_params_file = LaunchConfiguration('auto_aim_params_file')

    # 机器人描述和控制系统
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ', PathJoinSubstitution([FindPackageShare('pfa_control'), 'urdf', 'pfa_gimbal.urdf.xacro'])
    ])
    robot_description = { 'robot_description': robot_description_content }

    controllers = PathJoinSubstitution([FindPackageShare('pfa_control'), 'config', 'controllers.yaml'])
    rviz_config = PathJoinSubstitution([FindPackageShare('pfa_control'), 'rviz', 'pfa_view.rviz'])

    # ====== 核心控制系统 ======
    
    # ros2_control 节点
    control_node = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=[robot_description, controllers],
        remappings=[('/controller_manager/robot_description', '/robot_description')],
        output='screen')

    # 机器人状态发布器
    state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[robot_description, {'publish_frequency': 1000.0}], output='screen')

    # 控制器生成器
    jsb = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'])

    jtc = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager'])

    # ====== 视觉系统 ======
    
    # 海康相机节点
    hik_camera_node = Node(
        package='hik_camera',
        executable='hik_camera_node',
        output='screen',
        emulate_tty=True,
        parameters=[camera_params_file, {
            'camera_info_url': camera_info_url,
            'use_sensor_data_qos': use_sensor_data_qos,
        }],
    )

    # 装甲板检测器和追踪器容器
    vision_container = ComposableNodeContainer(
        name='vision_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='armor_detector',
                plugin='rm_auto_aim::ArmorDetectorNode',
                name='armor_detector',
                parameters=[auto_aim_params_file],
                extra_arguments=[{'use_intra_process_comms': True}]
            ),
        ],
        output='screen',
        emulate_tty=True,
    )
    
    # 装甲板追踪器节点
    armor_tracker_node = Node(
        package='armor_tracker',
        executable='armor_tracker_node',
        output='screen',
        emulate_tty=True,
        parameters=[auto_aim_params_file],
    )

    # ====== 弹道解算系统 ======
    
    # 弹道解算器容器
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
                parameters=[auto_aim_params_file],
            ),
        ],
        output='screen',
    )

    # ====== 可视化 ======
    
    # RViz
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', rviz_config], 
        condition=IfCondition(gui),
        output='screen')

    # ====== 启动顺序控制 ======
    
    # 第一阶段：启动控制器
    delay_jtc = RegisterEventHandler(
        OnProcessExit(target_action=jsb, on_exit=[jtc])
    )
    
    # 第二阶段：控制器就绪后启动视觉系统
    delay_vision_system = RegisterEventHandler(
        OnProcessExit(target_action=jtc, on_exit=[
            hik_camera_node,
            vision_container,
        ])
    )
    
    # 第三阶段：延迟启动追踪器和弹道解算器
    delay_tracker_and_ballistic = TimerAction(
        period=3.0,
        actions=[
            armor_tracker_node,
            ballistic_container,
        ]
    )
    
    # 第四阶段：延迟启动RViz
    delay_rviz = TimerAction(
        period=4.0,
        actions=[rviz]
    )

    return LaunchDescription([
        # 启动参数
        gui_arg,
        projectile_velocity_arg, 
        debug_ballistic_arg,
        camera_params_file_arg,
    camera_info_url_arg,
    auto_aim_params_file_arg,
        use_sensor_data_qos_arg,
        
        # 核心控制系统
        control_node,
        state_pub,
        jsb,
        
        # 启动序列
        delay_jtc,
        delay_vision_system,
        delay_tracker_and_ballistic,
        delay_rviz,
    ])