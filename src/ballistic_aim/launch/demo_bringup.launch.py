from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_gimbal = get_package_share_directory('gimbal_control')
    pkg_ballistic = get_package_share_directory('ballistic_aim')

    bringup_gimbal = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gimbal, 'launch', 'bringup.launch.py'))
    )

    solver = Node(package='ballistic_aim', executable='ballistic_solver_node', name='ballistic_solver')
    bridge = Node(package='ballistic_aim', executable='aim_bridge', name='aim_bridge', parameters=[os.path.join(pkg_ballistic,'config','aim_bridge.yaml')])
    demo = Node(package='ballistic_aim', executable='target_demo', name='target_demo')

    rviz_cfg = os.path.join(pkg_ballistic, 'rviz', 'demo.rviz') if os.path.exists(os.path.join(pkg_ballistic, 'rviz', 'demo.rviz')) else None
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rviz_cfg] if rviz_cfg else [])

    return LaunchDescription([
        bringup_gimbal,
        solver,
        bridge,
        demo,
        rviz
    ])
