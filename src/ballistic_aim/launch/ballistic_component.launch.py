from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    container = ComposableNodeContainer(
        name='ballistic_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='ballistic_aim',
                plugin='ballistic_aim_pkg::BallisticSolver',
                name='ballistic_solver'
            )
        ],
        output='screen'
    )

    return LaunchDescription([container])
