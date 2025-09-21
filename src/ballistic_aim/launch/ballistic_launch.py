from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    solver = Node(
        package='ballistic_aim',
        executable='ballistic_solver_node',
        name='ballistic_solver'
    )

    ld.add_action(solver)
    return ld