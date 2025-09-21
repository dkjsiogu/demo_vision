from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('ballistic_aim')
    config = os.path.join(pkg_share, 'config', 'aim_bridge.yaml')

    bridge = Node(
        package='ballistic_aim',
        executable='aim_bridge',
        name='aim_bridge',
        parameters=[config]
    )

    return LaunchDescription([bridge])
