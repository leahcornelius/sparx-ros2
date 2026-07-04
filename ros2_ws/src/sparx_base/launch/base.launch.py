from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory("sparx_base")
    config_path = os.path.join(pkg_share, "config", "base.yaml")

    return LaunchDescription([
        Node(
            package="sparx_base",
            executable="base_node",
            name="sparx_base_node",
            output="screen",
            parameters=[config_path],
        )
    ])
