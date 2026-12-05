import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("amazing_hand")
    config_file = os.path.join(pkg_share, "config", "amazing_hand.yaml")

    parts = os.path.normpath(pkg_share).split(os.sep)
    if "install" in parts:
        idx = parts.index("install")
        src_config = os.sep.join(
            parts[:idx] + ["src", "amazing_hand", "config", "amazing_hand.yaml"]
        )
        if os.path.isfile(src_config):
            config_file = src_config

    node = Node(
        package="amazing_hand",
        executable="amazing_hand_node",
        name="amazing_hand_node",
        output="screen",
        parameters=[config_file],
    )
    return LaunchDescription([node])
