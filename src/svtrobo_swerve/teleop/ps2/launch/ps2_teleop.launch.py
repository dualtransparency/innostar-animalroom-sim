import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """
    启动 PS2 风格 USB 无线手柄遥控（/dev/input/js*）。

    优先使用源码 teleop/ps2/config/ps2_teleop.yaml。
    """
    pkg_share = get_package_share_directory("svtrobo_swerve")
    config_file = os.path.join(
        pkg_share, "teleop", "ps2", "config", "ps2_teleop.yaml"
    )

    parts = os.path.normpath(pkg_share).split(os.sep)
    if "install" in parts:
        idx = parts.index("install")
        src_base = os.sep.join(parts[:idx] + ["src", "svtrobo_swerve"])
        src_config = os.path.join(
            src_base, "teleop", "ps2", "config", "ps2_teleop.yaml"
        )
        if os.path.isfile(src_config):
            config_file = src_config

    node = Node(
        package="svtrobo_swerve",
        executable="ps2_teleop_node.py",
        name="ps2_teleop_node",
        output="screen",
        parameters=[config_file],
    )

    return LaunchDescription([node])
