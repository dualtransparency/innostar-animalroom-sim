import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """
    启动多模智控手柄（USB / 2.4G）遥控节点。

    优先使用源码 teleop/multimode/config/multimode_teleop.yaml。
    """
    pkg_share = get_package_share_directory("svtrobo_swerve")
    config_file = os.path.join(
        pkg_share, "teleop", "multimode", "config", "multimode_teleop.yaml"
    )

    parts = os.path.normpath(pkg_share).split(os.sep)
    if "install" in parts:
        idx = parts.index("install")
        src_base = os.sep.join(parts[:idx] + ["src", "svtrobo_swerve"])
        src_config = os.path.join(
            src_base, "teleop", "multimode", "config", "multimode_teleop.yaml"
        )
        if os.path.isfile(src_config):
            config_file = src_config

    node = Node(
        package="svtrobo_swerve",
        executable="multimode_teleop_node.py",
        name="multimode_teleop_node",
        output="screen",
        parameters=[config_file],
    )

    return LaunchDescription([node])
