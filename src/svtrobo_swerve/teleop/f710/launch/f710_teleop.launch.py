import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """
    启动 F710 手柄遥控节点。

    优先使用源码目录 teleop/f710/config/f710_teleop.yaml（改完即生效），
    不存在时再用安装目录的配置。
    """
    pkg_share = get_package_share_directory("svtrobo_swerve")
    config_file = os.path.join(
        pkg_share, "teleop", "f710", "config", "f710_teleop.yaml"
    )

    parts = os.path.normpath(pkg_share).split(os.sep)
    if "install" in parts:
        idx = parts.index("install")
        src_base = os.sep.join(parts[:idx] + ["src", "svtrobo_swerve"])
        src_config = os.path.join(
            src_base, "teleop", "f710", "config", "f710_teleop.yaml"
        )
        if os.path.isfile(src_config):
            config_file = src_config

    f710_node = Node(
        package="svtrobo_swerve",
        executable="f710_teleop_node.py",
        name="f710_teleop_node",
        output="screen",
        parameters=[config_file],
    )

    return LaunchDescription([f710_node])
