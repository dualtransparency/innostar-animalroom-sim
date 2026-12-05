"""Official chassis, lift and F710 nodes, with a shared stop-on-exit lifecycle."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('svtrobo_swerve'))
    workspace = share.parents[3]
    source = workspace / 'src/svtrobo_swerve'
    config_root = source if (source / 'config/params.yaml').is_file() else share
    params = str(config_root / 'config/params.yaml')
    profile = str(config_root / 'config/manual_base.yaml')
    f710 = str(config_root / 'teleop/f710/config/f710_teleop.yaml')
    state_dir = Path.home() / '.local/state/svtrobo'
    state_dir.mkdir(parents=True, exist_ok=True)
    nodes = [
        Node(package='svtrobo_swerve', executable='svtrobo_swerve_node',
             name='svtrobo_swerve_node', parameters=[params, profile,
             {'debug_log_path': str(state_dir / 'swerve.log')}], output='screen'),
        Node(package='svtrobo_swerve', executable='lift_state_node',
             name='lift_state_node', output='screen'),
        Node(package='svtrobo_swerve', executable='steering_position_node',
             parameters=[params], output='screen'),
        Node(package='svtrobo_swerve', executable='zlac8015d_rpm_node', output='screen'),
        Node(package='svtrobo_swerve', executable='system_health_node', output='screen'),
        Node(package='svtrobo_swerve', executable='f710_teleop_node.py',
             name='f710_teleop_node', parameters=[f710, profile], output='screen'),
        Node(package='svtrobo_swerve', executable='base_session_guard.py',
             name='manual_session_guard', parameters=[profile], output='screen'),
    ]
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason='A chassis session node exited'))],
    )) for node in nodes]
    return LaunchDescription(handlers + nodes)
