from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
# from launch.actions import IncludeLaunchDescription
# from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory("svtrobo_swerve")
    ws_root = os.path.abspath(os.path.join(pkg_share, "..", "..", "..", ".."))

    # 优先用源码里的 params（标定 --write 写的就是这份），避免 install 里还是旧零位
    src_params = os.path.join(
        ws_root, "src", "svtrobo_swerve", "config", "params.yaml"
    )
    share_params = os.path.join(pkg_share, "config", "params.yaml")
    params = src_params if os.path.isfile(src_params) else share_params

    log_path = os.path.join(ws_root, "svtrobo_swerve_debug.log")

    # 看板 HTTP：优先源码 src/web（改完刷新即可），否则用 install 里脚本
    src_web_serve = os.path.join(ws_root, "src", "web", "serve.py")
    install_web_serve = os.path.join(
        get_package_prefix("svtrobo_swerve"),
        "lib",
        "svtrobo_swerve",
        "web_dashboard_server.py",
    )
    web_serve = src_web_serve if os.path.isfile(src_web_serve) else install_web_serve

    # 启用灵巧手时取消下面注释，并取消顶部 IncludeLaunchDescription 相关 import
    # linker_hand_share = get_package_share_directory("linker_hand_ros2_sdk")

    return LaunchDescription([
        DeclareLaunchArgument(
            "web",
            default_value="true",
            description="是否启动车机看板 HTTP（默认 8090）",
        ),
        DeclareLaunchArgument(
            "web_port",
            default_value="8090",
            description="车机看板 HTTP 端口",
        ),
        LogInfo(msg=["svtrobo_swerve params -> ", params]),
        LogInfo(msg=["svtrobo_swerve log    -> ", log_path]),
        LogInfo(msg=["web dashboard serve   -> ", web_serve]),
        # 四转四驱底盘
        Node(
            package="svtrobo_swerve",
            executable="svtrobo_swerve_node",
            name="svtrobo_swerve_node",
            output="screen",
            emulate_tty=True,
            additional_env={"RCUTILS_COLORIZED_OUTPUT": "1"},
            parameters=[params, {"debug_log_path": log_path}],
        ),
        # AiMotor 升降杆（/dev/ttyACM0）
        Node(
            package="svtrobo_swerve",
            executable="lift_state_node",
            name="lift_state_node",
            output="screen",
            emulate_tty=True,
        ),
        # 霍尔竹节升降（默认 /dev/ttyUSB0，话题 /hall_lift/*）— 暂不启用
        # Node(
        #     package="svtrobo_swerve",
        #     executable="hall_rs485_controller_node",
        #     name="hall_rs485_controller_node",
        #     output="screen",
        #     emulate_tty=True,
        # ),
        # 轮毂反馈：转速 / 位置 / 状态（can3）
        Node(
            package="svtrobo_swerve",
            executable="zlac8015d_rpm_node",
            name="zlac8015d_rpm_node",
            output="screen",
            emulate_tty=True,
        ),
        # 升降 / 转向 / 轮毂 汇总故障（中文）
        Node(
            package="svtrobo_swerve",
            executable="system_health_node",
            name="system_health_node",
            output="screen",
            emulate_tty=True,
        ),
        # 转向角反馈（can2）：相对 params.yaml 标定零位
        Node(
            package="svtrobo_swerve",
            executable="steering_position_node",
            name="steering_position_node",
            output="screen",
            emulate_tty=True,
            parameters=[params],
        ),
        # 车机看板 HTTP（静态页；话题仍需另开 rosbridge）
        ExecuteProcess(
            cmd=[
                "python3",
                web_serve,
                "--host",
                "0.0.0.0",
                "--port",
                LaunchConfiguration("web_port"),
            ],
            name="web_dashboard_server",
            output="screen",
            emulate_tty=True,
            condition=IfCondition(LaunchConfiguration("web")),
        ),
        # 舵机 TTL 控制与角度反馈
        # Node(
        #     package="svtrobo_swerve",
        #     executable="servo_feedback.py",
        #     name="vinci_servo_feedback_node",
        #     output="screen",
        #     emulate_tty=True,
        #     parameters=[{
        #         "serial_port": "/dev/ttyACM2",
        #         "baudrate": 9600,
        #         "move_time_ms": 300,
        #         "poll_interval_sec": 0.02,
        #         "servo_ids": [1, 2],
        #     }],
        # ),
        # Linker Hand 灵巧手（默认 can0 / O6 / right）— 暂不启用
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(linker_hand_share, "launch", "linker_hand.launch.py")
        #     ),
        #     launch_arguments={
        #         "hand_type": "right",
        #         "hand_joint": "O6",
        #         "can": "can0",
        #     }.items(),
        # ),
    ])
