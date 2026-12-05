# svtrobo_4ws — 四转四驱（独立项目）

与 `svtrobo_ws` **平级**，不在原工作空间里改旧代码。

## 和开源的关系

开源里有 swerve / 四轮转向参考（如社区 swerve controller、`ros2_controllers` 的转向库等），但：

- 官方库偏 Ackermann / 自行车型，不是完整 4 独立舵+4 独立毂
- 没有现成的 **RobStride（can2）+ ZLAC8015D（can3）** 驱动

所以本项目：**运动学按标准 swerve 重写**，电机驱动从你现有工程拷贝并接好。

## 硬件（沿用现车）

| 子系统 | 型号 | 总线 | ID / 口 |
|--------|------|------|---------|
| 转向 FL/FR/RL/RR | RobStride | can2 | 0x65–0x68 |
| 轮毂 前/后 | ZLAC8015D 双通道 | can3 | 节点 1 / 2 |
| AiMotor 升降杆 | Modbus RTU | RS485 | `/dev/ttyACM0` |
| 舵机 | Vinci TTL | 串口 | `/dev/ttyACM2` |

参数零位与方向宏来自原 `chassis_control`。升降 / 反馈 / 舵机节点从原包迁入。

## 控制策略（标准 swerve）

1. `v_i = (vx, vy) + ω × r_i`
2. 两支选优：斜向约 90°（如右前→右后）**只转舵**；接近 180° 掉头才反轮
3. 纯平移四轮共用选支 + 翻支冷却 + 指令低通，避免「先继续右前再倒退」来回切
4. 大转舵时四轮 `min cos(Δθ)` 同比减速；轮速变号有斜率限制

话题仍为 `/svtrobot_cmd`（`geometry_msgs/Twist`）。

## 运行环境（只在 Linux 板端）

本仓库**只在 Linux 机器人板子上编译与运行**（如 `openarm`，**Ubuntu 22.04+**）。Windows / Cursor 本机**不要** `colcon build`，也**不要**让 AI 在本机代编译——改完源码同步到板子后再编。

Python 可执行脚本必须用 **LF** 换行（已配 `.gitattributes`）。若板端出现 `python3\r: 没有那个文件或目录`，在板子上执行：

```bash
sed -i 's/\r$//' src/svtrobo_swerve/teleop/*/*.py src/svtrobo_swerve/scripts/*.py
```

## 编译运行（在板子上）

```bash
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash   # 按你的发行版改
colcon build --packages-select svtrobo_swerve linker_hand_ros2_sdk
source install/setup.bash

# 先停掉旧的 chassis_control / bringup，避免抢 can2/can3 与升降串口
ros2 launch svtrobo_swerve swerve_bringup.launch.py
```

手柄遥控（同一时间只启一种，勿与网页车队抢控）：

```bash
# Logitech F710
ros2 launch svtrobo_swerve f710_teleop.launch.py

# PS2 风格 USB 手柄
ros2 launch svtrobo_swerve ps2_teleop.launch.py

# 多模智控手柄（Wheeltec，USB/2.4G 接收器）
ros2 launch svtrobo_swerve multimode_teleop.launch.py
```

会同时启动：

| 节点 | 作用 |
|------|------|
| `svtrobo_swerve_node` | 四转四驱底盘 |
| `lift_state_node` | AiMotor 升降杆 |
| `zlac8015d_rpm_node` | 轮毂转速反馈 |
| `steering_position_node` | 转向角反馈 |

bringup 里已注释：竹节升降、舵机、`linker_hand`（取消注释即可）。灵巧手也可单独：

```bash
ros2 launch linker_hand_ros2_sdk linker_hand.launch.py hand_type:=right hand_joint:=O6 can:=can0
```

试指令：

```bash
# 底盘
ros2 topic pub --once /svtrobot_cmd geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# AiMotor 升降杆：[方向, 速度]  方向 1升 / -1降 / 0停，速度 1~6000
ros2 topic pub --once /lift_control_cmd std_msgs/msg/Int32MultiArray "{data: [1, 1000]}"
```

日志：工作空间根目录 `svtrobo_swerve_debug.log`。升降协议见 `docs/`。

## 转向零位快速标定

先停掉 `svtrobo_swerve` / bringup（否则抢 CAN、无法手拧）：

```bash
ros2 run svtrobo_swerve steering_zero_calibrator -- --write \
  ~/svtrobo_4ws/src/svtrobo_swerve/config/params.yaml
```

手拧到正确姿态，看到 `[WRITE OK]` 后 Ctrl+C。

launch 已优先读取 **源码** `src/svtrobo_swerve/config/params.yaml`（标定写的就是这份），一般**不必**为零位再 build；改 C++ 才需要：

```bash
# 仅改了 params 时直接重启即可
ros2 launch svtrobo_swerve swerve_bringup.launch.py

# 改过代码时
colcon build --packages-select svtrobo_swerve && source install/setup.bash
ros2 launch svtrobo_swerve swerve_bringup.launch.py
```

启动日志会打印 `calib zeros (params)` 和 `mech now`，两者应接近你拧好的角度。

## 网页车队管理（主控）

根目录 `web/`：支持 **全体** / **点选单车** 控制，发布 `/svtrobot_cmd`。

```bash
# 全体：主控 rosbridge；单车：每台车自己的 rosbridge
sudo apt install ros-humble-rosbridge-suite
source /opt/ros/humble/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090

python3 web/serve.py
# 浏览器 http://主控IP:8080 ，改 config.json 车辆 IP
```

- 点车辆卡片 → 连 `ws://该车IP:9090` 单控；点「全体」→ 主控广播  
- 单车要真正互不影响：车上 `export ROS_LOCALHOST_ONLY=1` 后再 launch bringup + rosbridge（否则同 DOMAIN 仍可能互相收到）

## 目录

```
svtrobo_4ws/
  web/                       # 车队管理页（主控发 cmd）
  src/svtrobo_swerve/
    include/svtrobo_swerve/
    src/                     # swerve + 升降 + 转速/转角反馈
    scripts/servo_feedback.py
    teleop/f710/             # F710 遥控（独立子目录）
    teleop/ps2/              # PS2 风格 USB 遥控
    teleop/multimode/        # 多模智控手柄（Wheeltec USB/2.4G）
    config/params.yaml
    launch/swerve_bringup.launch.py
  src/linker_hand_ros2_sdk/  # Linker Hand 灵巧手 SDK
  src/amazing_hand/          # AmazingHand 双手（SCS0009；含 demo_both）
  docs/
  README.md
```

## 注意

- **只在 Linux 板端 `colcon build`**；Windows / 本机开发机不编译
- **不要**与旧 `chassis_control` 同时跑（同一 CAN / 同一升降串口）
- 零位不对时只改 `config/params.yaml` 四个 `*_motor_start_angle`
- 轮向反了改 `wheel.*_direction` 后重新编译不是必须（参数可运行时加载，改 yaml + 重启 launch 即可）
- 舵机依赖 `python3-serial`（`sudo apt install python3-serial`）
- PS2 遥控走 `/dev/input/js*`（USB WirelessGamepad）；先 `ls /dev/input/by-id/` 确认设备
