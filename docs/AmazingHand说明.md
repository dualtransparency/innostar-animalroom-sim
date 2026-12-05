# AmazingHand 双手驱动

ROS 2 包：`amazing_hand`。串口 SCS0009（`rustypot`），供 web/rosbridge 控制。

运行环境：Ubuntu 22.04+，ROS 2 Humble。

**发布端如何发控制、如何订反馈：** 见 [AmazingHand发布控制说明.md](./AmazingHand发布控制说明.md)。

## 依赖

```bash
pip3 install rustypot numpy
```

串口在 `config/amazing_hand.yaml` 中配置 `serial_port`（当前默认 `/dev/ttyACM0`）。勿与升降等其它设备共用同一口。

关节 ID / 左手镜像映射：`src/amazing_hand/amazing_hand/joint_map.py`（节点与 demo 共用）。

## 启动驱动

```bash
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amazing_hand
source install/setup.bash
ros2 launch amazing_hand amazing_hand.launch.py
```

## 无 ROS 手势 demo

源码：`src/amazing_hand/amazing_hand/demo_both.py`

```bash
# 安装后（默认只使能，不动）
ros2 run amazing_hand amazing_hand_demo_both -- --port /dev/ttyACM0

# 需要连续手势时加 --loop
ros2 run amazing_hand amazing_hand_demo_both -- --port /dev/ttyACM0 --loop

# 未 install 时
python3 src/amazing_hand/amazing_hand/demo_both.py --port /dev/ttyACM0
python3 src/amazing_hand/amazing_hand/demo_both.py --port /dev/ttyACM0 --loop
```

**不要与 `amazing_hand_node` 同时占用同一串口。**

## 话题摘要

| 话题 | 方向（相对驱动节点） | 类型 | 说明 |
|------|----------------------|------|------|
| `/amazing_hand/cmd` | 订阅 | `Float64MultiArray` | 目标角（度），长度 16 |
| `/amazing_hand/joint_states` | 发布 | `Float64MultiArray` | 当前角（度），长度 16 |
| `/amazing_hand/speed` | 订阅 | `Float64MultiArray` | 速度：1 或 16 个数 |
| `/amazing_hand/enable` | 订阅 | `Bool` | 力矩使能 |
| `/amazing_hand/gesture` | 订阅 | `String` | 手势名 |

快速试发：

```bash
ros2 topic pub --once /amazing_hand/enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /amazing_hand/gesture std_msgs/msg/String "{data: open}"
ros2 topic echo /amazing_hand/joint_states
```

默认 `auto_enable: true`：启动先读当前位置写入 goal，再使能力矩（锁住不动）；**不会**自动发手势。要动再发 `cmd` / `gesture`。
