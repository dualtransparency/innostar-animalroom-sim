# ZLAC8015D / 底盘故障话题

节点：`zlac8015d_rpm_node`、`system_health_node`（在 `swerve_bringup` 里）

## 订阅前必做（否则一个话题都看不到）

这些话题**只有 bringup 在跑时才存在**。launch 终端要一直开着；`echo` 必须在**另一个终端**。

```bash
# ===== 终端 1：启动并保持运行 =====
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch svtrobo_swerve swerve_bringup.launch.py
# 应看到：轮毂状态话题已就绪 / /all_hub_status 发布中 ...
```

```bash
# ===== 终端 2：订阅（先 source，再确认图里有话题）=====
source ~/svtrobo_4ws/install/setup.bash

# DOMAIN 空 = 默认 0。两终端都空就已经一致，不必改全局。
# 只有一边设了数字、另一边空时才会对不上，例如都显式写成：
#   export ROS_DOMAIN_ID=0
echo "DOMAIN=${ROS_DOMAIN_ID:-0}"

ros2 node list
ros2 topic list | grep -E 'hub|wheel_position|robot_fault'
```

若 `node list` 里没有 `zlac8015d_rpm_node`：终端 1 的 launch 没在跑，或已退出——与 DOMAIN 无关。  
两终端 DOMAIN 都空时，**不要**去改系统全局 ROS_DOMAIN_ID。

有话题后再订阅：

```bash
ros2 topic echo /robot_fault_name
ros2 topic echo /all_hub_status
ros2 topic echo /all_wheel_position
ros2 topic echo /all_hub_fault_name
```

---

## `/robot_fault_name`（优先看这个）

类型：`std_msgs/String`  
汇总 **升降 / 转向 / 轮毂** 是否正常。约 2Hz 重发。

示例：

```text
升降:正常 | 转向:正常 | 轮毂:正常
升降:故障(串口打开失败:/dev/ttyACM0) | 转向:正常 | 轮毂:正常
升降:正常 | 转向:故障(缺反馈 前左,查can2) | 轮毂:正常
升降:正常 | 转向:正常 | 轮毂:驱动故障(前桥失败,后桥正常)
升降:正常 | 转向:正常 | 轮毂:前桥 左:欠压|右:欠压; 后桥 无故障
```

---

## `/all_wheel_position`（独立）

类型：`std_msgs/Float64MultiArray`，单位 counts  
顺序：`[前左, 前右, 后左, 后右]`

---

## `/all_hub_status`（轮毂数值）

类型：`std_msgs/Float64MultiArray`

| 下标 | 含义 | 单位 |
|------|------|------|
| 0–3 | 四轮电机温度 | °C |
| 4–5 | 前后桥驱动器温度 | °C |
| 6–7 | 前后桥母线电压 | V |
| 8–11 | 四轮电流 | A |
| 12–13 | 前后桥故障码 | — |

launch 里约每 5 秒会打：`/all_hub_status 发布中 V=[...]`。能看到这行 = 节点在发；若 `echo` 仍无数据，查终端 2 的 `topic list` / `ROS_DOMAIN_ID`。

---

## `/all_hub_fault_name`（仅轮毂驱动器中文码）

类型：`std_msgs/String`  
例：`前桥 左:欠压|右:欠压; 后桥 无故障`

常用码：`欠压 0x0002` / `过压 0x0001` / `过流 0x0004` / `过载 0x0008` / `电机超温 0x0400` / `驱动器过温 0x1000`

---

## 车机看板（`src/web`）

浏览器订阅上述话题（经 rosbridge）。背景图：`src/web/images/image.png`。

```bash
# 终端 A：底盘 + 车机看板 HTTP（默认 http://板子IP:8090/）
source /opt/ros/humble/setup.bash
source ~/svtrobo_4ws/install/setup.bash
ros2 launch svtrobo_swerve swerve_bringup.launch.py
# 不启看板: web:=false ；改端口: web_port:=8090

# 终端 B：rosbridge（页面订阅话题仍需要）
source /opt/ros/humble/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090

# 浏览器打开 http://板子IP:8090/
# 远端车：地址栏改 ws://板子IP:9090 或 ?ws=ws://板子IP:9090
```

| 话题 | 用途 |
|------|------|
| `/robot_fault_name` | 升降/转向/轮毂汇总 |
| `/all_hub_status` | 温/压/流 |
| `/all_wheel_position` | 轮胎 SVG 转动 |
| `/all_steering_angles` | 舵角相对标定零位（`params.yaml` 的 `*_motor_start_angle`），`wrap_to_pi(raw-zero)`，rad→°；正前≈0° |
| `/all_hub_fault_name` | 前后桥故障卡片 |
| `/svtrobot_cmd` | Vx / Vy / Wz |
| `/teleop_speed_scale` | 手柄速度档（需 teleop launch） |
