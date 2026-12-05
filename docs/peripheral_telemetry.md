# 本机只读关节与感知采集

更新：2026-10-16。此文描述已部署接口，不代表已完成整机数字孪生或机械臂实机控制。用户要求暂缓 MuJoCo；现有立柱/双臂和独立 O6 模型没有底盘，仿真窗口已关闭，不加入开机启动。

晚间需求更新：用户要求后续将底盘、升降、双臂、双手合在一个整机场景，不再使用独立臂/手窗口。数据接口保持本文定义；整机模型缺项及新 MoveIt 参考代码梳理见 [arm_planning_integration.md](arm_planning_integration.md)。

## 当前硬件

| 设备 | 本机绑定 | 检查结果 |
|---|---|---|
| 左臂 7 轴、左 O6 | can0；手 ID 0x28 | 电机全部回复，手部六路故障码全 0 |
| 右臂 7 轴、右 O6 | can1；手 ID 0x27 | 断线维修后 J2 恢复，电机全部回复，手部六路故障码全 0 |
| SEN0492 ×4 | RainbowLink RS485 通道 A / USB 接口 00 | 修复红色供电线后，四个地址均回复 |
| ZED 2i | UVC video-index0；配对 HID 序列号 37220230 | 1344×376 双目拼接，约 15 fps，当前 USB 480 Mbps |

检查仅查询状态，未使能、回零、清故障或发送臂/手目标。臂电机状态高半字节均为 0；温度、速度和力矩反馈按实测编码范围解析。J3/J4 的实际 VMAX=10，不能沿用旧 SDK 的 8。O6 电流和版本仍无已验证读取，不能显示为 0 或正常。

### 测距

稳定串口：`/dev/serial/by-id/usb-wch.cn_USB_Quad_Serial_0123456789-if00`，当前为 ttyACM1，115200 / 8N1。程序核对 WCH 1a86:55d5、序列号、接口号后才发送查询，不会探测升降使用的 ttyACM0。

旧仓库地址：前 0x51、右 0x52、后 0x53、左 0x54；本次没有改地址。四个物理方向仍需要遮挡/目标物测试确认，不仅凭旧配置推断安装位置。RainbowLink 是一组 RS485、一组 RS232、两组 TTL，不是四路 RS485。

读协议仅支持功能码 03、距离寄存器 0034 和状态寄存器 0035，检查长度、CRC、地址和功能码。状态 0 且距离在 40–4000 mm 内才标记有效；失败保留原始值及原因，`distance_m=null`。距离与状态按顺序分别查询，不是硬件同步采样。

18:10 的 8 秒连续验证共收到 40 组：前/右均 40 次有效；后 4 次有效、36 次 signal_fail；左 12 次有效、28 次 signal_fail。故障码 2 是传感器报告信号不足，不等于串口不通。还需检查测距头遮挡、目标表面/距离和测量模式；未擅自写入模式或标定值。这些数据尚未接入避障或运动放行判断。

协议依据：[SEN0492 官方寄存器与状态说明](https://wiki.dfrobot.com/sen0492/docs/21034)、[RainbowLink 官方说明](https://wiki.dfrobot.com/tel0185/)。

### 相机

固定视频路径：`/dev/v4l/by-id/usb-Technologies__Inc._ZED_2i_OV0001-video-index0`。UVC 的 OV0001 不是可靠的独立序列号，程序另外要求主机只存在一台对应 ZED，并核对 HID 37220230；旧仓库 37593173 不用于本机。

原始 UVC 每眼图像 672×376，未校正，采集进程不计算深度。左右图来自同一拼接帧，ROS 两侧消息共用主机接收时间戳；这不意味着与 CAN/测距硬件同步。后续已增加独立 HID IMU 采集（见本文后文）；2026-11-29 的 CPU 双目深度显示扩展见本文末尾，原始 UVC 接口保持不变。

主机只发现 Intel 显卡，没有兼容的 NVIDIA/CUDA 环境，未安装 ZED SDK。UVC 内核驱动已正常工作，原先设备完全不枚举不能用缺少 SDK 解释。当前已获得真实左右图像。[官方允许不使用 SDK 读取 UVC 双目图像](https://support.stereolabs.com/articles/7166665108-can-i-use-the-zed-without-cuda)；[SDK 对 NVIDIA GPU/CUDA 的要求](https://docs.stereolabs.com/docs/development/zed-sdk/linux)仍需满足，才能恢复对应 SDK 功能。

## 自启动与接口

三个独立 systemd 单元已安装、enabled、实测运行：

- `svtrobo-upper-body-telemetry.service`：核对 USB 物理位置 `1-4.4.1:1.0` 和通道身份，配置 DOWN 状态的 can0/1 为 CAN-FD 1M/5M，再采集反馈；只发审计过的读报文。UP 接口速率异常或 BUS-OFF 时拒绝重置。
- `svtrobo-distance-telemetry.service`：四向距离与状态，正常约 5 Hz。
- `svtrobo-zed-telemetry.service`：UVC 双目图像，当前约 15 fps。

采集服务失败可重试，设备出现后按固定身份恢复。它们不启动底盘/机械臂/手部运动驱动，不订阅控制话题。底盘保留原自启动与故障退出策略，独立管理；不因为感知恢复而重启底盘。

ROS_DOMAIN_ID=0、ROS_LOCALHOST_ONLY=1：

| ROS 话题 | 类型 | 内容 |
|---|---|---|
| `/svtrobo/telemetry/joint_states` | sensor_msgs/JointState | 有效的 14 臂关节 + 12 手主动通道位置 |
| `/svtrobo/telemetry/upper_body_status` | std_msgs/String，JSON | 电机状态、温度、编码范围、手原始值、独立时间戳/有效性 |
| `/svtrobo/telemetry/distance_status` | std_msgs/String，JSON | 四向测距原始值、有效距离、状态码 |
| `/svtrobo/telemetry/zed_status` | std_msgs/String，JSON | 设备身份、分辨率、帧率、帧序号/时间戳、功能边界 |
| `/svtrobo/telemetry/zed/left/image_raw/compressed` | sensor_msgs/CompressedImage | 左图 JPEG，sensor-data QoS |
| `/svtrobo/telemetry/zed/right/image_raw/compressed` | sensor_msgs/CompressedImage | 右图 JPEG，sensor-data QoS |

臂关节位置采用旧驱动的同名映射，尚未逐轴确认物理零位/方向。O6 原始 0–255 值按旧 SDK 换算弧度，属于估计，尚未实物标定。坐标外参未确认，不发布臆造的 TF、相机标定或世界位置。

最近状态位于 RAM 目录 `/run/svtrobo-telemetry/{upper_body,distance,zed}.json`，包含本次 boot_id、monotonic_ns、online 等。消费者必须检查当前启动 ID、时效和各项 valid，不能只看文件存在。建议超过 0.5 秒不更新即视为过期。相机 JPEG 仅保留左右各两个轮换文件；按 zed.json 的路径及 SHA256 一致性读取，若不一致应重新读取，避免图像与元数据错配。ROS 图像成对时间戳优先用于采集。

这是实时采集接口，尚未开启完整数据集落盘、硬件同步、训练数据标注或避障。RAM 最新帧不随重启保留；验证报告和少量样图保存在工程 log/。

## 部署和查看

独立 Python/系统服务脚本无需 colcon。当前已安装；正常重启不需要手动运行下面的安装命令。

```bash
cd ~/svtrobo_4ws
# 更新采集服务配置时使用；不启动任何运动驱动
sudo /usr/bin/python3 scripts/install_telemetry_autostart.py --start
systemctl status svtrobo-upper-body-telemetry.service svtrobo-distance-telemetry.service svtrobo-zed-telemetry.service --no-pager
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0
ros2 topic echo /svtrobo/telemetry/distance_status --once
```

串口/相机服务拥有设备，单次诊断前应先停对应采集服务，避免两个读取程序争用。停止采集不等于硬件断电。维护 CAN 接线仍需按硬件流程断电。

## 验证与待办

- `log/upper_body_inspection_20261016.json`：维修后单次只读查询。
- `log/distance_inspection_20261016_after_power_fix.json`：供电修复后的四地址回复。
- `log/zed2i_capture_validation_20261016.json`：60 帧实际采集，约 14.45 fps。
- `log/telemetry_integration_20261016.json`：8 秒 ROS 接口验证；72 组关节消息、40 组测距、120 对左右图像相同时间戳。

未执行整机重启验证；不把 enabled 等同于已经验证全部冷启动。下一次开机应看服务状态及实际帧是否持续更新。

后续优先：定位 CAN 集线器断连原因、改善后/左测距有效率、恢复 USB 3 相机链路，再处理实际臂/手驱动启动副作用和零位/方向验证。完整带底盘模型、双向门控控制、MoveIt/臂章集成按用户安排后续进行。

## 2026-10-19：底盘反馈里程计

新增独立服务 `svtrobo-wheel-odometry.service`。它只接收已有 can2/can3 回复，没有 CAN 发送接口，不发布运动命令，不启动或重启底盘、机械臂控制服务。数据不足时保持无效，不用命令代替反馈。

输出 `/wheel/odometry`（nav_msgs/Odometry）、`/svtrobo/odometry/status`（JSON）及 `/run/svtrobo-telemetry/wheel_odometry.json`。前者仅在反馈有效时发布，后者持续报告有效性、来源时间、轮速、舵角、残差、缺帧计数、配置和session_id。未发布TF，也不占用未来融合定位的`/odom`话题。

`x_m/y_m`是本次服务起点坐标系中的位置，`yaw_rad`是累计航向，`path_m`是车身中心累计平移路径。前进再后退会增加path，但位移可以回零；纯旋转不增加平移路径。每次服务启动产生新session并重新设定相对起点。坐标采用前+x、左+y、逆时针+yaw，单位米/弧度；轮里程计会漂移，不是世界绝对定位。参考ROS官方[REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)与[REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)。

实际映射与计算：

- 前桥CH1是FR、CH2是FL；后桥CH1是RL、CH2是RR。原始0.1RPM顺序转成物理FL/FR/RL/RR为`[frontCH2,-frontCH1,-rearCH1,-rearCH2]/10`。不能按旧ROS轮速话题名称直接配舵角。
- can2只接受转舵type2设备反馈；角度按原驱动公式解码后减本机标定零位。不会把其他参数回复当新角度。
- 使用内核接收时间，拒绝本地回显、过期和重复帧；四轮速度须完整刷新后才积分。无轮速阈值归零，也不加安全监视器的0.1RPM保守余量。
- 从整机URDF取四轮XY为`(±0.175,±0.175)m`，轴距/轮距0.350m。原控制代码的`chassis_radius=0.0875`不用于这里，也没有修改它。CAD几何尚待实测核对。
- 将四轮实际滚动速度和舵角分解为平面速度，最小二乘求车身vx/vy/wz，再按SE(2)积分。残差用于发现轮间不一致；共同打滑无法仅靠车轮反馈识别。
- 轮周长暂用params.yaml的0.647m。6064编码器计数另行记录，未经证明的每圈计数比例没有硬编码进里程计算。
- 缺帧/时钟异常/反馈故障会断开积分。恢复后从新的有效样本重新接续，不补算未知区间；`coverage_complete=False`表明全程有缺失。新的单次测试可用期间gap_count是否变化独立判定完整性。
- ROS协方差目前为保守工程占位值，未经统计标定；消费者还须检查status中的有效性和session。

### 十字键动作记录和地面标定

新物理十字键动作自动创建`log/wheel_odometry/<时间_方向_请求>/`，含原始反馈样本、命令参考及`trial.json`。启动采集时已经在执行的动作不补记为完整测试。报告将计划位移、F710已发送速度的积分、独立反馈估计分开；前两者都不是地面真值。掉帧、跨session、取消或未完成的动作不能用于标定。

地面标记方法：在底盘中心线前后各选一个点，距中心等远，初始间距为L。静止时用垂线将两个点分别投影到地面；移动后再标两点。沿初始前后/左右基准量出前点`fx,fy`、后点`rx,ry`，所有值采用前正、左正，单位米。中心位移`dx=(fx+rx)/2, dy=(fy+ry)/2`；车身转角`atan2(fy-ry,L+fx-rx)`；行进方向`atan2(dy,dx)`。仅测两条无方向的路程不能确定转角。函数`odometry_trials.ground_from_markers()`还检查两点间距的一致性。

```bash
cd ~/svtrobo_4ws
# 录入一个已完成动作的外部实测值（例子，不代表实测结果）
python3 scripts/odometry_trials.py measure /绝对路径/trial.json \
  --dx-m 0.28 --dy-m 0.002 --source '地面标记与卷尺' \
  --measurements log/wheel_odometry/measurements.json

# 至少3次拟合样本+事先选定的2次独立验证；计划距离不参与拟合
python3 scripts/odometry_trials.py fit /绝对路径/各次trial.json \
  --measurements log/wheel_odometry/measurements.json \
  --holdout 独立验证请求ID1 独立验证请求ID2
```

拟合只产生全局平移比例候选，保留每次外测值、残差和独立验证误差。`translation_scale`只修正输出x/y/path/vx/vy，原始轮速、yaw/wz和驱动参数不改。二次标定的乘数乘在当前配置比例上，不能直接覆盖。应用工具`apply_odometry_calibration.py`默认预览；`--apply`仅在输入身份、四方向覆盖和验证误差合格且无动作执行时备份/原子更新里程计配置。仍需单独重启只读里程计服务后生效。自下文的距离闭环启用后，该输出也是组合动作的距离反馈；修改标定会影响下一次组合动作的停车位置，必须在没有动作时完成配置及观测服务更新，再单独验证，不能把它当作纯显示比例随意修改。

安装/查看（独立脚本无需编译或重启运动服务）：

```bash
cd ~/svtrobo_4ws
sudo python3 scripts/install_wheel_odometry.py --start
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
ros2 topic echo /wheel/odometry --once
python3 -m json.tool /run/svtrobo-telemetry/wheel_odometry.json
```

### 首次地面测量与 IMU 调查（2026-10-19）

17:37 的上方向动作 `41738dc8-474c-4a6a-884a-1301b9f12b0e` 记录完整：516 个有效样本、期间无缺帧，计划前进 30 cm、命令积分 29.94 cm；车轮反馈估计前进 26.79 cm、右偏 0.065 cm、顺时针转角 0.209°。这些是轮反馈估计，不是外部真值。

用户选择前后测距传感器镜头的垂线地面点，间距 34.5 cm，测得两点各自起终点直线距离 24.5 cm 与 27 cm，另报告约 1–2° 的角度差但角度基准尚不明确。两长度平均为 25.75 cm；只有轨迹接近平行、测点关于车身中心近似对称时，才可近似代表中心位移。不能用两条长度唯一恢复转角，也不能把未测横向分量填零。观测保存在该试验目录的 `operator_observation_provisional.json`，不纳入标定集，不修改系数或驱动参数。

本次检查相机已恢复 USB 5000 Mbps，UVC 约 15 fps，HID 序列号仍为 37220230；现有服务 `imu_acquired=false`。官方 [zed-open-capture](https://github.com/stereolabs/zed-open-capture) 支持无 CUDA 的独立 HID IMU 采集。本机旧文件 `/home/openarm/svtrobo_ws/src/camera_driver/camera_driver/zed_imu.py` 也有纯 Python 实现，但不宜原样启动：需修正环境字段偏移，检查 ROS 单位、线程启动顺序，并补齐设备身份、独占访问、有效性和时钟处理。

本次仅检查代码与设备枚举，没有打开 HID 或启动 IMU 流。后续可独立做静止采样，保存原始设备 ticks 和主机 monotonic 时间，检查陀螺零偏、重力方向、时间连续性及相机到车身的安装旋转，再与轮速融合。[官方传感器数据说明](https://docs.stereolabs.com/docs/development/zed-sdk/modules/sensors)中的加速度含重力；其单位与陀螺 deg/s 等需转换后使用。重力约束俯仰/横滚，不能独立约束水平航向；暂不以加速度双积分替代平移里程，也不将未标定的磁力计当航向真值。启流与保活需发送相机 HID feature report，属于传感器配置，不是完全被动监听；无需重置视频或触及机器人运动接口。

### 后续：距离差诊断与轮速／IMU 对照

首次前进记录的离线重构见同试验目录 `command_feedback_diagnosis.json`。从已发布命令积分 29.941 cm，经过源码中的 0.02 m/s 死区后约 29.079 cm，再经过整数 RPM 向零截断后约 27.087 cm；轮反馈为 26.793 cm。两项软件处理可解释约 90.7% 的命令／轮反馈差，剩余约 2.94 mm 尚不能唯一分解。该重构不是实际 CAN 目标写入时序；没有据此把原因认定为地面摩擦或打滑。四轮行程极差约 2.65 mm、舵角偏差小于 0.122°，且记录覆盖最后非零轮速后的 2.04 秒，无漏记停止尾程证据。本轮对照保持运动驱动与比例参数不变。

新增两个独立观察服务：

- `svtrobo-zed-imu.service`：只打开精确序列号 37220230 的 HID，启流及保活，不打开或重置视频。约 400 Hz 原始采样，20 Hz 状态。每次启动等待连续 20 秒独立轮反馈静止、遥控无动作且 IMU 稳定，估计并冻结本次陀螺零偏。静止加速度的支撑力方向定义向上轴，校正后的角速度投影到该轴后积分。
- `svtrobo-wheel-imu-odometry.service`：只读轮里程与 IMU 状态文件，使用轮反馈 vx/vy 平移、陀螺增量预测朝向，再以 5 秒时间常数向轮朝向互补校正。保留纯轮、轮平移＋纯陀螺朝向、融合三组轨迹。没有加速度双积分，也没有独立的平移真值观测。

输出 `/run/svtrobo-telemetry/{zed_imu,wheel_imu_odometry}.json`，融合 ROS 话题为 `/wheel_imu/odometry`、`/svtrobo/odometry/fusion_status`。使用独立局部起点 `odom_wheel_imu`，不发布 TF、不替换原轮里程话题。十字键试验记录在 `log/wheel_imu_odometry/`，以 request_id 对照原 `log/wheel_odometry/`。

这仍是水平地面上的实验估计：安装外参、转角正负方向尚未通过专门旋转实测确认，动态倾斜未补偿。零偏标定成功不代表位移或航向已经完成地面校准。两源缺帧、过期、回跳、会话或标定变化会断开积分；恢复只使用故障之后的新样本重新锚定。最新 IMU 的异常不能被缓存近邻掩盖，未就绪时不回退为假融合数据。

初次真实 HID 检查取得 4002 条报文，静止平均加速度模长 9.8155 m/s²；发现设备标称时钟与主机速率约差 0.54%。映射已改为两秒窗口最小接收延迟，保留设备 ticks、原始设备 dt 与主机接收时刻，角度积分使用设备 dt，不把名义时钟当已标定时基。29 项采集测试、17 项融合核心测试、21 项运行记录测试通过，原始 4002 条回放无时间缺口。原始数据采用每会话 4×16 MiB 滚动日志，零偏证据单独保存。

```bash
cd ~/svtrobo_4ws
# 独立脚本无需编译；仅安装/启动新的传感器与估计服务
sudo python3 scripts/install_wheel_imu_odometry.py --start
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
ros2 topic echo /wheel_imu/odometry --once
python3 -m json.tool /run/svtrobo-telemetry/zed_imu.json
```

### 四方向距离闭环（2026-10-19 19:01 部署）

前进复测 `a4a9bae7-416b-49bc-b410-5ba871910538` 的实际 CAN 目标记录进一步验证软件损失：F710 命令积分 30.0266 cm，轮毂目标转速积分 27.1002 cm，轮反馈位移 26.8271 cm。命令到 CAN 目标的差约占命令／反馈差的 91.46%；目标到反馈仍差约 2.73 mm。后者尚不能归因于单一摩擦或打滑原因。三次新前进记录的纯轮位移为 26.7521、26.8271、26.7857 cm；对应的轮／IMU融合约 26.7419、26.8103、26.7862 cm。融合沿用同一轮速平移源，不会凭空补回命令中丢掉的距离。对照见 `log/wheel_imu_odometry/forward_comparison_20261019.json`。

`social_motion_coordinator.py` 现在只对四个十字键组合动作使用 `social_distance_control.py`。普通摇杆、C++ 驱动、轮径／舵零点／里程比例和肢体轨迹均保持原配置。新动作仍由真实 F710 的 A 解锁及新的十字键边沿触发，服务启动不发起动作；原开机服务自动载入新代码。

- 预转舵与双臂双手准备期间核对轮里程来源；肢体准备好、底盘静止时记录起始位姿。进度是起始车身坐标系中沿目标方向的位移投影，不是命令积分或四轮路径平均。
- 上方向目标 0.30 m，另三方向 0.25 m。非零速度位于 `(整数 RPM + 0.1) × 0.647 / 60` 格点，最小整数 2 RPM；峰值分别不超过原来的 0.1125、0.10417 m/s。连续加速包络为 0.06 m/s²，实际输出受整转速格点影响有阶跃，底层原滤波仍在。
- 接近目标后减速，在剩余约 2–3 mm 时锁零，等待连续 0.5 秒低速，最终轮里程误差须在 ±5 mm 内。停车后不倒车、不再次起步补差；未达容差报告失败。到达后直到肢体收尾仍持续检查漂移及反馈。
- 反馈采样及发布年龄均不超过 0.15 s；boot、session、标定、配置哈希或 gap 变化即失败。横向偏差上限 3 cm、航向偏差约 4.6°，超程上限 1.5 cm，保留原独立 CAN 故障／轮速／轮程／停稳监测与 B 停止逻辑。运动控制从不使用尚未验证的 IMU 航向作自动转向修正。
- 距离阶段必须在原动作时长加 2 秒内完成，保留原 resident/coordinator 加 5 秒硬超时供收尾。只有距离已到且肢体动作完成才进入停车交接，不能因肢体轨迹结束而提前停止底盘。

原控制回归 117 项、协调器与距离核心 81 项、独立模型 9 项，共 207 项通过。模型包含 60 ms 发布间隔、反馈延迟、低通、0.02 m/s 死区、整数 RPM 目标及一阶电机响应。四方向模型误差均小于 0.5 mm；九组延迟／响应敏感性误差在 −1.205～+1.351 mm，停滞、过期和换会话正确失败。模型不涵盖轮胎打滑、地面尺度或真实碰撞，不代表真机精度已验证。

部署证据及模型报告在 `log/distance_control_20261019_185633/`。更新只正常退出并重启 `svtrobo-social.service`，已确认旧双臂失能、控制权交还和底盘静止；没有重启底盘或里程服务，也没有自动触发轨迹。wheel／fusion 原服务自动记录每次完整动作，另有有界被动 CAN 目标记录供首轮核对。

19:07 操作者触发首轮闭环前进 `32f1b69d-0a46-4948-8a67-1807d0e5ab46`，动作完成、停稳已确认，两源记录无 gap。纯轮估计前向 30.0611 cm，横向右偏 0.307 mm，顺时针转角 0.06387°；这些仍是运动学估计。用户沿底盘前后横边画地面长线，在固定原前进方向量新旧线间隔：中间约 30 cm、右侧 28.8 cm、左侧 31.5 cm，左右取点相隔约 60 cm，前后两组表现相同。固定地面横向基线上得到转角 `-atan((0.315-0.288)/0.60)`，约顺时针 2.5766°。宽度与画线误差未量化；左右平均 30.15 cm 是中点线间距，不能在横移未知时直接视作精确车身中心位移。

本轮 400 Hz 原始 IMU 的 5253 条公共区间样本全部有效、无缺口，陀螺累计约顺时针 2.438°，与画线推算相差约 0.139°，主要转动发生在行走期间。这给出了真实转向的独立佐证；轮朝向明显低估，当前融合终点约顺时针 0.980°，仍被轮朝向拉小。停车后融合数值回调约 0.554°，同期原始陀螺仅多转约 0.027°，不能把融合回调解释为真机回转。此轮证明距离与航向需分别处理，尚不能判定是轮零位、有效轮径、接地滑移或其他单一原因。证据保存在轮试验目录 `operator_line_observation_provisional.json`、`line_geometry_comparison.json` 及融合试验目录 `yaw_crosscheck.json`；此次分析不修改距离尺度、舵零点、融合参数或运动控制。

```bash
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
# 本次为独立 Python 脚本，已在板端部署，无需重新编译或重复启动。
# 包源码更新时才需要：colcon build --packages-select svtrobo_swerve
source install/setup.bash
# 纯离线重放模型，不打开设备：
python3 scripts/simulate_distance_control.py --output /tmp/svtrobo-distance-simulation.json
# 只读查看现有服务：
systemctl status svtrobo-social.service svtrobo-wheel-odometry.service --no-pager
```

## 2026-10-20：静止零偏维护与平面运动离线验证

本轮记录在 `log/maintenance_20261020_143629/`。所有新增斜移、旋转和圆弧均为离线候选，没有加入十字键或任何在线执行入口；转舵零位、控制几何、普通手柄和现有组合动作配置保持原值。

轮里程与融合里程的 ROS 初始化改为不接管进程信号，退出采用幂等 `try_shutdown()`，其他清理异常也会释放进程锁。已在隔离 ROS 域验证生命周期，并在真实 wheel-odometry 服务验证正常退出、退出码 0 和无效末态保存。旧进程最后一次退出仍出现旧版重复关闭异常，保留于本轮日志；不要将旧进程退出日志误认为新版本失败。

IMU 原来在开机第 14–34 秒标定一次后永久冻结。此次旧版 29.93 秒被动样本中，轮里程不变，而陀螺累计变化约 −6.52°（平均 −0.222°/s）。新版本默认：

- 原始采样至少预热 60 秒，再取得连续 20 秒的静止、温度稳定窗口；温度范围须不超过 0.35°C、趋势绝对值不超过 0.015°C/s。原始数据在等待期间仍可用，未完成零偏标定时不输出有效航向。该等待不阻塞普通底盘遥控。
- 学习要求新鲜同次开机的独立轮反馈、F710 明确 `armed=false`、中位、命令为零且无动作；另检查微小轮速与累计位姿变化。来源/session/calibration/gap 变化、重复时间的位姿变动、采样缺口、运动和温度不稳定会清除学习窗口。
- 初始标定后，以连续 20 秒窗口、至少 5 秒更新间隔维护零偏；每步最多 0.02°/s、累计改变量最多 0.75°/s。小残余才允许学习，动作期间冻结，永不将累计 yaw 清零或改写历史。
- `calibration_id` 标记本次启动基线，维护版本另用 `bias_revision`/`bias_event_id`。状态保留原始角速度、仅启动零偏校正角速度、维护后角速度及对应积分分支；`bias_events.jsonl` 保存每次修订与温度、静止假设和来源。
- 低速外力转动且轮反馈为零时，无法仅凭这些传感器完全区分真实转动与零偏。`stationary_is_assumed=true` 明确这一边界。当前融合仍为实验性观察器，不将它接入转向闭环；温漂是合理机制，不是已证明的唯一原因。

`--warmup-s` 可显式调整预热，`--no-bias-maintenance` 可关闭维护；正常服务保留默认值。旧 400 Hz 数据的三组条件回放见 `imu_bias_offline_replay.json`：已解锁时不学习；旧 5 Hz 证据不新鲜时也不学习；人为假设鲜活静止证据后才有渐进更新。后者是反事实算法试验，不是真机效果证明。在线部署结果另见本轮的 `deployment_status.json` 和 `imu_startup_validation_summary.json`。

`scripts/planar_motion_validation.py` 生成 12 条参考轨迹：四向 30 cm 斜移、左右各 15°/30°原地转、前后各左右短圆弧。通过独立闭式几何核对纯数学里程积分，并分别隔离整数 RPM 截断和控制几何差异的影响。默认读取 `params.yaml` 后叠加 `manual_base.yaml`，采用启动配置中的 50 RPM、0.5 rad/s；报告注明这是静态配置推导，没有查询在线参数。

当前控制半径 0.0875 m 对应轮坐标约 ±0.061872 m，而 URDF/里程计轮坐标为 ±0.175 m；理想无滑移条件下纯转角比例约 0.3535535。这是模型预警，不是实测标定系数。不能直接改半径后宣称修好了转向，因为实际轮速也会随之改变。模拟假设预转舵完成、瞬时轮速响应且无滑移，未覆盖完整驱动的死区/滤波、轮胎摩擦或整机碰撞。

`scripts/record_planar_observation.py` 只读取已有 JSON，支持人工摇杆斜移、原地旋转和圆弧的被动记录。报告分别给出起点车身坐标下的位移、累计中心路径、净位移、转角及相对计划误差。计划误差不是地面真值误差。缺口、换源、无效数据不拼接；异常/中断窗口标为不完整，不验收整段计划；`action_completion_verified` 始终为 false。它不向 ROS、CAN 或执行器发送命令。

```bash
cd ~/svtrobo_4ws
# 纯离线候选与数学验证：
python3 scripts/planar_motion_validation.py > /tmp/planar-motion-validation.json
# 有界只读采样；本命令不会触发机器人动作：
python3 scripts/record_planar_observation.py --duration-s 30 --label passive_check
```

四路 RS485 30 秒基线中前/后旧标签通道 150/150 有效，右 14/150、左 17/150 有效，其余为 `signal_fail`，没有 `read_error`。官方 `0x35` 状态寄存器将 `0x02` 定义为 Signal Fail：[DFRobot SEN0492 协议](https://wiki.dfrobot.com.cn/sku_sen0492_laser_ranging_sensor_rs485_4m)。物理方向仍须固定挡板逐一核对，没有写地址、波特率、测量模式或校准寄存器。

## 2026-11-29：单目 RGB 与 CPU 双目深度并排展示

用户选择只显示一个 RGB 视角；深度计算仍使用同一台 ZED 2i 的左右两眼。全屏视觉卡上方为校正左眼 RGB 和对应深度，下方保留 Tiny-1C 热像。没有有效深度时，RGB 回退为原始左眼，深度显示不可用，不复用旧深度。

本机只有 Intel Iris Plus 655，没有 NVIDIA/CUDA 或 ZED SDK。此实现参考 [Stereolabs 官方 CPU 双目示例](https://github.com/stereolabs/zed-open-capture/blob/dde69eecbebf6ef49ff39e39a5770e37cd9964d0/examples/zed_oc_depth_example.cpp)，使用 OpenCV 校正与 StereoSGBM。它是依据双目几何计算的深度估计，不是相机直接输出的测距通道，也不是单目 AI 深度，未接入避障或运动控制。

本机专用工厂标定从厂家服务器按序列号 37220230 下载，保存于 `external/zed_depth_research/SN37220230.conf`；完整来源与哈希见同目录 `SOURCE.md` 和 `provenance.json`，不可直接用于其他相机。VGA 每眼 672×376，基线 119.92 mm。使用匹配分辨率的内参/畸变参数，旋转为 Rodrigues([RX_VGA, CV_VGA, RZ_VGA])，平移为 [-Baseline, TY, TZ]/1000 米。不得把旋转向量当欧拉角，或忽略本文件没有分辨率后缀的 TY/TZ。

校正后平行双目的轴向深度满足 `Z = f × B / disparity`；本台 672×376 校正投影矩阵给出 `fB ≈ 32.30237 米·像素`。当前为减少延迟，默认直接校正到 336×188、使用 64 视差，重新计算得到 `fB ≈ 16.28075 米·像素`，不把全分辨率系数用于半分辨率视差；`--scale 1` 保留全分辨率模式。显示颜色不能代替视差参与换算。深度含义是沿校正左相机光轴的 Z，不是到相机中心的欧氏距离。固定显示范围为 0.3–8 m，Turbo 色标近蓝、远红；无效匹配及范围外显示为黑色、米制矩阵保存 NaN。黑色不代表距离为零或可以通行。

`scripts/zed_depth_telemetry.py` 独立读取已有 `zed.json` 和左右 JPEG；核对当前启动、相机序列号、帧时效及两图哈希，不打开视频/HID/CAN设备，也不重启 RGB 或 IMU 采集。左右 JPEG 来自现有采集器同一拼接帧；计算使用压缩后的缓存图像，因此不能宣称等同于原厂 SDK 的深度质量。源帧时间戳随深度结果保留，处理结束时间不会被冒充成新的采样时间。

输出 `/run/svtrobo-telemetry/zed_depth.json` 和双槽缓存文件：

| 字段 | 含义 |
|---|---|
| `image` | 深度伪彩图路径及 SHA256 |
| `left_image` | 与深度同帧的校正左眼图路径及 SHA256 |
| `depth_frame` | float32 米制 Z 矩阵 NPY，缺测为 NaN |
| `source_sequence` / `monotonic_ns` | 原双目帧序号与源时间戳 |
| `valid_fraction` | 有效像素占比；不是统计置信度 |
| `depth_accuracy_verified` | 当前始终为 false，尚未地面实测距离误差 |

展示窗口只有在左右展示图的哈希都核对成功、同份深度元数据仍新鲜时，才并排显示校正 RGB 与深度；否则清空深度并回退原始 RGB。低纹理地面、重复纹理、反光、遮挡和远景都可能出现缺测或误匹配，当前结果用于观察，不作为机器人避障依据。

真实缓存帧的几何核验记录在 `log/zed_depth_20261129/rectification_feature_check.json`：SIFT 双向匹配的垂直错位中位数从 2.826 px 降至 0.307 px，校正后 90 分位为 0.920 px。此检查验证图像几何对齐，不是距离精度校准。

服务模板为 `deploy/telemetry/svtrobo-zed-depth.service.in`，本机渲染文件在 `deploy/generated/`。`svtrobo-zed-depth.service` 已安装、启用开机自启动并在线验证。进程按低优先级运行并限制为半个 CPU 核的配额，默认只维护 RAM 中最新数据，无持续落盘录像。实机初次验证约 5 fps、单帧计算约 45–60 ms；当前场景有效像素约 40%，不是 40% 准确率。原全分辨率约 360 ms 的结果保留在 `log/zed_depth_20261129/performance_preview/`，仅作性能对照。13 项 producer 测试及 92 项状态/界面测试、工作台离线集成通过；源进程序号重置、hash失配、过期、左右匹配、单位与缩放均有对应检查。

```bash
cd ~/svtrobo_4ws
# 新主机先配置自己的相机序列号和工厂标定，不可原样复用本台参数。
systemctl status svtrobo-zed-depth.service --no-pager
python3 -m json.tool /run/svtrobo-telemetry/zed_depth.json
```
