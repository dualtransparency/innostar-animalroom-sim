# 双臂与 LinkerHand O6：只读检查和离线仿真

> 2026-10-16 更新：右臂 J2 已修线并复测恢复，14 电机和两只 O6 均回复，已启用持续只读采集。用户要求暂缓 MuJoCo，现有不含底盘的模型窗口已关闭。当前状态见 [resume_20261016.md](resume_20261016.md)，采集接口见 [peripheral_telemetry.md](peripheral_telemetry.md)。下文保留 10 月 15 日检查历史，不能把当时缺失 J2 当作当前结论。

2026-10-15，本机底盘服务已停止，双臂及灵巧手控制节点没有启动。上肢检查只发送查询报文，未对机械臂或灵巧手发送使能、取消使能、回零、清故障、位置、速度或力矩写入。底盘原有自启动设置仍保留。

## 实测状态

完整数据在 `log/upper_body_inspection_20261015.json`，采样时间约 21:25。CAN0/CAN1 已 UP，配置为 CAN-FD 1 Mbps / 5 Mbps。

| 总线 | 机械臂回复 | 灵巧手回复 | 手部六路故障码 |
|---|---|---|---|
| can0 | 1–7 号均回复 | ID 0x28 | 全 0 |
| can1 | 1、3、4、5、6、7 号回复，2 号无回复 | ID 0x27 | 全 0 |

现有 SDK 定义 0x28 为左手、0x27 为右手，但现有 README/launch 默认把右侧绑定 can0、左侧绑定 can1，与实测手部 ID 分布相反。后续用户已通过实物确认：can1 所接、发现 CAN 断线的机械臂是机器人自身右臂；因此本机采用 can0 左臂/左手、can1 右臂/右手。尚未更改真实驱动的默认配置，也未验证编码器零位和模型方向。手接在臂末端表示共用 CAN 总线，不表示它是普通的第 8 个臂电机。

13 个有回复的机械臂关节 MOS 温度 29–33°C、转子温度 27–30°C；反馈状态高半字节均为 0。软件没有使能关节。速度和力矩有很小的编码量化值，不能把它们直接理解为实际正在运动。

关节位置（角度，仅编码器读数，未重新验证物理零位）：

| 电机 ID | can0 | can1 |
|---|---:|---:|
| 1 | -1.08° | 4.27° |
| 2 | -0.01° | 未收到回复 |
| 3 | -8.36° | 6.76° |
| 4 | 4.60° | 2.72° |
| 5 | -1.93° | -15.00° |
| 6 | 1.89° | 10.33° |
| 7 | 1.52° | 7.35° |

两手的位置原始值接近 254–255，温度字段为 27–34，六路故障码均为 0。电流和版本读取暂未返回，不填成 0 或“正常”。速度/转矩读取保留原始协议值，不当作 rad/s 或 Nm。

`can1` 的 2 号电机在 CAN-FD 和经典 CAN 的状态查询，以及主/从 ID 参数查询中均未回复。其余节点能够通信，所以不能归因于整个 CAN 接口未启动；也不能据此认定电机损坏。需要继续核对该节点供电、接头、ID、固件配置及物理左右，再允许该臂使能。

后续用户发现该处有一根 CAN 线断裂，计划在断电关机后维修。尚未收到维修完成确认，也未进行维修后的通信复测。2026-10-15 收工时底盘停止，两个离线 MuJoCo 窗口已关闭，详见 `docs/resume_20261015.md`。2026-10-16 用户已要求取消底盘额外维护锁、恢复日常开机自启动，当前以 `docs/base_autostart.md` 为准；这不代表双臂或灵巧手已完成维修或获准自动使能。

## 实机控制前必须解决的代码问题

1. `/home/openarm/ros2_ws/src/openarm_ros2/openarm_hardware/src/v10_simple_hardware.cpp` 的 `on_activate()` 调用 `enable_all()` 后执行 `return_to_zero()`，会自动运动。不能直接用这个 launch 做只读检查。
2. 双臂 launch 强制 `hand=true`，会把 ID 8 的 OpenArm 夹爪加入驱动；O6 是单独的 0x27/0x28 节点，不是该夹爪。
3. 有回复的两臂 3、4 号电机实际参数 `VMAX=10`，现有 `DM4340` 编解码常量为 8。位置范围 `PMAX=12.5`、力矩范围 `TMAX=28` 一致。速度编解码范围需要匹配实际固件；反馈会被按 0.8 倍解码，速度指令则可能被按 1.25 倍解释。这里没有修改电机参数或原机械臂工程。
4. `linker_hand.py` 的 `_init_hand()` 自动设置速度和转矩，再调用 `finger_move()`。普通手部 launch 会立即发送姿态，当前未启动。
5. O6 SDK 的 `JointState.position` 使用 0–255 协议值，不是 ROS 常见的弧度。其六路顺序是：拇指屈伸、拇指侧摆、食指、中指、无名指、小指。现有 README 中的 `thumb/index/middle/ring/little/palm` 示例名称不代表真实通道顺序。

真实机械臂后续控制入口是 ROS 2 的双臂轨迹/位置控制器；O6 是 `/cb_left_hand_control_cmd`、`/cb_right_hand_control_cmd`。本次只核对接口，没有发布控制消息。实际控制前需要取消启动自动回零/张手行为，完成总线映射和缺失关节排查，再设置小范围、低速、有停止条件的首轮测试。

## 可重复的只读检查

```bash
cd ~/svtrobo_4ws
python3 scripts/inspect_upper_body.py --duration 3 --output log/upper_body_latest.json
```

脚本不导入硬件 SDK；发送函数只允许 DM 的 `0xCC` 状态查询、特定 `0x33` 参数查询及 O6 单字节查询。报文测试覆盖拒绝使能、复位、参数写入和手部目标写入。缺失回复保留为未知。

## MuJoCo 离线环境

独立环境 `.venv-sim` 已安装 MuJoCo 3.3.4 和 NumPy 1.26.4，不替换 ROS 系统 Python 包。模型来自本机 `openarm_description` 及 Linkerbot 官方 O6 仓库：

- O6：https://github.com/linker-bot/linkerhand-urdf ，固定提交 `075cc7d42cc1e756bdcbece0fc069a0779fc5237`。
- 用户参考仓库：https://github.com/wjn790/vla_data_collector ，检查提交 `843624283ee561c3c2737789f15cf1eb66e25dab`；该提交包含 O6 SDK，但未提交 URDF/mesh。
- 来源记录：`simulation/sources.json`；O6 原始模型和许可证：`simulation/vendor/linkerhand/`。

提供三个独立场景：双臂（14 个控制滑块）、右 O6（6 个）、左 O6（6 个）。O6 还有 5 个联动关节，由 mimic 关系带动。不假设未知的手部安装变换，暂未将手模型拼接到手腕。

```bash
cd ~/svtrobo_4ws
# 每条启动一个独立窗口；当前已打开双臂和右手窗口
bash scripts/start_upper_body_sim.sh arms
bash scripts/start_upper_body_sim.sh o6_right
bash scripts/start_upper_body_sim.sh o6_left
```

在右侧 `Control` 栏展开控制滑块，数值单位为弧度。默认是姿态预览模式，只更新虚拟姿态；按 P 切换动力学模式，按 G 开关重力，按 R 回到初始姿态并退出动力学模式。关闭窗口不会操作实体机器人。

仿真进程没有 ROS 或 CAN 接口。当前桌面窗口由临时用户服务管理，查看/关闭：

```bash
systemctl --user status svtrobo-sim-arms svtrobo-sim-o6-right --no-pager
systemctl --user stop svtrobo-sim-arms svtrobo-sim-o6-right
```

这些模型尚不能用于验证实机安全或精确力控：手腕安装变换、质量/惯量、接触摩擦和执行器参数尚未实测；URDF 的 effort 数值不能当作 O6 实际额定转矩。示例仿真增益和力矩上限与硬件设置没有连接。

官方左手模型的拇指母关节上限 0.58 rad，乘以 mimic 系数 2.29 后超过子关节上限 1.08 rad。生成的仿真副本将母关节范围收窄为 0–0.47161572 rad；官方原文件保持不变。模型限制与调整写入各场景的 `metadata.json`。

## 模型重建和离线验证

```bash
cd ~/svtrobo_4ws
.venv-sim/bin/python scripts/prepare_upper_body_sim.py
.venv-sim/bin/python scripts/upper_body_sim.py --model arms --headless
.venv-sim/bin/python scripts/upper_body_sim.py --model o6_right --headless
.venv-sim/bin/python scripts/upper_body_sim.py --model o6_left --headless
python3 -m unittest discover -s src/svtrobo_swerve/test -v
```

已验证三种模型的关节边界、联动约束和短时零重力动力学。独立脚本无需 colcon 编译；若后续修改 ROS 包，仍在板端停止对应驱动后编译。
