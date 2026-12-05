# 两轴相机云台：Ubuntu 示例与协议说明

## 最新现场状态：2026-11-29

用户重新接入云台后，udev 自动将匹配 USB 1-4.1 / 0c72:000c / channel0 的适配器命名为 `can_gimbal`，热插拔命名这次有实际日志证据；原 can0..3 的身份对应关系未改变。新接口初始 DOWN，主线程只将 can_gimbal 配置为经典 CAN 1Mbps 并 UP。随后读到 yaw(ID3)=-28.46°、pitch(ID1)=17.44°，两轴速度0、fault0、mode2、电压反馈5.1V，电压仍为 warn 策略。

同一插接时刻 18:00:39，内核记录原机器人 USB 1-4.4 集线器及两只 PCAN-USB Pro FD 断开后重连。底盘服务因此退出，can2/can3 为 DOWN；这发生在本轮打开云台接口之前。没有自动重新启动底盘/social，也没有向原机器人 CAN 发指令。不能把稳定接口名称当成已解决共用 USB 集线器的物理断连问题。

完成一次独立控制协议对照：pitch 预装当前位置（内部限值60rpm、30%力矩），读回目标，发送 A2 后留0.6s观察，再用厂家的普通绝对位置寄存器0x23（不使用PVT推进目标）请求 +5°。目标回读22.44°，3秒内实测仍17.44°、速度/母线电流反馈/故障码均0；到位超时后已发送pitch空闲，未执行返程、未接管yaw。证据 `log/gimbal_retest_20261129/position_register_comparison.json`。因此不能将PVT或A2后无等待认定为唯一原因。

随后从 MotorTool_3.73.exe 静态核对“读取参数”的地址、字段缩放和校准结果解析，未运行 Windows 程序。通过云台 CAN 成功只读核对同一组地址，原始值及解析值分别保存于 `log/gimbal_retest_20261129/config_extension_raw_readonly.json`、`config_decoded_readonly.json`。

| 实际读回参数 | yaw，ID3 | pitch，ID1 |
|---|---:|---:|
| 编码器带宽 | 150 | 1000 |
| 控制模式 | 2，位置梯形 | 2，位置梯形 |
| 最大速度配置 | 600 rpm | 600 rpm |
| 速度 Kp / Ki | 0.060 / 1.000 | 0.025 / 0.800 |
| 位置 Kp | 40 | 40 |
| 梯形加速 / 减速 | 300 / 150 rpm/s | 300 / 150 rpm/s |
| Id/Iq 输出限幅 | 60 A | 60 A |

这些值对应三轴快速入门的 JC2804 两轴配置，没有发现轴参数对调、PI 为零或限幅为零。60 A 是界面 Id/Iq 参数，不是实测母线电流；不能据此直接调高输出。实际型号仍需按电机标签确认，如果是 JC4310，则应重新按对应型号核对，不能直接套用 JC2804 截图。

两轴 C0/C1/C2 均读回 1/0/1，证据 `calibration_extension_readonly.json`。C2=1 对应工具显示“校准成功”；C1=0 表示“上电是否进入闭环”未勾选，不妨碍主机主动发送 A2。C0 是保存校准流程写入的字段，其具体固件含义未公开，不作写入。现有读数不支持继续将“未校准／忘保存”作为主要解释，也不证明既有校准与当前电机、驱动板组合一定匹配。

保护模式 0x81/83/85/87/89 均为 0，工具对应“不使用”；因此没有证据表明当前是 7 V 欠压保护主动拦截。这不证明功率级实际供电正常。没有改变任何保护参数。静态核对“使能电机”按钮仅写 A2=1，与样例的 CAN 报文一致，没有额外隐藏使能步骤。

下一步应通过厂家上位机“打开实时→使能电机→以最新当前位置为基准的小幅位置目标”做对照，观察实际位移和实时电流；不要照抄文档的 360°示例。若串口上位机能驱动，继续核对该驱动固件的 CAN 执行行为；若也不能驱动，则重点检查电机型号／驱动匹配、电机端实际供电和功率输出，而不是继续改主机轨迹算法。设置原点与电气校准不同，后者会正反转一圈，本轮未执行。没有改 PI、保存参数、清空配置或升级固件。当前尚未完成实际运动验证。

## 历史现场状态：2026-11-06

用户已用厂家工具改址并明确物理对应关系，当前 **yaw=ID 3，pitch=ID 1**；`config/jc_gimbal.json` 已更新。以本段及配置为准，下文的 yaw1/pitch3 是厂家默认建议和旧排查记录。

早先只读反馈：yaw 约 -19.54°、pitch 约 12.50°，速度 0、故障码 0、模式 2；两者电压反馈均为 **5.1 V**，原始证据在 `log/gimbal_retest_20261106/feedback.json`。当时的运动请求被样例的电压比较在使能前阻断，不能称为驱动器报告了物理故障。

14:47 更新：用户确认输入电源为 12 V，并明确要求不再因电压反馈值阻断；当前配置增加 `voltage_policy: "warn"`，反馈原值保留并告警。不配置此项时仍为 `strict`。没有修改驱动器内部保护参数，初始化和执行中的故障码检查仍然有效。针对本样例的 99 项离线测试通过，板端构建成功。

本次实际诊断只接管 pitch=1：由 0.61° 请求到 15.61°，2 rpm、30% 力矩，6 秒内位置始终为 0.61°、速度为 0、故障码为 0。目标寄存器读回 15.61°，CAN 收到使能/PVT 的回复，但回复并不证明功率级已成功闭环。程序到位超时后向 pitch 发送空闲指令，没有执行返程，也没有自动增加力矩或重复测试。原始收发报文见 `log/gimbal_retest_20261106/pitch_diagnostic_144722.json`。失能后母线电流为 0 A，不能据此推断执行过程中电流始终为零。尚未定位不转动的物理原因，不能宣称运动验证通过。

此时 yaw=-75.02°，超出当前软件参考范围 ±60°，未接管或移动 yaw；该软件范围不是已经测量确认的机械限位。用户说明上位机只修改过 ID/参数，没有实际转动验证。补充只读参数存于 `log/gimbal_retest_20261106/diagnostic_readback_after_attempt.json`：两轴查询扩展地址 0xC2 均为 1，但 CAN 文档未列该寄存器，只能参考串口文档的校准结果定义；0x28 读回 65535，与文档范围不符，不能直接解释成真实力矩百分比。

接口已独立配置为 `can_gimbal`，新增热插拔命名规则与 `--gimbal-only` 维护入口，参见 [CAN 映射](can_interface_mapping.md)。原机器人 can0..3 保持不变；本次不会为云台启动、停止或重启原机器人服务。开始检查时底盘/组合动作服务已停止、底盘 CAN 为 DOWN，手柄为 X 模式；这不是本次云台配置导致的状态。

当前轴映射下的离线演示（不发送任何帧）：

```bash
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py move --yaw-deg 20
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py move --pitch-deg 10
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py move --yaw-deg 20 --pitch-deg 10
```

后续先核对上位机配置与闭环执行结果，再继续单轴/双轴运动验证。返回使用记录的绝对起点，避免增量误差累积。

### 三轴快速入门与实际轴地址的对应

用户确认实际地址与《三轴云台快速入门》的默认编号不同：物理 yaw 为 ID 3，pitch 为 ID 1。地址本身无需改回厂家默认；软件按实际地址发送，参数按物理轴和电机型号匹配。不能仅因地址对调，就断言 PI 参数也配反。

新提供的《三轴云台快速入门》p9–12 都使用位置梯形轨迹（模式 2），与当前 CAN 样例一致。下表仅是文档截图参考值，不代表已经从真机读回了这些设置：

| 型号／物理轴 | 本机 ID | 文档页码 | 编码器带宽 | 位置 Kp | 速度 Kp / Ki | 内部最大速度 | 梯形加速／减速 |
|---|---:|---:|---:|---:|---|---|---|
| JC2804 yaw | 3 | 9 | 150 | 40 | 0.060 / 1.000 | 600 rpm | 300 / 150 rpm/s |
| JC2804 pitch | 1 | 10 | 1000 | 40 | 0.025 / 0.800 | 600 rpm | 300 / 150 rpm/s |
| JC4310 yaw | 3 | 11 | 150 | 40 | 0.100 / 0.800 | 600 rpm | 600 / 300 rpm/s |
| JC4310 pitch | 1 | 12 | 1000 | 40 | 0.080 / 0.800 | 300 rpm | 300 / 150 rpm/s |

两个型号的专用快速入门 p13 说明 PVT 的速度字段会设置梯形轨迹最大速度；p14 明确提醒最大速度太低（示例 20 rpm）会限制速度 PID 的输出。原样例直接使用 PVT 2 rpm，存在因此减弱输出的可能；这不是已经确认的物理故障原因。用户表示电机手动可转动，无明显卡死；仍未在厂家上位机实际验证转动。

新增可选的主机分段轨迹，将内部速度限值与主机参考推进速度分开：`move --controller-rpm 60 --rpm 1` 表示 PVT 内部限值 60 rpm，主机参考最多推进 6°/s；这里限的是参考推进速度，不能据此保证真机瞬时速度不超过 6°/s。主机参考相对最新实测姿态最多领先 2°，一轴不跟随时暂停双轴共同进度，调度延迟不会积累大步追赶。保留电机故障、通信异常、软件角度范围和到位检查；异常只对当前接管的云台轴发送空闲。未指定 `--controller-rpm` 时仍使用原有单段 PVT 流程。

先保持用户的 PI 参数和电气校准结果，禁止把“设置零点”当作电气校准，也不根据截图盲目调高输出电流限制。60 rpm 是本机对照诊断值，不是已经验证适合所有电机/负载的参数。该方式能否解决不转动仍需实测。

```bash
# 离线概要：不打开 CAN，不启动电机；真实序列由实测反馈决定。
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py move \
  --pitch-deg 10 --rpm 1 --controller-rpm 60
```

15:26 分段诊断结果：116 项离线测试通过，板端构建成功。只控制 pitch=1，从 -2.60° 计划 +10°；参考到 -0.60°（领先实测 2°）后因反馈不跟随而暂停推进，实际位置仍为 -2.60°，速度、故障码及执行期间母线电流反馈均为 0。6 秒后到位超时，已发送空闲；没有执行返程，没有继续增加力矩或速度。水平轴未接管。证据 `log/gimbal_retest_20261106/pitch_streamed_152635.json`；前后原 can0..3、机器人服务及 MuJoCo 进程未改变，见 `streamed_after.json`。

这说明提高内部速度限值到 60 rpm 后仍未运动，不能把原先的 2 rpm 认定为唯一根因。运行期间电流上报为 0.00 A 不等于外部仪表证实了零电流，也不能仅凭命令 ACK 判断功率级已闭环。后续需要核对当前实际型号和厂家工具读回的参数／闭环执行情况；不再盲调 PI 或重复加大力矩。

本次验证：172 项离线测试通过，板端 `svtrobo_swerve` 构建成功；安装后的状态查询返回两轴独立反馈。前后对比原 can0..3 的 ifindex、名称、UP/DOWN、MTU、波特率，以及原服务和 MuJoCo 窗口的 PID/启动时间，均保持不变，见 `log/gimbal_retest_20261106/after.json`。热插拔规则已部署并 reload，尚未通过实际拔插/重启验证。

---

更新：2026-11-04。适用本机 Ubuntu / Python 3；不要求运行 ROS 节点。

## 1. 本次结论与当前接法

用户随后纠正接法：**没有 BGC，仅通过 USB-CAN 接入，电机由底板供电**。当前配置已改为 `direct_can`，单次指令范围按用户要求支持到 30°；实物地址与供电核对尚未完成，未发送运动/使能指令。

现场只读结果：同一条 ID=1 位置请求收到 `129.74°`、`89.87°` 两个不同回复，重复三次均出现；读取 ID 1..127，只有 `0x581` 回复。高度提示两台电机均为出厂 ID=1，当前不能区分两轴。电压原始回复 `4B 00 04 00 00 33 00 00`，按协议为 5.1 V；低于两款电机资料中的最低 7 V。用户确认底板供电，但底板输出额定电压仍未知。

证据：`log/gimbal_can_20261104/readonly_discovery.json`。CAN 通信正常，没有检测到外部控制请求；底盘服务仍停止。代码增加重复回复检测，不再取第一个位置后丢掉第二个。

下一步可断电隔离一个电机，先确认单轴唯一回复与供电；要最终同时独立控制两轴，需将地址分开（建议 yaw=1、pitch=3）。所给快速入门说明通过 MotorTool 的电机 UART“读取参数→设置 ID→保存并重启”；未公开 CAN 修改 ID 指令，不能猜寄存器写入。

用户无法单独断开 CAN 支路时，可保留 CAN 接线，改用**某一台电机独立的三针 UART 调参口**选中该电机：断电接好 USB-UART 的 TX/RX/GND 后，再供电，用 MotorTool 仅修改这台的 ID。另一台没有连接这条 UART，因此不接收该串口配置（依据快速入门 p4 点对点接线图、p5/p12 配置流程）。这里不要求拆开两台之间的 CAN 线；如果独立 UART 也无法接触，则需厂家提供按唯一标识选择同地址节点的 CAN 改址协议/工具，现有资料未提供。后续正常运行仍可仅使用 USB-CAN。

以下 BGC 串口样例作为备用方案保留；若以后安装 BGC，其控制链路为：

```text
Ubuntu → USB-TTL 串口 → BGC 主控 → CAN → yaw / pitch 电机
                              ↑ MPU6050 增稳
```

USB-CAN 可以用于读取电机反馈，但提供的资料没有说明“通过 CAN 向 BGC 下发上层目标”的协议。
不能把发给 JC 电机的 CAN 位置指令当成发给 BGC 的指令；两个控制源会争抢目标。

- 当前接法：`jc_gimbal_sample.py`，通过 Linux SocketCAN 直接控制 JC 电机。
- BGC 备选：`bgc_gimbal_sample.py`，通过 BGC 官方串口协议分别/同时控制两轴。
- 两个示例默认离线，只显示报文。只有显式 `--execute` 才会打开设备。
- 没有修改电机零点、烧录固件、保存电机参数、加入开机自启动或接入手柄/MuJoCo。
- CAN 已打开并只读查询；未打开串口、未使能或移动云台，尚未验证实际运动方向。

### 只有采用 BGC 方案时，才需要以下串口连接

本次检查仅发现原有升降、RainbowLink 的串口：`/dev/ttyACM0` 到 `ttyACM4`，没有额外的 BGC 串口适配器。
需要一根合适的 **USB-TTL 串口适配器**连接 BGC 主控手册第 9 页所示的串口，不是连接电机调参串口。
原理图为 STM32 的 3.3 V 逻辑；使用匹配的 3.3 V TTL 电平，TX→RX、RX→TX、GND→GND，按板端丝印确认引脚。
不要把 RS232/RS485 或 USB-CAN 当成 USB-TTL；BGC 已独立供电时不要额外接入适配器 VCC。断电后完成接线。

接好后用 `ls -l /dev/serial/by-id/` 找到**新增**适配器；示例必须显式指定它。
不要选现有升降或 RainbowLink 的串口。示例会拒绝本机已知的这些设备。

## 2. 资料解读

资料在工作区 `2DOFMotors/`，以下页码均为 PDF 页码。

| 资料 | 可复用内容 | 差异/注意点 |
|---|---|---|
| `F103主控板资料/BGC主控使用说明.pdf` p2、p8–10 | BGC 的增稳、两轴 ID、串口速度指令 | 两轴为 **1 yaw、3 pitch**；没有 2 roll。实际 ID 尚未读回确认 |
| `设置电机参数资料/JC系列CAN通信说明.pdf` V2.4 p2、p4–15 | 电机寄存器、位置/PV/PVT、使能和反馈 | CAN 2.0A，默认 1 Mbps，标准帧，大端；不是通用 CANopen 寄存器编码 |
| `JC系列CAN通信示例_stm32f103双电机/user/main.c` | 双电机演示流程 | STM32/Keil 项目，不能在 Ubuntu 直接运行；上电自动闭环不适合照搬 |
| 同目录 `MotorControl/CAN_com.c` | CAN 报文拼接 | 硬编码 ID 1/2，文本指令给两轴相同目标；反馈两轴都写进第一轴变量，已在新示例分开 |

BGC 默认使用电机位置直通模式 4；直接 CAN 的 PVT 速度参数需要位置梯形模式 2。
BGC 手册提到 pitch ±45°、roll ±25°，这些是 BGC 固件的软件限制，**不代表直连 CAN 后仍生效，也不代表当前相机/线缆的机械安全范围**。
正装/吊装固件的方向也可能不同，首次只用小幅短脉冲确认。

## 3. 构建与离线演示

脚本在 `src/svtrobo_swerve/scripts/`，可直接用 Python 运行。
为了使用 `ros2 run`，本机还将它们安装到 `svtrobo_swerve` 包。

```bash
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
colcon build --packages-select svtrobo_swerve
source install/setup.bash

# BGC 推荐方案：这些命令不打开任何硬件
ros2 run svtrobo_swerve bgc_gimbal_sample.py move --yaw-rpm 1 --seconds 1
ros2 run svtrobo_swerve bgc_gimbal_sample.py move --pitch-rpm -0.5 --seconds 1
ros2 run svtrobo_swerve bgc_gimbal_sample.py move --yaw-rpm 1 --pitch-rpm -0.5 --seconds 1
```

等价的源码直接运行方式：

```bash
python3 src/svtrobo_swerve/scripts/bgc_gimbal_sample.py move --yaw-rpm 1 --pitch-rpm -0.5 --seconds 1
```

## 4. 备用接法：BGC 串口单轴/双轴控制

串口：115200、8N1；9 字节报文：

```text
AA 51 [yaw: signed16 大端 ×100 rpm] [roll: 两字节0]
      [pitch: signed16 大端 ×100 rpm] 55
回复：AA 51 55
零速度：AA 51 00 00 00 00 00 00 55
```

一次报文包含全部轴，所以单独控制 yaw 时，pitch 的输入速度为零，仍由 BGC 增稳；并不是把 pitch 电机失能。
两轴同时控制也是一次报文，不需要先等第一轴结束。

手册允许 ±60 rpm；本 sample 是首次接入示例，限制为每轴 ≤3 rpm、时长 ≤3 s、每轴积分角度 ≤10°。
例如 `yaw=1 rpm` 持续 `1 s` 对应约 `6°` 的**指令积分量**；`pitch=-0.5 rpm` 对应约 `-3°`。
加减速、增稳补偿、轴向定义和限位会影响实物动作；ACK 只说明指令被接收，**不能作为实际转角或物理停车证明**。

串口适配器接好并确认型号、方向及周围空间后，执行命令格式如下；把变量替换为真实新增设备路径：

```bash
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
source install/setup.bash
BGC_PORT=/dev/serial/by-id/替换为新增的BGC串口设备

# 先短时测试水平轴（估算 +3°）
ros2 run svtrobo_swerve bgc_gimbal_sample.py move \
  --port "$BGC_PORT" --yaw-rpm 0.5 --seconds 1 --execute

# 俯仰轴（估算 -3°）
ros2 run svtrobo_swerve bgc_gimbal_sample.py move \
  --port "$BGC_PORT" --pitch-rpm -0.5 --seconds 1 --execute

# 双轴一起（估算 yaw +6°、pitch -3°）
ros2 run svtrobo_swerve bgc_gimbal_sample.py move \
  --port "$BGC_PORT" --yaw-rpm 1 --pitch-rpm -0.5 --seconds 1 --execute
```

程序先发零速度并检查 ACK，再发短时运动指令；正常结束、异常或 Ctrl+C 时尝试发送零速度。
零速度保留 BGC 增稳；不存在示例自动往返、自动持续巡扫或运动重试。
在正在运行的终端用 **Ctrl+C** 中止。手柄 B 尚未接入这套独立 sample。
USB 断线、主机失电或进程被强制杀死时，Python 无法保证零速度送达；厂家资料未提供可验证的通信看门狗保证。
因此首次运行应使用短脉冲，准备使用云台自身断电/停止手段。

依赖只有 `pyserial==3.5`（离线预览不需要）：

```bash
python3 -m pip install --user pyserial==3.5
```

## 5. 当前接法：主机直接 CAN 控制电机

**当前配置 `control_owner: "direct_can"`，符合用户确认没有 BGC 的接法。**
如果以后接入增稳板，应改回 `"bgc"`，避免两套控制器争抢。直控程序检测到其他 CAN 请求或同一读取的重复回复时，也会拒绝继续。

代码 `jc_gimbal_sample.py`；配置 `src/svtrobo_swerve/config/jc_gimbal.json`：

- `axes.yaw.id=1`、`axes.pitch.id=3` 是手册默认，实际值待反馈核对；不会自动扫描或改 ID。
- `direction=±1` 映射机械正方向；`zero_deg` 是主机映射偏置，不会写入电机零点。
- yaw ±60°、pitch ±30°、单次 30° 是**样例软件范围**，不是实测机械限位；需要根据安装、编码器读数和线缆调整。当前原始角度约 90°/130°，不能直接把电机编码器零点当成相机向前零位，也尚未写入映射偏置。
- `min_voltage_v=7` 来自两款电机资料的最低工作电压；未确认驱动器报告值与实际供电的差异前，不在低于该电压时使能。
- 默认 PVT 速度 2 rpm=12°/s，默认力矩百分比 30%；能否承载实际相机尚未实测。
- PVT 发给两轴时连续下发，两轴各自执行梯形轨迹，没有硬件同步触发/同时到达保证。

默认离线：

```bash
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py move --yaw-deg 5
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py move --pitch-deg -3
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py move --yaw-deg 5 --pitch-deg -3
```

默认角度是相对实测当前姿态的增量。`--absolute` 改为配置坐标系中的绝对目标。
真正执行时，先读位置/速度/故障，检查范围，所选轴进入空闲、设置模式 2、预装当前位置目标并读回验证，才使能并下发最终目标。
到位需实际位置、速度连续三次满足条件，不能把写指令 ACK 当成已经到位。
未选择的轴不写控制命令。

成功后默认保持目标。`--release` 会在完成后失能；异常/Ctrl+C 尝试使已操作的轴失能。
**失能不是机械制动，俯仰负载可能下落**；模式切换时也会短暂失能，首次需支撑好云台。
如果空闲状态不接受当前位置预装，程序会在使能前结束，不能跳过该错误直接使能。

接口核对和读状态：

```bash
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py interfaces
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py setup
# setup 只打印当前身份匹配接口的启用命令，不执行。确认后才手动运行打印的两行。
# 接口 UP 后，下面仅发寄存器读取，不切模式、不使能：
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py status --execute
```

停用 BGC 并正确设置 `control_owner` 后，运动命令加 `--execute` 才真实运行。
直连 CAN 独立失能入口（可从另一个终端调用）：

```bash
python3 src/svtrobo_swerve/scripts/jc_gimbal_sample.py stop --axis both --execute
```

需要注意的协议细节：

| 数据 | 单位/编码 |
|---|---|
| 请求/回复 CAN ID | `0x600+ID` / `0x580+ID` |
| 实时位置寄存器 `0x0008` | signed32 大端 /100 度 |
| 实时速度寄存器 `0x0006` | signed32 大端 /100 rpm |
| `0x2A` 写回复位置 | signed24 大端 /100 度 |
| `0x2A` 写回复速度 | signed16 **整数 rpm**，不除100 |
| `0x2A` 电流 | signed16 /100 A |
| PVT 指令 | `25 [signed32角度×100] [uint16整数rpm] [1..100力矩百分比]` |

原厂直接 Nm 力矩寄存器的倍率在表格和示例间有冲突，因此本 sample 不提供该接口。

## 6. 本机新增适配器造成的 CAN 编号变化

后续已恢复原机器人 can0..3，并将启动时存在的云台适配器命名为 `can_gimbal`；已部署开机依赖，详情见 [CAN 接口固定映射](can_interface_mapping.md)。以下表格保留故障发生时的枚举记录，不是修复后的当前映射。

2026-11-04 只读检查结果：

| 当前接口 | USB 接口 / 通道 | 角色 |
|---|---|---|
| can0 | `1-4.1:1.0` / 0，`0c72:000c` | 新云台 USB-CAN，描述符 `XCAN-USB` |
| can1 | `1-4.4.1:1.0` / 0 | 原 can0：左臂 |
| can2 | `1-4.4.1:1.0` / 1 | 原 can1：右臂 |
| can3 | `1-4.4.2:1.0` / 0 | 原 can2：底盘转向 |
| can4 | `1-4.4.2:1.0` / 1 | 原 can3：轮毂 |

所有接口当时均 DOWN。旧 `svtrobo-can.service` 检查到身份不符，主动拒绝配置，因此底盘服务未启动。
后续仅启用了新云台 can0 进行只读查询；没有改变原机器人四路接口或重启底盘。**恢复原机器人前必须统一修复接口持久命名/映射，不能仅删身份校验或只改底盘启动脚本。**

这些适配器没有唯一 USB 序列号，`ID_SERIAL=_XCAN-USB` 不是唯一序列号。
云台示例按 **完整 USB 拓扑路径 + VID/PID + 通道** 匹配，接口数字变化不会误用；更换 USB 插口则需重新核对配置。

## 7. 验证与后续接入

离线测试覆盖厂家黄金报文、负数/字节序/单位、轴选择、双轴下发、反馈和超时、停止清理、设备身份、BGC 所有权等。

本机最新验证结果：`colcon build --packages-select svtrobo_swerve` 成功；145 项离线测试通过（JC 94、BGC 51），包含现场重复回复与 5.1 V 读数的回归测试。两个脚本的安装版本与源码一致，三个 BGC 离线示例均可通过 `ros2 run` 运行。已安装用户级 `pyserial 3.5`。当前仅云台 can0 已启用并发送过只读查询，原机器人 can1..4 均 STOPPED；没有发送任何使能/运动/失能指令，底盘服务停止。记录见 `log/gimbal_can_20261104/result.json`。

```bash
cd ~/svtrobo_4ws
python3 -m pytest -q src/svtrobo_swerve/test/test_jc_gimbal_sample.py \
  src/svtrobo_swerve/test/test_bgc_gimbal_sample.py
```

首次实测顺序：接好 BGC 串口 → 核对新增串口 → 单轴短脉冲确认方向 → 双轴短脉冲 → 再读取 CAN 实际角度，与相机朝向对应。
当前 sample 没有宣称“物理试验通过”。后续将 yaw/pitch 编码器角度加入关节状态，并标定机身→云台→相机的安装变换，再接入 MuJoCo/规划器。
BGC 的速度积分不能直接当成实际相机姿态；增稳会主动补偿车身运动，应使用真实关节反馈与相机 IMU 等信息。
