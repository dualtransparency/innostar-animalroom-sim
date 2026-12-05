# Tiny-1C 图像、温度与整机 MuJoCo 接入

## 本机验证状态（2026-11-29）

**用户换上另一台 Tiny-1C 后，本机已取得真实热图、逐像素温度和连续录制，并接入 MuJoCo。** 相同采集流程无需增加设备初始化命令即可出图，说明本机 Linux 软件链路可用。旧相机或其连接组件的具体问题尚未确定，不能据此断言是哪一个零件损坏。

新相机这次枚举为 USB bus 1 / device 31；旧相机复查时是 device 24。两者均为 `0bda:5840`，通用序列号 `200901010001` 不能用于区分实物；USB 地址也会随重插变化。

实测证据在 `log/tiny1c_20261129/replacement/`：

| 项目 | 已验证结果 |
|---|---|
| 连续采集 | 848 帧，帧间跨度 33.88046 秒，约 24.99966 fps |
| 数据格式 | 256×192 图像 + 256×192 小端 uint16 原始温度 |
| 温度有效帧 | 623 帧；最初 225 帧处于 9 秒预热期 |
| 源序列丢帧 | 0（本次记录的源序列统计） |
| 录制状态 | `sequence_01/manifest.json` 为 `complete=true` |
| 离线导出 | `export_1fps/` 已导出 34 帧 PNG、原始及摄氏 NPY、CSV |

数值依据 `validation_summary.json`；录制最后一帧最低 14.41°C、最高 30.66°C、中心 18.16°C。这些是协议换算值，**尚未做独立温度精度校准**。

`svtrobo-thermal-telemetry.service` 已安装、启用并自本地时间 20:55:43 运行（本次验证快照），开机自动采集；默认仅维护实时缓存，不持续录盘。MuJoCo 已加载热图 UI，概览显示“热红外 / Tiny-1C”，F11 展示模式上方并排显示左眼 RGB 与 CPU 双目深度，下方显示热像。本轮未发出机器人运动指令。

最终 `replacement/final_live_health.json` 快照帧龄约 0.087 秒、约 25 fps、源序列缺口为 0，热图与温度 NPY 哈希一致；已目视验证全屏实时热图，截图为 `replacement/dashboard_fullscreen.png`。底盘 `base.service` 仍为 failed、`social` 仍为 inactive，沿用此前 USB 断连状态；本轮未恢复运动服务，热像接通不代表整机运动控制全部在线。

## 旧相机诊断历史（已停止，非当前在线状态）

旧相机在集线器 `1-4.1` 枚举为 USB 2.0 / 480 Mbps，支持 YUYV 256×192、256×384、25 fps。V4L2 和 SDK 普通取流、显式 `preview_start` 对照均无完整图像；`integration_01` 记录 0 帧、`complete=false`。

进一步的 `recheck/packets.log` 确认 12 秒收到 96030 个非空 ISO 包、共 1152360 字节，每包只有 12 字节 UVC 头，没有像素数据或 EOF/FID 翻转。固件、芯片、日期、项目及序列号查询均为全零；不能把 SDK 返回 0 当作红外模组正常响应。Windows 原程序及 DLL 的正常启动路径未发现遗漏的 GPIO／电源初始化命令。内核 claim 警告本身也不等于控制读取失败，应结合实际 USB 返回值判断。

上述结论仅适用于旧相机当时的连接组合；更换相机后的有效图温记录另存于 `replacement/`。用户已说明旧设备此前能在 Linux 普通 webcam 应用出图，无需继续等待这一问题的回复。当前不再继续旧相机诊断，不盲发复位、校准或固件命令。

SDK 使用期间独占该相机 Video 接口，退出时只恢复同一设备的 UVC 驱动；已实测恢复视频节点。不卸载全局 uvcvideo、不重置 USB 集线器，也不操作 ZED 或 CAN。

## 实现与来源

```text
Tiny-1C（唯一 0bda:5840）
  → tiny1c_capture（独立 Linux SDK/libusb 进程）
  → tiny1c_telemetry.py（解码、时间戳、录制）
  → /run/svtrobo-telemetry/thermal.json + JPEG/NPY 双槽
  → 现有 MuJoCo 整机工作台
```

Windows 资料来自用户提供的根目录压缩包。Linux SDK 和示例来自
[Tiny-1C-Python-Bindings](https://github.com/matbeedotcom/Tiny-1C-Python-Bindings)，固定提交、文件哈希、许可原文见 `external/tiny1c_sdk/SOURCE.md`。
该仓库附带预编译 SDK，本项目没有安装 Windows 驱动，也未替换系统 libusb。

温度转换依据 [SDK temperature.cpp](https://github.com/matbeedotcom/Tiny-1C-Python-Bindings/blob/6485cdafe0a0a8dd1fbe1ebab4be0d1fd58abcac/temperature.cpp)，并与
[同 VID/PID 的 Tiny-1C 实现](https://github.com/ithesk/termica-tiny1c)交叉核对。
后一个项目作者只实测了 macOS，不能代替本机 Linux 实测。

256×384 的原始数据上半为 256×192 图像，下半为 256×192 小端 uint16 温度：

```python
temperature_c = raw_temperature.astype('float32') / 64.0 - 273.15
```

不能对温度半帧做 YUYV→RGB 转换后再计算温度。JPEG 是显示图，不是测温数据。
图像、温度、源帧序号和时间戳来自同一缓存副本。时间戳是 **主机 SDK 收到帧的时间**，不是相机硬件曝光时间；管道延迟不会给旧帧重新打新鲜时间戳。

默认预热 9 秒。实物启动时出现的整帧重复 `00 80` 占位数据已明确标为不可用，其温度半帧 `0x8000` 不能当作实测 238.85°C。无效值、未确认温度、过期数据显示“—”；中心坏点不影响有效最低/最高温度显示。
摄氏值是设备协议转换结果，`calibration_verified=false`。发射率、反射温度、距离及现场温标尚未校验，不以人体或普通室温“看起来合理”代替精度校准。

### 温度来源、精度与有效性

本机使用的是相机输出的逐像素辐射测温数据，不是对 RGB、灰度或伪彩图进行 AI 温度估计。[厂家 Tiny1-C 产品页](https://www.raytrontek.com/product/pro-detail-614.htm)说明其使用氧化钒非制冷红外焦平面探测器，感应 8–14 μm 长波红外辐射，并支持全面阵温度输出。探测器本身响应红外辐射，相机内部依据标定和补偿把响应转换为温度编码；这属于非接触辐射测温，不能理解为接触式温度探头直接贴在目标上测量。

本机的数据链路是：相机测温矩阵 → `uint16 / 64 - 273.15` → 摄氏矩阵 → 温度统计与伪彩显示。`tiny1c_telemetry.py` 的 `decode_frame()` 读取独立温度半帧，`preview_bgr()` 再用温度生成颜色。温度不会从 JPEG 颜色反推。当前显示色标随每帧最低/最高温度拉伸，因此不同帧相同颜色未必代表相同温度，应比较数值或原始矩阵。

| 指标 | 含义与本机边界 |
|---|---|
| 编码步长 1/64 K（约 0.0156°C） | 仅为温度数值的量化步长，不是绝对精度 |
| 厂家 NETD <50 mK | 在 25°C、F#1.0、25 Hz 条件下的噪声等效温差，不是 ±0.05°C 测温精度 |
| 厂家工业测温 ±2°C 或读数的 ±2% | 产品标称值；本台具体配置、安装及现场精度尚未核验 |
| 本机 `available=true` | 数据通过启动占位、预热、格式、有效像素等检查；不是准确度保证或统计置信度 |
| 本机 `calibration_verified=false` | 没有用已知温度参考源完成本台现场精度验证 |

厂家另列生物测温模式精度，不能直接套用到当前未核验模式的相机。9 秒启动屏蔽只是排除启动阶段，不能代替热稳定性验证或温标校准。真实表面温度还受目标发射率、反射背景、距离、目标是否填满测量像素及安装窗口等影响；相关环境修正函数可见 SDK `temperature.cpp`，本机尚未读取并核实这些设备参数，也未擅自改写。后续可用黑体或已知发射率、温度稳定且带参考测温的目标，在实际工作距离与温度范围内做多点对照，分别统计偏差与重复性，再给出误差范围，而非编造一个置信度百分比。

## 板端构建及运行

本机为 Linux x86_64，依赖已有的 Python 3、NumPy、OpenCV、libusb-1.0 和编译工具。
CMake 在 SDK 或平台不满足时跳过可选目标，不影响原底盘目标。

```bash
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
colcon build --packages-select svtrobo_swerve
source install/setup.bash

# 离线参数帮助，不接触设备
ros2 run svtrobo_swerve tiny1c_capture --help

# 查看已运行的热像服务；不会打开第二个采集器
systemctl is-active svtrobo-thermal-telemetry.service
systemctl is-enabled svtrobo-thermal-telemetry.service
```

**禁止双开采集。** 当前系统服务已占用相机，不能同时运行手动采集、`--info`、webcam 应用或调试 helper。需要手动录制时先停止这一个服务，完成后恢复；不要停止其他机器人服务。下面命令会采集相机，不会控制机器人运动：

```bash
cd ~/svtrobo_4ws
sudo systemctl stop svtrobo-thermal-telemetry.service

# 录制目录必须为空；换用新名称，勿覆盖本次验证目录
python3 scripts/tiny1c_telemetry.py --duration 35 \
  --record-dir log/tiny1c_sequence_02

# 即使手动采集失败，也应恢复实时采集服务
sudo systemctl start svtrobo-thermal-telemetry.service
```

调试时可在相机服务停止后运行 `ros2 run svtrobo_swerve tiny1c_capture --info`；`--info-during-stream`、`--debug-frames`、`--debug-packets`、`--debug-control` 用于有界诊断。`--start-preview` 是可选对照：旧相机试验无效，新相机标准取流已成功，正常运行不需要它。不写 Flash、不校准、不升级固件。

## 获取数据与导出图像序列

实时 metadata 为 `/run/svtrobo-telemetry/thermal.json`：

- `image`：当前热图 JPEG 的路径及 SHA256；两槽循环复用，读者需校验哈希。
- `temperature`：可用性、最低/最高/中心摄氏值、转换方法和精度校验状态。
- `temperature_frame`：当前二维原始温度 NPY 路径、哈希、尺寸和单位。
- `source_sequence`：SDK 回调序号；时间戳及跳帧统计用于对齐和诊断。
- `recording`：录制状态、目录、已保存帧数。
- `online=false` 或时间过期时不得继续使用旧图温。

录制目录内容：

| 文件 | 内容 |
|---|---|
| `frames.bin` | 原始图温双层帧连续保存，每帧 196608 字节 |
| `timestamps.jsonl` | 每帧偏移、序号、时间戳及温度统计 |
| `manifest.json` | 格式、帧数、完成状态和终止原因 |
| `first_valid_thermal.png` | 第一张温度有效时的显示图；无有效帧时不存在 |
| `first_valid_temperature_raw.npy` | 对应原始温度矩阵 |

默认最多录制 512 MiB，达到后停止落盘但继续实时采集；可用 `--record-max-mib` 调整。
采集结束后离线导出，每帧得到 PNG、原始温度 NPY、摄氏温度 NPY 和索引 CSV：

```bash
python3 scripts/tiny1c_export_sequence.py \
  log/tiny1c_sequence_02 log/tiny1c_sequence_02_export
# 可加 --stride 5，每隔五帧导出一帧。
```

本次实测已经用 `--stride 25` 导出至 `log/tiny1c_20261129/replacement/export_1fps/`，共 34 帧，可直接查阅 `index.csv` 和 `source.json`。若重做导出，请指定另一个空目录。

预热或不可用帧的摄氏数组为 NaN，原始值仍保存。导出程序不访问 USB、CAN 或控制接口。

## MuJoCo 与启动服务

已接入原整机窗口：

- “概览”增加 **热红外 / Tiny-1C** 卡片：热图、最低/最高/中心温度、帧率、记录状态。点击图片可放大。
- “全屏展示 F11”左上视觉卡上下同时显示：上方 **左眼 RGB + CPU 双目深度**，下方 **热红外 Tiny-1C** 及温度数值。深度可用时左眼使用同帧校正图，否则回退为原始左眼。各源分别显示帧率和在线状态，无需切换；深度缺测不影响热像。深度实现及边界见 `docs/peripheral_telemetry.md` 末尾。
- 温度与图像分别判断有效性，断线清空旧数据，不显示假温度。
- 新相机实物热图和温度已进入工作台。完整传感器到真机的空间外参尚未标定，当前是数据面板集成，不是把热图投影到三维环境。

服务模板为 `deploy/telemetry/svtrobo-thermal-telemetry.service.in`，本机渲染文件为
`deploy/generated/svtrobo-thermal-telemetry.service`。采集器独立运行，不依赖底盘、手柄或运动执行服务。
本机已经安装并启用，无需每次开机再由 Codex 手动启动。实时入口是 `/run/svtrobo-telemetry/thermal.json`，默认不持续录盘。以下部署命令用于另一台主机或今后更新配置，不是本机每次使用的必需步骤。

```bash
# 新主机或配置更新时，仅部署热像采集服务
sudo install -m 0644 deploy/generated/svtrobo-thermal-telemetry.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now svtrobo-thermal-telemetry.service

# MuJoCo 界面已在本轮加载；以后修改展示代码时仅重启窗口
systemctl --user restart svtrobo-twin-viewer.service
```

重启窗口前应确保没有正在执行的真机计划，因为窗口关闭会终止其执行会话。
