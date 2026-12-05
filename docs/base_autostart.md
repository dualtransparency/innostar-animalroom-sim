# 本机底盘与 F710 自启动

2026-10-16：按用户要求取消额外维护锁。正常开机自动启动底盘 CAN、底盘驱动、升降、状态反馈、F710 和运行保护；摇杆回中后按一下 A 即可遥控，不需要 Codex、终端解锁或一直按住 A。

本方案使用已验证的 `svtrobo_swerve`，不加载旧 `svtrobo_ws`、旧网页控制或旧 Node API。双臂、灵巧手运动驱动仍未加入自启动；2026-10-16 新增的关节、测距、相机只读采集由独立服务管理，见 [peripheral_telemetry.md](peripheral_telemetry.md)。标定零位和轮毂方向仍从 `src/svtrobo_swerve/config/params.yaml` 读取，不要用供应商默认文件覆盖本机标定。

## 开机流程

1. `multi-user.target` 自动启动 `svtrobo-base.service`，无须桌面登录。
2. 依赖的 `svtrobo-can.service` 等待 CAN 设备出现（最多 30 秒），核对底盘 USB 口和通道后，只配置 can2/can3 为经典 CAN 1 Mbps。
3. 启动前检查自动等待升降串口出现和两路轮毂故障查询有回复（最多约 45 秒）。这里只读故障，不写电机使能、目标或故障复位。真实故障、BUS-OFF、速率错误和重复控制进程会直接中止启动。
4. 驱动与遥控节点启动。F710 设备未就绪时遥控保持零输出并自动尝试连接。手柄回中、按键释放后，按一下 A 启用运动控制。

`~/.config/svtrobo/boot-inhibit` 已退出启动流程，安装脚本会备份并删除遗留文件，以后不会重新创建。`base.lock` 只是防止两套底盘进程同时运行的自动互斥文件，不需要人工操作。

USB 接线按当前已确认布局保留：底盘适配器位于 `1-4.4.2:1.0`，通道 0/1 分别为 can2/can3；机械臂适配器位于 `1-4.4.1:1.0`。两台适配器没有独立 USB 序列号，因此启动脚本会检查物理 USB 位置及 `dev_id`。发现编号与位置不符会在配置 CAN 前报错，不会把机械臂接口当作底盘。当前没有自动重命名 CAN 接口；更换 USB 接口或出现枚举顺序变化时，需要先核实映射再调整配置。

## 手柄与速度

F710 使用 **D 模式、MODE 灯灭**。启动时摇杆回中、A/B 和升降键释放，再按一下 A。启动时按住 A、摇杆偏转、USB 重连都不会自动恢复上次启用状态。B 停止并锁定；恢复时回中、释放按键，再按 A。

- 左摇杆上下前后走，左右横移；右摇杆左右转向。官方程序在倒车时会反转右摇杆的转向逻辑。
- RT 点按加一档，LT 点按减一档；长按不连续加档。
- 默认平移上限 0.10 m/s，每档 0.05 m/s，最高 0.50 m/s。斜向平移限制合成速度，轮毂另限 50 rpm。
- 转向指令上限随档位从 0.20 到 1.00 rad/s；实际角速度还受底盘几何参数和轮速限制。
- RB 升、LB 降，升降速度维持 100。
- 参数集中于 `src/svtrobo_swerve/config/manual_base.yaml`，本次没有提高速度。

USB 断开和 ROS 指令中断已有停止/重新解锁处理。Linux joystick 仅在数值变化时产生事件，“没有新摇杆事件”不能证明无线掉线。接收器仍插着、手柄电池耗尽或无线失联的实际行为尚待现场测试；ROS 软件心跳不代表无线链路存活。B 是软件停止，实体急停仍需可触及。

## 部署与检查

本次只修改外部启动脚本和服务配置，不需要重新编译 ROS 包。安装脚本备份并停用旧桌面启动项及 `~/t_launch.sh`，清理旧底盘 overlay，安装服务和 F710 规则，执行 `daemon-reload` 和 `enable`；不会启动、停止或重启当前运行的控制，也不会对运行中的手柄重放 udev 事件。

```bash
cd ~/svtrobo_4ws
sudo /usr/bin/python3 scripts/install_base_autostart.py
systemctl is-enabled svtrobo-base.service
systemctl status svtrobo-base.service --no-pager
journalctl -u svtrobo-can.service -u svtrobo-base.service -n 60 --no-pager
```

正常重启后不需要执行上述命令。首次在其他板端部署、或修改 ROS 源码后，在控制停止时编译：

```bash
cd ~/svtrobo_4ws
sudo systemctl stop svtrobo-base.service
source /opt/ros/humble/setup.bash
colcon build --packages-select svtrobo_swerve
source install/setup.bash
sudo /usr/bin/python3 scripts/install_base_autostart.py
# 操作员在场且准备运行时
sudo systemctl start svtrobo-base.service
```

## 故障与检修

任何节点退出都会结束整组节点。轮毂/舵轮故障、CAN 反馈丢失、遥控心跳中断，以及电流达到 12 A 或达到 6 A 持续 0.5 秒都会停止服务。这两个电流值是调试保护阈值，不是厂商额定值。硬件故障不会自动复位；服务故障退出后不会自动重启。服务结束后额外写零轮速、取消轮毂使能。

需要接线检修、并明确希望下次开机也不运行时，可执行 `sudo systemctl disable --now svtrobo-base.service`，再按硬件要求断电。检修结束后执行 `sudo systemctl enable svtrobo-base.service` 恢复下次开机启动。它们是检修管理命令，不属于日常开机流程。

日志在 systemd journal 和 `~/.local/state/svtrobo/`。保护记录采用 5 MiB × 4 文件轮转；迁移备份在工程 `log/autostart_backup_*`，目录仅所有者可读，可能包含旧脚本中的凭据，不应提交到仓库。这些目录已加入根目录 `.gitignore`。

## 验证范围

离线测试覆盖冷启动延迟恢复、等待超时、故障不重试、不写运动帧、USB 身份核对、迁移幂等、安装不重启控制，以及 A/B 和断开重连行为。

```bash
python3 -m unittest discover -s src/svtrobo_swerve/test -v
bash -n scripts/start_base.sh
systemd-analyze verify deploy/generated/svtrobo-base.service deploy/generated/svtrobo-can.service
```

2026-10-16 部署保留当前已运行的底盘会话，没有执行机器人重启或运动测试。完整断电开机流程仍需在实际下次开机时验证；配置检查不能替代这一验证。

后续实测：本次开机底盘于 17:23:15 自动启动；18:01 两块 CAN 适配器的上游 USB 集线器断连后，底盘保护退出，当前保持停止。接口重新枚举不会自动恢复其 CAN 速率；故障后须先核对设备身份并恢复底盘 CAN 配置，再按已有条件启动。详细证据与当前状态见 [resume_20261016.md](resume_20261016.md)。只读感知恢复不会触发底盘重新使能。

19:51 更新：用户确认可能碰到集线器并要求恢复。重新核对 USB 通道后恢复 CAN、只读故障查询通过，底盘已启动；F710 重新插接后识别为 D 模式，唤醒/回中确认，A 单击遥控可用。没有修改底盘参数、速度档位或增加启动锁。
