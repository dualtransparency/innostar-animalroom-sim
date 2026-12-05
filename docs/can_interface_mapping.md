# 本机 CAN 接口固定映射

## 2026-11-06：云台热插拔隔离

已新增并部署 `deploy/udev/70-svtrobo-gimbal-can.rules`：只匹配完整 USB 路径 `1-4.1:1.0`、VID/PID `0c72:000c`、通道 0 的云台，设备 add 时命名为 `can_gimbal`。本机两个原有适配器没有唯一 USB 序列号，因此继续按固定 USB 插口与通道绑定原 can0..3；不要按插入先后或硬编码 can4 识别云台。

当前云台已在原服务保持运行时从 can4 独立改名为 can_gimbal，并设为经典 CAN 1 Mbps；未修改原 can0..3 的名称、ifindex、UP/DOWN 状态或波特率。规则仅 reload，未对全机执行 udev trigger，未拔插设备做验证。

新增 `restore_can_names.py --gimbal-only`：核验四路原机器人身份/名称后，仅处理云台；允许原接口保持 UP。云台需要改名时必须 DOWN，已经命名正确则幂等成功。原完整开机模式的全接口 DOWN 检查保留，不用于在线云台热插拔维护。

```bash
cd ~/svtrobo_4ws
# 仅检查，不发电机指令
python3 scripts/restore_can_names.py --gimbal-only --check
# 仅在云台需要改名且其接口 DOWN 时使用，不会重启机器人服务
sudo python3 scripts/restore_can_names.py --gimbal-only --apply
```

云台脚本还会按 USB 路径+VID/PID+通道再次核验设备，不单凭接口名字打开总线。更换 USB 插口需显式更新规则及配置。首次接入只启用云台接口；没有安装云台自动运动服务。

以下为 11 月 4 日恢复原机器人编号的记录。

2026-11-04：插入新云台 USB-CAN 后，Linux 首先把它枚举成 can0，原四个机器人接口变成 can1..4。旧驱动按 can0..3 工作，身份校验正确拒绝启动。现已按物理 USB 身份恢复映射，并部署开机命名步骤。

| 名称 | 物理 USB 接口 | VID:PID | dev_id | 用途 |
|---|---|---|---:|---|
| can0 | 1-4.4.1:1.0 | 0c72:0011 | 0 | 左臂、左手 |
| can1 | 1-4.4.1:1.0 | 0c72:0011 | 1 | 右臂、右手 |
| can2 | 1-4.4.2:1.0 | 0c72:0011 | 0 | 底盘转向 |
| can3 | 1-4.4.2:1.0 | 0c72:0011 | 1 | 底盘轮毂 |
| can_gimbal | 1-4.1:1.0 | 0c72:000c | 0 | 可选云台 |

实际校验还包含完整 `/sys/devices/pci0000:00/0000:00:14.0/usb1/...` 路径。适配器没有唯一 USB 序列号，换物理 USB 插口后不能假定映射仍成立。若云台在命名服务执行之后才热插入，它可能保留新的 canN 名称；云台 sample 继续按设备身份寻找接口，原机器人名称不受影响。

实现：`scripts/restore_can_names.py`，默认仅检查；显式 `--apply` 才改名，不设置波特率、不启动接口、不发送 CAN 帧。所有已识别接口在需要改名时必须 DOWN；先移到临时名，再分配最终名，避免名称冲突。名称已正确时可在接口 UP 状态下重复核对。未知设备占用目标名称、身份不符或设备未齐时不会猜测映射。

开机顺序：

1. `svtrobo-can-names.service` 等待四个原有 CAN 通道出现，最多 30 秒，完成命名。
2. `svtrobo-can.service` 配置底盘 can2/can3。
3. `svtrobo-base.service` 读取轮毂故障，启动手柄和底盘驱动，等待回中和新的 A 按键。
4. 上肢 CAN/上肢采集直接依赖命名服务；轮式里程计依赖底盘 CAN 配置，避免绑定改名前的接口。

文件位于 `deploy/systemd/svtrobo-can-names.service` 与相关 `*.service.d/10-stable-names.conf`，已部署到 `/etc/systemd/system/`。命名服务由依赖拉起，无需额外 enable。

本次改名前先停止上肢采集和轮式里程计，释放旧接口绑定；改名后已重新启动这些只读服务。云台接口保持 DOWN，未使能云台。命名逻辑 14 项离线测试通过，本次在线改名成功；尚未为了验证而重启整机。

检查命令（不发送电机控制指令）：

```bash
cd ~/svtrobo_4ws
python3 scripts/restore_can_names.py --check
systemctl status svtrobo-can-names.service svtrobo-can.service --no-pager
ip -brief link show type can
python3 -m pytest -q src/svtrobo_swerve/test/test_restore_can_names.py
```

不要在驱动运行时改名。接口需要重新映射时，应先结束运动并停止所有使用 CAN 的服务，再处理接口，避免已打开的 socket 继续绑定旧的物理通道。
