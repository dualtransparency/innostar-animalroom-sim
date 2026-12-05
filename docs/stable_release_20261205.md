# Dengo 稳定软件快照 · 2026-12-05

当前主仓库：<https://github.com/dualtransparency/innostar-animalroom-sim>。本文记录迁移前的稳定快照；当前整合方式见 [仓库整合记录](repository_integration_20261205.md)。
稳定分支：`stable/dengo-2026-12-05`  
版本标签：`stable-2026-12-05`

这是当前机器人控制、传感器采集、MuJoCo 场景及 Agent 软件的可追溯代码基线。“稳定版本”指保存已完成的软件与验证状态；新实验室任务链尚未完成现场真机验证，不表示所有硬件功能、动力学、传感器外参或定位精度都已验收。

## 保存范围

本版本包括底盘及 F710 控制、双臂和 O6 手控制、升降接口、里程计、路线和动作规划、局部障碍恢复、ZED RGB/CPU 深度/IMU、Tiny-1C 热红外与温度、四向测距、整机 MuJoCo 模型、统一 UI、动物房场景适配、实验室执行策略以及 OpenRouter / PydanticAI 规划 harness。

当前实验室策略提供：

- **Laboratory validation / Real animal room** 两种环境选项；真实动物房暂为准备模式。
- 可修改的 3 × 8 m 初始模板、左右货架及货架占地、地面起点和身体朝向。
- 同一操作队列驱动仿真预览和真机适配：到点、朝向调整、臂手示意、停留、采集、返回。
- 固定地图目标、实测完成确认、单次执行票据、跨阶段 B/Stop、独立任务监督线程。
- 障碍事件保留剩余任务，有限等待/绕行后继续，反复受阻保存重新规划上下文。
- 实验室 RGB/热红外为观察与记录用途，不要求设备箱与仿真动物的视觉内容一致。
- 环境配置、地图参考和对齐身份进入 harness 上下文、缓存与记忆作用域。

ROS 包名与部分服务名保留 `svtrobo`，以维持现有部署兼容；界面使用 Dengo / Innostar Animal Care 名称。

## 本次验证边界

完整实验室预演、模拟行人暂停/清除后继续，以及共享任务经编译器、预览、适配器和执行监督器的离线链路已通过。实际加载的 MuJoCo 模型完成 **189 个采样姿态**的静态几何筛查，未发现碰撞候选。物理执行相关自动测试使用测试替身反馈。

实验室软件更新期间没有下发真机运动指令，没有重载底盘、CAN、机械臂或手的控制服务。新版后端能力字段与 F710 跨阶段停止字段需要下一次有人在旁的维护阶段加载，当前运行的旧控制进程不能被视为已获得新机制。

以下仍需现场验证：真实可用尺寸和货架占地、起点中心与朝向、里程计误差与漂移、真实障碍暂停/恢复、手臂包络、相机外参及低层视线、热红外测温校准、升降换算与机械限位。当前默认实验室任务没有自动升降，也没有完整动力学或接触验证。

## 快照组织与依赖

主代码、文档、配置、部署模板、整机 URDF/MJCF/网格、UI 资源、工装文件及测试进入版本控制。动物房依赖固定为：

```text
repository: https://github.com/dualtransparency/innostar-animalroom-sim
commit:     10c19679c8c9ff21efa1e45ae65de66c75efb38b
path:       external/innostar-animalroom-sim
```

模型与源资源约为数百 MB 量级，文件以普通 Git 对象保存，无需为单个超大文件引入 Git LFS。原始模型 ZIP 与已展开模型不重复入库。`node_modules` 用 package 清单重建；GUI 与 Agent 环境使用已有的精确版本 requirements 文件重建。

以下内容保持在主机上，不作为源码快照发布：

- `build/`、`install/`、`log/`、虚拟环境、Python 缓存及生成的模型。
- 实际图像/视频/温度序列、Agent 本地记忆、运行时状态与历史备份。
- 主机生成的 systemd 文件、Windows 上位机及重复归档。
- CAN 驱动维护中的下载包、编译工具链、对象文件及模块二进制；保留其有用的补丁、源码和说明。
- API 密钥、主机密码和其他本地凭据。

Tiny-1C 的本地 SDK 二进制没有随本次代码快照提供。源码、头文件、固定来源、哈希及许可记录保留。`scripts/restore_release_dependencies.py` 默认检查依赖；显式 `--fetch-tiny1c-sdk` 可以获取并核对固定哈希的 SDK 文件，不代表独立确认了厂商二进制再分发许可。SDK 缺失时，CMake 可以跳过可选热红外采集目标。

导出的旧 LinkerHand `setting.yaml` 的 `PASSWORD` 字段为空，不保存主机 sudo 密码。这个旧 SDK 的自动 CAN 配置与当前主机的接口命名/启动服务分开；不要用它覆盖当前运行配置。原供应商 README 在导出树中保存为 `docs/vendor_chassis_README.md`。

## 复现软件，不启动真机

目标平台为 Ubuntu 22.04 / ROS 2 Humble / Python 3.10。不要覆盖正在控制机器人的工作目录；先在独立目录审查。下例使用约定路径，要求该目录尚不存在：

```bash
git clone --recurse-submodules --branch stable/dengo-2026-12-05 \
  https://github.com/On-The-Ways/Dengo.git ~/svtrobo_4ws
cd ~/svtrobo_4ws
git submodule update --init --recursive
python3 scripts/restore_release_dependencies.py --check

python3 -m venv .venv-whole-robot
.venv-whole-robot/bin/python -m pip install \
  -r simulation/requirements-whole-robot.txt
bash scripts/setup_facility_agent.sh
bash scripts/setup_facility_agent.sh --check
```

OpenRouter 密钥保存在本地 `~/.config/dengo/openrouter.env`，文件权限设为 `0600`，变量名为 `OPENROUTER_API_KEY`。此处不提供密钥示例值；复制源码不会自动恢复凭据或本地任务记忆。

CAN USB 拓扑、ZED 序列号对应的标定、轮组零位、关节映射和升降基准均属于当前机器人记录；另一台主机或机器人需要核对。`deploy/` 的模板与安装脚本是部署材料，不会因克隆或运行仿真而自动安装或重启服务。

编译仅在 Linux 机器人主机上手动进行：

```bash
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
colcon build --packages-select svtrobo_swerve
source install/setup.bash

# 先关闭已有 MuJoCo 窗口，避免同时加载两个大型模型。
# 此命令只打开纯仿真，不创建真机执行客户端。
bash scripts/start_digital_twin.sh \
  --simulation-only --scenario lab --windowed
```

## 下一次真机验证

先实测区域及货架，再在地面标记底座中心和身体正前方。按[实验室执行 SOP](laboratory_execution_sop.md)完成静止反馈检查、人工对齐与预演，然后在有人旁观的情况下加载匹配控制版本并启动一次任务。刚体起点对齐不会消除行驶中的里程计漂移，也不替代真实动物房的地图配准和定位。

详细架构见 [Agent harness](facility_agent_harness.md)，继续开发记录见[实验室交接](resume_20261205_laboratory.txt)。
