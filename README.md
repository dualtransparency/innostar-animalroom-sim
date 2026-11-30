# InnoStar 动物房自主巡检仿真

当前稳定快照：猴房 + 小型比格犬房，共用轮式双臂机器人、升降平台、两轴云台、RGB／深度／合成红外、自动门、空间语义图和单窗口巡检界面。仅包含当前使用的工程，不收录旧模型、旧录像、备份或本机虚拟环境。

| 场景 | 房间 | 双层笼单元 | 独立笼位／模拟动物 |
| --- | --- | ---: | ---: |
| 猴房 | W321 每侧 11 个；W322、W323 每侧 15 个 | 82 | 164 |
| 犬房 | 1307、1308、1309、1310，每房两侧各 5 个 | 40 | 80 |

房间按已确认的新规格延长，属于设计方案，不应视为原 CAD 的现场实测尺寸。每个独立笼位默认观察 **10 秒仿真时间**。

## 另一台 Linux 快速运行

推荐 Ubuntu 24.04 x86_64、Python 3.12、有 OpenGL 支持的桌面。无需已有 Blender、MuJoCo、ROS 或在线 API；MuJoCo 安装在本项目 `.venv`，不覆盖另一台机器已有机器人环境。

```bash
# 先以有权限的 GitHub 账号登录；仓库是私有的
gh auth login
gh repo clone dualtransparency/innostar-animalroom-sim
cd innostar-animalroom-sim
sudo apt-get update
sudo apt-get install -y python3.12-venv python3-tk libgl1 libegl1 libglfw3 libosmesa6 fonts-dejavu-core make
PYTHON_BIN=python3.12 bash scripts/setup_linux.sh
bash scripts/launch.sh monkey
```

另开终端运行犬房：

```bash
cd innostar-animalroom-sim
bash scripts/launch.sh dog
```

Ubuntu 22.04 自带 Python 3.10，不能直接用这套锁定依赖。请用已有的 Python 3.12，或先建立独立 Conda 环境 `conda create -n innostar-python python=3.12`、`conda activate innostar-python`，再执行 `PYTHON_BIN=python bash scripts/setup_linux.sh`。详细排错见 [Linux 安装](docs/LINUX.md)。

## 巡检与界面

```bash
# 指定房间优先，并从该门外开始；仍巡检全部房间
bash scripts/launch.sh monkey --first-room W322 --start-door D-W322
# 仅一个犬房，正对机器人视角
bash scripts/launch.sh dog --first-room 1308 --start-door D-1308 --scope room --viewer-camera front
# 从启动即录制完整主窗口
bash scripts/launch.sh monkey --record-ui
```

- Space／P：暂停；R：以界面所选房间和门重新开始；G：跟随／全局／正面视角。
- M：自动／手动切换；手动模式按住 W/S 前后、A/D 转弯；松开即停止。
- 手动模式使用升降、pan、tilt 滑条；J 选择机械臂关节，`-`／`=` 调整关节。
- F9：开始／结束窗口录像；N：夜间；B：RGB 标注开关；F：场景图聚焦。场景图支持拖动、滚轮缩放和自动聚焦。
- 右栏 RGB、深度、合成红外、Scene Graph；当前任务、房间、笼位和下一节点均保留。

运行结果只写入被 Git 忽略的 `artifacts/`。原生 MuJoCo Viewer 直接打开 XML 只能物理播放，**不会启动巡检任务**；请用上述 Python 入口。

## 工程划分

| 目录／文件 | 用途 |
| --- | --- |
| `sim/` | 共用巡检、定位、导航、门状态机、云台、动物运动、传感器和界面 |
| `assets/` | 猴房最新 MJCF、语义 JSON、笼位纹理 |
| `assets/dogroom/` | 犬房对应资源 |
| `assets/**/environment.xml` | 去除现有机器人的环境，供其他机器人集成 |
| `robot/` | 当前机器人 MJCF、URDF、网格、参数和可重建脚本 |
| `config/` | 场景尺寸、巡检参数、原始输入校验信息 |
| `scripts/` | 安装、启动、场景／Blender 重建和发布工具 |
| `examples/compose_robot.py` | 外部机器人 MJCF 组合示例 |
| `tests/` | 资源、导航、门、观测、界面和集成回归测试 |

## Blender 与原始建模输入

为了保持 Git 仓库轻量，**当前两份原生 Blender 工程**及原始 CAD／犬房尺寸图放在同一个私有仓库的 [Release](https://github.com/dualtransparency/innostar-animalroom-sim/releases/latest)，不是旧版本：

```bash
gh release download --pattern 'blender-current.zip' --pattern 'source-inputs.zip' --pattern 'SHA256SUMS.txt' --dir release-assets
# SHA256SUMS 包含所有附件；只下载部分时可逐个核对对应行
unzip release-assets/blender-current.zip -d .
blender blender/monkey.blend
blender blender/dog.blend
# 只有需要查看原 CAD 时才解压，运行仿真不需要它
unzip release-assets/source-inputs.zip -d .
```

Blender 4.2+ 可从 `scene.json` 重新生成模型：安装构建依赖 `.venv/bin/python -E -m pip install -r requirements-build.txt -c constraints.txt` 后使用 `make blender-monkey` 或 `make blender-dog`。重建会生成新的衍生模型，不会覆盖 Release 中保存的手工编辑原件。所有 Blender 文件是空间资产；动物连续运动由 MuJoCo 中的程序生成，不是 Blender 时间轴动画。

## 验证与机器人集成

```bash
make doctor
make test
make smoke
.venv/bin/python -E examples/compose_robot.py --scenario dog --robot /path/to/your_robot.xml
```

[机器人集成说明](docs/INTEGRATION.md) 区分环境导入、关节／传感器映射及真实 ROS／硬件连接。当前控制器是本地 Python 的确定性模块，不依赖 GPT、线上服务或 API 密钥。**任意机器人不能只换 URDF 就获得完整自主巡检能力**；需要适配其底盘、关节、相机和控制接口。尚未得到目标机器人的型号／ROS 版本，因此本仓库验证的是模型组合接口，不是假称已完成真机集成。

技术边界和模块介绍见 [架构说明](docs/ARCHITECTURE.md)，迁移验证结果见 [发布验证](docs/VALIDATION.md)。另附 [当前云台概念渲染](docs/GIMBAL_CONCEPT.md)（Release 附件，不是可制造 CAD）。红外是合成表面辐射代理，不是真实体温；深度是理想几何深度，不是 ZED SDK；bbox／骨架为仿真真值投影，不是已训练识别网络。
