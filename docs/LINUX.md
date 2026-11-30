# Linux 安装与排错

## 隔离部署

仅需 Git 工作树中的资源即可运行，两份 `.blend` 和 CAD 均不是运行依赖。推荐 CPython 3.12，直接依赖在 `requirements.txt`，传递依赖在 `constraints.txt`。脚本建立项目专用 `.venv`，不会升级系统 MuJoCo／ROS／现有机器人 Python 包。

`scripts/launch.sh` 会清除 `PYTHONPATH`、`PYTHONHOME`，避免已 source 的 ROS 工作空间注入其他 Python 版本的包。它不会清除系统图形驱动路径；若旧 Conda／ROS 的 `LD_LIBRARY_PATH` 导致 GL 冲突，请在未 source ROS 的新终端运行。不要把 ROS Humble 的 Python 3.10 包复制进本项目 Python 3.12。

Ubuntu 24.04：安装 README 列出的 apt 包，然后运行 setup。Ubuntu 22.04：使用已有 Python 3.12 或独立 Conda 的 Python 3.12，不更换 `/usr/bin/python3`。其他发行版需等价的 venv、GLFW、OpenGL/EGL、DejaVu 字体；非 x86_64 尚未验证。

离线部署前可在相同 Linux 架构、Python 3.12 的联网机器下载 wheel：

```bash
python3.12 -m pip download -r requirements.txt -c constraints.txt -d wheelhouse
python3.12 -m venv .venv
.venv/bin/python -E -m pip install --no-index --find-links wheelhouse -r requirements.txt -c constraints.txt
```

## 图形运行

桌面查看需要有效 `DISPLAY` 和可用 OpenGL 上下文。普通 SSH 没有桌面时，不能直接弹出主界面；使用远程桌面，或者运行离屏巡检。

```bash
# NVIDIA/兼容 EGL 驱动，无窗口运行
MUJOCO_GL=egl .venv/bin/python -E -m sim.doctor --render
MUJOCO_GL=egl .venv/bin/python -E -m sim.run_dog_inspection --headless --max-targets 2 --capture-evidence
# 无 GPU 或 EGL 初始化失败，安装 libosmesa6 后用 CPU 渲染
MUJOCO_GL=osmesa .venv/bin/python -E -m sim.doctor --render
MUJOCO_GL=osmesa .venv/bin/python -E -m sim.run_inspection --headless --max-targets 2 --capture-evidence
```

大场景包含较多笼网和标签，软件渲染会慢。界面显示默认按真实时间推进；离屏仿真的墙钟时间取决于 CPU、渲染后端、是否保存图像，不能与“巡检仿真时间”混为一谈。

若 `No module named tkinter`，新单窗口 UI 本身不要求 Tk；只有旧传感器工具的可选 GUI 测试用到它。系统 Python 对应安装 `python3-tk`；Conda Python 需要其自己的 tk 包。

## 常见错误

| 现象 | 检查 |
| --- | --- |
| 无法安装锁定 NumPy／SciPy | 确认 Python 3.12、Linux x86_64，网络源可访问；不要直接改锁文件规避版本错误 |
| `glfw init failed` | 检查 DISPLAY／远程桌面与显卡驱动；无桌面使用 headless + EGL/OSMesa |
| `EGL_NOT_INITIALIZED` | 检查 GPU 驱动；尝试 OSMesa 路径 |
| 找不到模型纹理／网格 | 应完整 clone 仓库，不能单独复制场景 XML；相对目录关系需要保留 |
| MuJoCo 原生 Viewer 中机器人不巡检 | 使用 `scripts/launch.sh`，它运行任务与控制循环 |
| 每次启动不从预期位置开始 | 设置 `--start-door`、`--first-room`；UI 选项更改后按 Restart／R |
| 私有仓库 404 | 使用仓库拥有者或已授权协作者账号登录 GitHub CLI |

所有记录保存在 `artifacts/`，不会被提交。录制前检查磁盘空间；F9 录制的是整个主界面，`--video` 则是另一路仿真视角视频。
