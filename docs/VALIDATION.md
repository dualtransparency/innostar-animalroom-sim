# 发布验证与适用边界

验证对象是本仓库的可迁移快照，不是原目录里混用依赖的运行环境。原始工程保留不变。

## 已执行的检查

- 创建全新 Python 3.12 虚拟环境，安装锁定依赖；`pip check` 通过。
- 将可分发文件复制到独立临时路径，再创建另一份全新 venv 安装；不拷贝原 venv、缓存、CAD、Blender 或录像。
- 两套完整 MJCF 和两套无机器人环境均可编译；纹理、网格路径为相对路径。
- 61 项自动化测试全部通过（显式开启桌面 GUI 测试）；普通 headless 模式执行同一测试集时，3 项桌面测试按设计跳过。
- 迁移目录内，猴／犬各完成 2 个目标的巡检并保存 RGB、米制深度和观测信息。
- 迁移目录内，不依赖原始 CAD，使用参数化配置完整重建机器人、两种动物房和无机器人场景，重跑模型检查及回归测试通过。
- Blender 4.2.2 成功打开当前两份原生文件：猴房 2411 个对象，犬房 1204 个对象；没有外部图像或链接库依赖。
- 在迁移目录从场景数据重新生成猴／犬两套 `.blend` 和 `.glb` 成功；测试输出不替代用户已编辑的原生模型。
- EGL GPU 及 OSMesa 软件 RGB／深度渲染通过。软件测试所需 Mesa 库仅解包到临时目录，不更改本机系统库。
- 机器人 MJCF、URDF 加载、轮式运动、升降／云台反馈、双目基线及 63 组关节姿态碰撞检查通过。
- 无机器人环境保留 164／80 个动物、各 5 扇门；与内置机器人和独立 freejoint 测试机器人组合成功，命名前缀与出生位置通过断言。
- 发布附件通过 ZIP 完整性与 SHA-256 检查；Git 文件列表已排除历史版本、虚拟环境、录制视频和凭据模式。

## 完整巡检结果

两种场景使用默认走廊出生点、默认种子、每笼位 10 秒、速度上限 .25 m/s，运行完整 headless 任务。逐目标覆盖、闭门终态、异常接触和求解器警告均有断言。

精确结果与对应场景／模型 SHA-256 见 [validation-results.json](validation-results.json)。移动距离按约 0.2 秒采样的真实底盘轨迹积分；不是路径规划长度，亦不包含原地转向等效轮程。模拟时间不等于实际计算耗时。

## 如何复验

```bash
make doctor
make test
make smoke
# 完整任务，结果只写入 artifacts
.venv/bin/python -E -m sim.run_inspection --headless --output artifacts/validation/monkey-full
.venv/bin/python -E -m sim.run_dog_inspection --headless --output artifacts/validation/dog-full
.venv/bin/python -E scripts/summarize_validation.py
# 需要联网；自动生成保留的临时目录／全新 venv，并执行重建验证
.venv/bin/python -E scripts/validate_relocation.py --rebuild
# 显式桌面回归；会短暂打开测试窗口
MUJOCO_GL=glfw INNOSTAR_GUI_TESTS=1 .venv/bin/python -E -m unittest discover -s tests -v
```

GitHub Actions 配置在每次提交后使用 Ubuntu 24.04、Python 3.12 和 OSMesa 重跑模型、渲染、测试、任务规划及机器人组合检查；实际状态以仓库 Actions 记录为准。

## 尚未验证的部分

尚未登录用户另一台 Linux，也未收到其机器人模型／ROS 版本和控制接口，因此不宣称该机器的驱动、ROS 控制链路或硬件已经集成。ARM、非 3.12 Python、其他 MuJoCo 版本、真实 ZED／热成像传感器、PLC 门禁和实机安全均需单独验证。建议先在独立 venv 跑通，再按 INTEGRATION.md 分层对接。
