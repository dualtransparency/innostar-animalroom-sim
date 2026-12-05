# 接入另一台 Linux 的机器人环境

## 三个层级，不混淆承诺

1. **运行本项目完整仿真**：已封装的猴房／犬房 + 当前代理机器人。用独立 venv 即可，不需要 ROS。
2. **把动物房导入另一套 MuJoCo 机器人环境**：提供无机器人 `environment.xml`、语义数据、动物／门运行接口和经测试的 MJCF 组合函数。
3. **让用户自己的机器人执行巡检，或接入 ROS／实体门／真机**：需要具体机器人模型、版本、话题／动作接口和限位数据。此仓库未假设这些信息，未提供已经验证的真机驱动。

## 环境模型与语义

猴房 `assets/environment.xml`，犬房 `assets/dogroom/environment.xml`。保留房间、笼子、标签纹理、动物 mocap 刚体、可控铰链门；不带 `robot_base`、机器人执行器／关节／机械臂网格。与完整场景共用 `scene.json`、`scene_graph.json` 和 `labels/`。

单位米、弧度、秒；世界右手系 Z 向上；当前机器人前向 +X；MuJoCo 四元数 wxyz。相机坐标为 MuJoCo 光学约定（相机朝 -Z、+Y 向上），对接 ROS optical frame 时需显式做轴变换，不能直接把四元数拷贝过去。所有语义 ID 在两个环境中各自稳定；跨环境索引使用 `(scenario, semantic_id)`。

`scene.json` 的 `inspection_targets` 提供 `room_id`、`cage_unit_id`、`compartment_id`、`position`、`approach`；`scene_graph.json` 提供节点与关系。接入外部 ROS 导航时可把 approach 转换为 map 下目标位姿，但需先确认 map/world 变换，并按真实机器人外形重建膨胀地图。

## 加载外部 MJCF

```bash
.venv/bin/python -E examples/compose_robot.py --scenario dog --robot /absolute/path/robot.xml
# 仅被动物理查看，不附带巡检控制器
MUJOCO_GL=glfw .venv/bin/python -E examples/compose_robot.py --scenario dog --robot /absolute/path/robot.xml --viewer
```

```python
import mujoco
from sim.integration import compose_robot, FacilityRuntime
from sim.agents import Pose

spec, model, data = compose_robot('dog', '/absolute/path/robot.xml')
with FacilityRuntime('dog', model, data) as facility:
    for _ in range(1000):
        # 以下是示例静止位姿；实际使用必须替换为你的机器人底盘世界位姿。
        actual_pose = Pose(0.0, 0.0, 0.0)
        facility.update(actual_pose, model.opt.timestep)
        # 在此由你的控制器写入机器人执行器 data.ctrl。
        mujoco.mj_step(model, data)
```

组合使用 [MuJoCo MjSpec attachment](https://mujoco.readthedocs.io/en/stable/python.html#attachment)：环境 ID 不变，机器人名字统一加 `robot/` 前缀，机器人 mesh 从其自身目录解析。默认放在所选场景 `robot_spawn`；可传 `position=[x,y,z]`、`yaw=`。这不是文本拼接两个 `<mujoco>` 根节点。

外部模型应只包含机器人，不应把自己的地面、天花板、灯光、旧环境也附带进去。父场景的 timestep／积分器等全局选项生效；请核对你的驱动与接触参数。组合后使用新模型查询执行器 ID，不可沿用原模型整数索引。freejoint 模型重置 qpos、初始姿态、机械臂安全姿态均由外部控制器负责。示例不执行自主巡检，未设置控制的自由机器人可能受重力影响。

动物是无肢体关节的连续 6D 运动，必须每步调用 `AnimalMotion.update` 或 `FacilityRuntime.update`；单独导入 XML 看见的是静态初始状态。`FacilityRuntime` 不会自动穿门；由导航逻辑请求 `facility.doors.request(door_id, 'OPEN'/'CLOSE'/'STATUS', actual_pose)`，等待 `status` 实测反馈。门协议目前是本地 JSON socketpair 仿真，**不连接 MQTT、Modbus、PLC 或现场门禁**。安全区宽度基于当前机器人，需要按你的机器人包络重新标定。

## 现有自主巡检控制器的适配点

| 模块 | 对当前机器人／环境的依赖 | 换机器人时要做的事 |
| --- | --- | --- |
| `run_inspection.py` | `robot_base`、base_x/y/yaw、wheel_left/right、neutral_pose | 将实际机器人世界位姿、轮子／底盘执行器映射到循环；检查初始姿态和碰撞过滤 |
| `NavigationAgent` | 差速底盘，轮半径 .12 m、轮距 .56 m | 差速车改标定参数；全向车／腿式车需要更换运动学和控制器 |
| `MapAgent`／`SafetyAgent` | 半径 .45 m、已知静态占据地图、理想模拟测距 | 按真实宽度、高度和安全距离重建可行区域；接入真实感知不可跳过定位与避障验证 |
| `GazeAgent`／`LiftMotionProfile` | torso_lift、head_pan、head_tilt 及现有轴位置 | 更新相机外参、轴顺序、限位、速度、遮挡检查；重新验证最佳观测高度 |
| `MultiModalSensors` | zed_left/right、动物语义 geom 与模拟分割 | 更新相机名和外参；实机使用 ZED/红外 SDK，不能把 GT 标注当成检测算法 |
| `UnifiedViewer` | 固定机器人关节与控制区 | 映射可控关节、量程、显示字段 |

`robot/mobile_aloha.urdf` 提供当前机器人的运动学与 mesh，不是任意 ROS 工程的即插即用包。URDF 不包含 MuJoCo 执行器／接触／闭链等全部语义；本项目仿真以 MJCF 为准。加载到 ROS 时需将 mesh 路径转换成你的 description 包的 `package://...` 路径，并提供 world→base_link TF、joint_states、控制器配置。不要将 ROS 的 Python 环境依赖直接混装进本仓库 venv；建议 ROS 与仿真作为两个进程，经明确消息接口连接。

下一步实际对接需要：Linux／ROS 版本、机器人 URDF/Xacro/MJCF 与资源、底盘类型和尺寸、升降／云台轴定义、相机外参、cmd_vel／joint command／state 接口、仿真时钟约定、急停和速度限制。提供这些后才能完成并验证真实的适配层。
