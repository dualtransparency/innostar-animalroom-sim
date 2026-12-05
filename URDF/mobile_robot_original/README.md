# 原版移动机器人 · ZED 2i / LinkerHand O6 · v2

这是基于你提供的 `mobilerobot.stp` 建立的可迁移 URDF，保留原版底盘、升降柱、双臂和主体外壳；按本次要求去掉脸部装饰壳，并恢复四个台面边缘测距探头。没有使用后续四套外观设计的壳体。它是**以原始 CAD 装配姿态为零位的运动学参考模型**，还没有与另一台 Linux 上的真机编码器做标定。

![MuJoCo 中的原版机器人](preview/01_original_reference.png)

已修改的安装关系：原脸部壳体、头部小摄像头和原夹爪／腕部小相机已移除；唯一一台 ZED 2i 通过平板和球头安装在升降柱顶部驱动上方；左右末端换为官方 LinkerHand O6 模型，各增加一片 **10 mm 厚**法兰。球头的角度是手动锁定的安装参数，不是机器人驱动关节。原 CAD 中的大型 MID-360 与其支架已替换成前、后、左、右四个约 Ø30 mm 的测距探头；原底盘壳体相应开窗，左右增加局部护圈包住探头本体，旧大型雷达开孔已封合。

## 先打开哪个文件

| 文件 | 用途 |
|---|---|
| `urdf/mobile_robot_original.urdf` | 主 URDF；相对路径引用网格，可直接交给 MuJoCo 导入 |
| `mujoco/scene.xml` | 已转换并验证的固定底座预览／姿态对齐场景 |
| `mujoco/scene_floating.xml` | 增加自由底座，用于接入底盘位姿／里程计 |
| `mujoco/mobile_robot_original.xml` | 不带演示地面和灯光的模型 |
| `urdf/mobile_robot_original_ros.urdf` | ROS / RViz 的 `package://` 路径版本；不要把它当作 MuJoCo 的主导入文件 |
| `config/joint_mapping.json` | 真机关节名称、单位、零位、转向配置；35 个独立关节 |
| `config/model_parameters.json` | 相机安装位置、球头角度、O6 安装方向和法兰尺寸 |
| `config/range_sensors.json` | 四个台面测距探头的位置、方向与待测高度 |
| `reference/range_sensor_frames.json` | 四个固定传感器 link 与测距坐标系 |
| `HANDOFF_FOR_REAL_ROBOT.md` | 给另一台 Linux / 另一位开发者的标定交接说明 |

**请复制整个文件夹，或解压完整 ZIP。单独复制 URDF 会缺少网格。** URDF 和 MJCF 都没有绑定本机绝对网格路径，已在临时目录中重新加载验证。

## Linux 安装与预览

在包目录下执行。推荐 Python 3.11 或更新版本；本机测试为 Python 3.12.4、MuJoCo 3.16.0。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python scripts/view_model.py
```

桌面预览需要 Tk 和 OpenGL。Ubuntu 若缺少 Tk，可安装 `python3-tk`。不需要 FreeCAD、Blender 或 ROS 即可打开此包。当前工作站也可以直接运行 `bash open_preview.sh`。

预览会打开 MuJoCo 窗口和一个关节滑块窗口。滑块以 rad / m 为单位；`Reset to original CAD reference` 恢复 CAD 姿态；取消 `Show original covers` 可以看内部机构。所有滑块只调用前向运动学，不向真机发送任何命令。预览中的大角度动作可能穿模，因为真实限位与碰撞模型尚未标定。

也可以直接加载主 URDF：

```python
import mujoco
model = mujoco.MjModel.from_xml_path("urdf/mobile_robot_original.urdf")
data = mujoco.MjData(model)
joint = model.joint("openarm_left_joint1").id
data.qpos[model.jnt_qposadr[joint]] = 0.2
mujoco.mj_forward(model, data)
```

直接写入手指主动关节时还应更新 mimic 从动关节；提供的 `PoseMapper` 和预览程序已经处理这一点。转换后的 MJCF 也保留了 10 条 mimic 等式。

重新从 URDF 转换，以及离线检查：

```bash
python scripts/convert_to_mujoco.py
python scripts/validate_model.py
python scripts/replay_pose.py config/example_model_pose.jsonl --headless --allow-uncalibrated
```

示例 JSONL 是合成姿态，不是真机采集结果。去掉 `--headless` 可播放；窗口保留最后一帧，关闭窗口后退出。默认拒绝尚未标定的真机映射，`--allow-uncalibrated` 仅用于明确接受 CAD 零位的预览。

## 关节、坐标和零位

| 机构 | 关节名 | 数量 | 单位 |
|---|---|---:|---|
| 左臂 | `openarm_left_joint1` … `openarm_left_joint7` | 7 | rad |
| 右臂 | `openarm_right_joint1` … `openarm_right_joint7` | 7 | rad |
| 升降 | `lift_joint` | 1 | m |
| 转向 | `front_left/right_steer_joint`、`rear_left/right_steer_joint`，其中 left/right 各为一个实际名称 | 4 | rad |
| 车轮 | `front_left/right_wheel_joint`、`rear_left/right_wheel_joint` | 4 | rad |
| 双 O6 | 官方 `lh_*` / `rh_*` 关节名 | 12 主动 + 10 mimic | rad |

共 **45 个可动关节、35 个独立输入、68 个 link**。完整名称与每个轴向见 `reference/joint_catalog.json`。不要按 MuJoCo 内部数组下标猜测关节顺序，应使用关节名和 `jnt_qposadr`。

`base_link` 为 x 向前、y 向左、z 向上；米、弧度。原 CAD 地面基准保持不变：轮轴高 0.107 m，轮胎名义半径约 0.103 m，胎底距 CAD z=0 约 4 mm。演示地面放在 z=0.004 m。四个转向轴平面坐标为 x/y=±0.175 m。转向绕 +z；车轮绕 +y，正滚动对应向 +x 行驶。

**q=0 是原 STEP 中的装配姿态，不是真机开机零位，也不是官方 OpenArm 编码器零位。** 升降正值向上，CAD 姿态已接近上端。脸部装饰壳已移除；顶部驱动、立柱、后壳和新 ZED 安装组件固定在底座一侧，无独立头部驱动关节。双臂轴线来自 CAD 电机同轴圆柱面；J5 在源 CAD 中约 0.448° 的倾角保留，没有强行拉正。

## 在另一台机器上对齐数据

编辑 `config/joint_mapping.json` 的每个条目：

```json
{
  "source_name": "真机消息中的关节名",
  "model_joint": "openarm_left_joint1",
  "source_unit": "rad",
  "model_unit": "rad",
  "source_reference": 0.0,
  "model_reference": 0.0,
  "sign": 1,
  "calibrated": false
}
```

保留文件中其他字段，按测量填写这些值。关系为：

```text
模型位置 = sign × 单位换算 × (真机读数 − source_reference) + model_reference
```

把真机摆到已知模型姿态，记录此时读数作为 `source_reference`，已知模型值填入 `model_reference`；核实正负方向后设置 `calibrated: true`。不必为了名字不同重做几何模型。输入按 `name` 匹配，数组顺序可以不同；缺少的关节保持上一帧，回放结果会列出 `held_previous`。多个数据源的时间同步和消息新鲜度需在真机接入侧处理。

支持旋转 rad / deg、直线 m / mm。车轮若为 encoder counts，必须填写实测的 `counts_per_output_revolution`；RPM 是速度，不能直接当位置。O6 SDK 的 0–255 控制量／状态量也不能直接当 rad：应使用厂家转换或独立标定；本包不猜测这一转换。`raw` 单位只在明确填写测量得到的 `scale_to_model_unit` 后才接受。

离线输入格式为每行一帧：

```json
{"timestamp": 0.0, "name": ["openarm_left_joint1", "lift_joint"], "position": [0.2, -0.1]}
```

这是模型单位示例，不代表真机数值。标定后运行：

```bash
python scripts/replay_pose.py recorded_joint_states.jsonl --mapping config/joint_mapping.json
```

如果另一台 Linux 上已有运行中的 ROS 2 `sensor_msgs/JointState`，可在已 source ROS 的系统 Python 环境执行 `python3 scripts/record_joint_states.py recording.jsonl --topic /joint_states`，Ctrl+C 结束。此脚本只订阅并写文件，不启动机器人驱动，也不创建发布器。本机未连接 ROS 真机，ROS 采集脚本未做端到端实测。

浮动底座场景另接受 `base_pose: {"xyz": [x,y,z], "quaternion_wxyz": [w,x,y,z]}`，使用 `--model mujoco/scene_floating.xml`。位姿应是 `base_link` 在世界中的位置；如果里程计是 `base_footprint`，须先处理它与本包 CAD 基准的固定变换。

## 微调相机与 O6 安装

修改 `config/model_parameters.json` 后执行：

```bash
python scripts/update_mounts.py
python scripts/export_ros_description.py
```

相机链为 `mast_link → camera_mount_anchor → camera_plate_link → ball_base_link → ball_swivel_link → zed2i_mount_link`。`mount_anchor_xyz` 为顶部驱动安装参考点；`plate_offset_xyz` 为板底偏移；`ball_rpy` 为球头锁定后的 roll/pitch/yaw。默认板为 100×80×6 mm，球头底座约 Ø30 mm，板上方至相机底孔约 45 mm。为保留原版后壳，板底暂放在其顶部之上；圆柱垫高件仅表示安装空间，内部连接与穿壳固定需要结合真机尺寸确认。

左右法兰厚度为 10 mm、示意直径 64 mm；O6 默认手指向下、掌面相向，安装绕法兰的角度可调整。板和法兰是 URDF 安装体积，不是经过孔位确认的加工图；没有把之前外观方案的 14 mm 组合腕板混进来。相机光学坐标遵循 x 右、y 下、z 前，左右镜头基线按 CAD 名义 120 mm；最终 optical frame 外参应使用真机相机标定值。

## 四个台面测距探头

四个探头均固定在 `base_link`，安装在金属台面四侧边缘的中间位置，水平向外。沿用此前确认的约 Ø30 mm 外形及卡座：台面顶面 CAD 高度 274.5 mm，探头轴心暂按其上方 26 mm，即 z=300.5 mm；这一卡座高度尚未实测。

| 方向 | 探头本体参考点 x/y/z（mm） | 水平测距方向 | 测距坐标系 |
|---|---|---|---|
| 前 | 230 / 0 / 300.5 | +x | `range_front_sensor_frame` |
| 后 | -230 / 0 / 300.5 | -x | `range_rear_sensor_frame` |
| 左 | 0 / 277 / 300.5 | +y | `range_left_sensor_frame` |
| 右 | 0 / -277 / 300.5 | -y | `range_right_sensor_frame` |

每个测距坐标系的局部 +X 指向外侧，原点在感应面，比本体参考点向外 2.7 mm。四组传感器 link 与感应面 frame 均为固定连接，不增加可动自由度，也不改变原来的 35 个关节输入映射。后续实测位置应同步更新 URDF 中对应固定连接和壳体窗口；当前没有虚构具体传感器型号、视场角或测距物理模型。

`preview/07_base_four_sensors.png`、`08_base_rear_sensors.png` 展示四侧外壳开窗；`09_base_top_layout.png` 是隐藏上体及外壳后的台面四探头俯视图；关闭预览中的原版外壳可看到卡座与台面的关系。`checks/sensor_clearance_report.json` 验证了本版壳体与探头／卡座无体积穿插、四个水平感应窗口未被遮挡；该检查不等于厂商完整视场验证。

## 模型的来源与边界

原 CAD 的 1,336 个零件已逐件记录。保留 1,178 个原始零件，其中两片底盘壳体为传感器开窗作了局部修改；保留 35 个原版外壳件，移除脸部装饰壳。共移除 158 个原脸部／相机／夹爪／大型雷达相关件及重复件。源 STEP 缺失右臂 J2–J3 的 25 个连接结构件，按左侧零件镜像补齐并标注 `synthesized: true`；左肘重叠的 19 个旧件仅保留一套显示。详见 `reference/part_manifest.json`。补全外形是对称性推断，不是新增厂家认证尺寸。

主体外形沿用原 CAD，按刚体 link 和显示材料合并；此次只对两片底盘壳体添加四探头窗口并封合旧雷达开孔。材料颜色是中性显示配色。车轮悬挂四连杆暂锁在 CAD 姿态；没有模拟弹簧压缩、丝杆旋转、软线缆变形。几何树的固定连接依据 CAD 装配层级和安装面推断，需真机逐轴复核。

本包完成的是**运动学、可视化和姿态数据接入基础**。除官方 O6 的原始惯量外，主体质量／惯量是正定占位估计；arm/lift 的关节限位、effort、velocity 也是预览占位值。碰撞仅有部分简化体，姿态场景禁用了接触和重力；没有配置电机执行器。它还不能直接作为经过验证的力矩控制、碰撞规划或接触动力学模型。

已验证直接 URDF 导入、MJCF 转换、各 13 组姿态的全部 link 前向运动学一致性、O6 mimic、名字乱序、单位与零位换算、错误输入拒绝、10 mm 法兰、相机与升降解耦，以及搬移目录后的资源路径。机器可读结果在 `checks/validation_report.json`。

O6 来自 [LinkerHand 官方 URDF](https://github.com/linker-bot/linkerhand-urdf)，源版本及许可见 `reference/provenance.json` 和 `reference/LinkerHand_LICENSE`。转换使用 [MuJoCo 官方 URDF 导入接口](https://mujoco.readthedocs.io/en/stable/modeling.html#urdf-extensions)。原机器人 CAD 的授权范围沿用你提供文件的授权，本包不赋予额外的再分发许可。

如需 ROS 包路径解析，把本文件夹放到 ROS 2 工作空间 `src/mobile_robot_original`，执行 `colcon build --packages-select mobile_robot_original` 并 source `install/setup.bash`。该可选 ROS 描述包只安装资源，无硬件控制节点；本机未运行 colcon。若改了主 URDF，请运行 `export_ros_description.py` 更新 ROS 版本。

`scripts/build_model.py` 用于在本次原始工作空间中从保留的 CAD 网格重建；另一台机器正常使用、改安装位姿、转换和标定均不需要它，也不需要携带旧的外观设计目录。
