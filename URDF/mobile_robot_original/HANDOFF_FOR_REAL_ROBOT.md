# 真机侧交接：原版移动机器人 URDF

目标是在已有真机数据接口与本包模型之间完成坐标和命名标定。主文件是 `urdf/mobile_robot_original.urdf`；已转换场景是 `mujoco/scene.xml`。保留原版 CAD 外形，已修改顶部 ZED 2i 与两侧 O6 + 10 mm 法兰；v2 去掉原脸部壳体，将旧大型雷达替换为四个底盘台面边缘测距探头。不要换成此前的外观设计版，也不要直接替换为另一代官方 OpenArm 的整机几何。

1. 先运行 `scripts/validate_model.py`，确认部署环境能导入 URDF/MJCF。把 `config/joint_mapping.json` 复制备份，再填写真实数据的关节名和单位。双臂默认名称为 `openarm_left_joint1..7`、`openarm_right_joint1..7`；底盘、升降和 O6 的完整名称在 `reference/joint_catalog.json`。
2. 记录一帧已知静态姿态，逐轴对应实际电机 ID、消息名称和模型关节。以 CAD 装配姿态作为模型 q=0；真实姿态达不到这个位置时，使用其他已知模型姿态及 `model_reference`。禁止凭消息数组顺序猜对应关系。
3. 测量每个关节的 `source_reference`、`model_reference`、`sign`；角度允许 rad/deg，升降允许 m/mm。传感器原始计数还需真实比例、减速比或 counts per output revolution。先用记录的数据离线检查，确认后才把对应项设为 `calibrated: true`。
4. 核查 CAD 推断的关节轴与真实关节一致，尤其 J1–J7 的正方向、源 CAD 中 J5 的微小倾角、腕部法兰朝向、升降位置和四轮转向零点。限位尚未实测；请在 URDF 中填入真实位置、速度和力矩限制，再重新转换。若轴原点／方向需要改动，应同时复核子 link 网格的局部坐标，不要只修改轴线而不检查零位外形。
5. O6 保留厂家左右手的 6 主动 + 5 mimic 关系。SDK 0–255 数组不是这些 URDF 角度，先查明通道顺序与换算；只给 6 个主动关节赋值，由 `PoseMapper` 更新其余 5 个。不要复用其他型号灵巧手的映射。
6. 实测顶部板、球头和 ZED 安装外参；在 `config/model_parameters.json` 中修改后运行 `scripts/update_mounts.py`。默认相机固定在升降柱顶驱动上方，不随升降移动；原脸部装饰壳已移除。四探头按前后左右水平朝外布置，参考台面高度为 274.5 mm，轴心高度暂为 300.5 mm；实测后校准 `range_*_sensor_frame` 的固定外参，并检查窗口。ZED 光学外参使用相机标定结果。
7. 使用 `scripts/replay_pose.py` 回放记录文件，分别对照左右腕、指尖、车轮与升降平台位置；至少检查零位和数个非零姿态。缺失关节会保持上一帧，须处理数据的新鲜度和多源时间同步。浮动底盘位姿使用 `scene_floating.xml` 和 `base_pose` 字段，四元数顺序是 w,x,y,z。
8. 保存标定后的配置、使用的数据样本和检查结果。若系统坚持使用另一套 URDF 名称，可统一重命名 joint 并同步修改 mimic 引用、映射及脚本配置，然后重跑转换与验证；优先通过映射适配消息名以减少改动。

本包不含任何真机控制、自动上电、标定运动或驱动启动流程。提供的 ROS 采集脚本只订阅 `JointState`。主体惯量、碰撞体和动力学尚未标定；先完成姿态对齐，再另行建立动力学模型。

源 CAD 已知缺项：右 J2–J3 结构件按左侧镜像补全；左肘旧重复件去重；四轮被动悬挂锁定在 CAD 位置。这些记录在 `reference/part_manifest.json`，不要把几何推断当成厂家验证过的运动参数。
