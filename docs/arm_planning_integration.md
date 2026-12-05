# 整机模型、OpenArm 规划与执行接口梳理

> 2026-10-16 22:20 更新：用户已提供 `URDF/mobile_robot_original_urdf_mujoco_v2.zip`，完整模型已导入并在本机校验，当前不再缺少底盘模型。最新分析与映射见本文末尾“用户整机 URDF 的第一轮适配”。原始尺寸、关节位置和轴向保持不变；映射调整位于独立配置中。尚未完成物理零点/方向标定或真机机械臂执行。

2026-10-16 晚间。按用户要求，仅提取两个导出文件里的有效思路、函数和接口，不复刻原抓取工程、不引入点云/GPU 检查依赖。本次未启动 MoveIt、ros2_control 或机械臂/手部执行脚本，未发送关节目标；两个导入文件保持原样。

## 本轮实际完成

- 用户说明可能碰到了 CAN 上游 USB 集线器。检查当前 USB 物理路径/通道归属一致，恢复 can2/can3 的经典 CAN 1 Mbps；两路轮毂故障查询均为 0。
- 19:51:39 恢复 `svtrobo-base.service`，保护节点就绪，升降/转向/轮毂健康。F710 接收器重新插入后为 046d:c219 / D 模式；之后只读监视确认六轴为 0、全部按钮释放。A 单击、B 停止、RT/LT 档位的原逻辑保持不变。
- `log/base_restored_20261016.json`：3 秒只读 ROS 验证，四轮 RPM 均为 0、两路故障码 0、底盘指令零，升降反馈 57.78 **电机圈数**。这些是采样时状态，之后用户可以自行遥控。
- 读取两份导入文件和本机 OpenArm 的 URDF/SRDF/控制器配置；AST 语法解析通过。没有通过导入模块或运行 main() 试探真实执行。
- 隔离提取纯函数 `_validate_report()` 做合成数据验证，确认自动审核分支漏检 `validation_only` / `execution_eligible`；证据在 `log/imported_arm_validation_audit_20261016.json`。

## 一个整机场景需要什么

用户明确要求：只保留一个包含底盘、升降立柱、双臂、两只 O6 的整机场景，不再分别打开臂/手窗口。组件 URDF/mesh 仍可作为内部资源复用。整机用户入口应统一；不能把几个独立模型同时打开称为整机。

推荐一套整机 URDF/Xacro + mesh 作为结构源，MoveIt 配套 SRDF/关节限位/运动学/控制器配置，MuJoCo 由同一来源生成单个整机 MJCF。MuJoCo 原生支持 MJCF，也能载入 URDF，因此格式不是唯一条件；关键是本机几何、关节拓扑和坐标定义一致。[MuJoCo 官方模型说明](https://mujoco.readthedocs.io/en/stable/modeling.html)

19:59 时已有 OpenArm v10 立柱/双臂 URDF、左右 O6 URDF 和网格。22 点后用户提供了完整移动底盘/双臂/O6 模型，已替代“底盘几何缺失”的状态。`simulation/whole_robot_requirements.json` 已更新；旧版 OpenArm 的几何和安装姿态不再作为整机结构来源。

至少需要补齐：

1. 四个舵轮的实际中心位置、转向轴/轮轴、轮宽、底盘外形/碰撞体及坐标原点。
2. 升降行程、零点、圈数到米的比例，升降立柱到臂安装座的变换。
3. 左右 link7 到 O6 安装面的平移和旋转，以及工具中心 TCP。导入脚本的“右手镜像 + 70°”来自另一台设备，不能直接当成本机标定。
4. 相机、四向测距相对车身的安装变换；在未知时可以显示数值/图像，不能凭空生成空间位置或点云。
5. 若需要动力学而非姿态镜像，再核对质量、惯量、关节阻尼、轮地接触和执行器参数。

配置中 `chassis_radius=0.0875` 和轮周长 0.647 是现有控制参数；运动学代码将轮心布置为 ±0.0619 m，而周长对应半径约 0.103 m。这里没有实物尺寸证据，不能把这些数值直接当作完整 CAD。尤其不要为了让模型“看着正常”而修改已经调通的底盘控制参数。

## 当前真实数据怎样映射

| 数据 | 现有读取接口 | 单位/限制 |
|---|---|---|
| 双臂 + O6 主动关节位置 | `/svtrobo/telemetry/joint_states` | 14+12 路；弧度。臂零位/方向及 O6 换算尚未逐项实物标定 |
| 关节温度、故障、实际编码范围 | `/svtrobo/telemetry/upper_body_status` | JSON，有各项时间戳与 valid |
| 四个舵轮角 | `/all_steering_angles` | FL/FR/RL/RR，rad，已减标定零位并 wrap_to_pi |
| 四轮转速 | `/all_wheel_rpm` | 发布标签 FL/FR/RL/RR，但控制接线实际为 FR/FL/RL/RR；rpm，发布程序对原始速度取负。详见本文末尾适配表 |
| 四轮编码器 | `/all_wheel_position` | 实际 FR/FL/RL/RR；驱动原始计数，尚未核实每圈计数/减速比，不是弧度 |
| 升降 | `/aimotor/position_state` | 电机圈数，编码器计数除以 131072 后保留两位；57.78 不是 57.78 米/毫米 |
| 轮毂状态 | `/all_hub_status` | 温度、电压、电流、故障码，14 项布局已在发布源码明确 |
| 四向距离 | `/svtrobo/telemetry/distance_status` | m + 有效性；后/左仍有信号不足，不能作为完整机械臂避障环境 |
| 双目图像 | `/svtrobo/telemetry/zed/{left,right}/image_raw/compressed` | 原始左右图，共用主机接收时间；当前没有深度或定位 |

底盘反馈话题多数没有 Header；部分发布器会反复发布缓存值。后续镜像需把硬件反馈年龄与 ROS 收到消息的年龄区分开，不能认为消息一直发布就代表编码器一直更新。

目前 ROS 图中没有 `/odom`、底盘定位 TF 或完整 robot_description。要让虚拟机器人在场景里跟随真机移动，还需要轮编码器/舵角推算的里程计，以及后续定位来源。轮式里程计是估计，会滑移和漂移；不能把 `/svtrobot_cmd` 指令积分当成真实位姿。只显示关节角不等于实现世界位置同步。

## 两份代码的职责

`openarm_real_moveit_plan_execute.py`（3884 行）：读取场景/坐标变换与抓取候选，构造 MoveIt 场景，求 IK、规划、组合轨迹、检查并导出报告。默认 plan-only；`--execute` 分支会直接向真机轨迹控制器发动作，因此不能把它作为无副作用的通用工具导入运行。

`openarm_execute_report_trajectory.py`（702 行）：读取报告、校验轨迹、核对实际起点、重采样并发送 FollowJointTrajectory；监听反馈、记录轨迹和阶段节点，处理中止及可选手部时间同步。它不是独立的避障库。

### 可以提取的函数设计

| 原函数 | 有用设计 | 本机应如何采用 |
|---|---|---|
| `_wait_joint_state()`、`_JointStateCache` | 按关节名称读取真实起点 | 使用本机反馈命名空间，补齐时间戳、故障、完整性、有限数校验；保留另一只臂的真实姿态做全身碰撞检查 |
| `_robot_state_from_positions()` | 构造规划起点 | 从完整整机快照构造，不把没有读取的关节填零 |
| `_constraints_for_joints()` | 关节目标及容差 | 参数化 left/right，不写死右臂 |
| `_constraints_for_pose()`、`_orientation_constraints_for_pose()` | TCP 位姿目标和方向约束 | 先统一 frame_id、TCP 和四元数顺序 |
| `_solve_ik_once()` | 用种子关节状态调用 IK | 保留标准 GetPositionIK 思路，不复制缺失的 `client.ik_transport` |
| `_ompl_plan_joints()`、`_ompl_plan_pose()` | MoveGroup 的 plan-only 请求、规划时间和缩放 | CPU OMPL 即可作为首版；把执行入口从规划器剥离 |
| `_compute_cartesian_path()` | 小段笛卡尔接近/退离路径 | 检查 fraction、关节跳变和碰撞；不把部分成功的路径当完整动作 |
| `_apply_planning_scene()`、`_check_moveit_states()` | 场景障碍和状态有效性 | 先使用已知桌面/墙/机器人自身的几何碰撞，不依赖旧点云栈 |
| `_trajectory_payload()`、`_extract_key_nodes()` | 序列化轨迹、保存阶段信息 | 让预览与执行使用同一份最终轨迹和版本标识 |
| `_validate_report()` 的总体结构 | 执行前检查 | 重新实现简洁契约，不能复制已发现的漏检分支 |
| action feedback / cancel / tracking | 记录实际执行并可中止 | 区分取消请求、取消确认、最终停止状态；取消未确认不能直接宣称已经停止 |

### 标准 ROS 2 接口

| 用途 | 接口名 | 类型 |
|---|---|---|
| 运动规划 | `/move_action` | `moveit_msgs/action/MoveGroup`，plan_only=true |
| IK | `/compute_ik` | `moveit_msgs/srv/GetPositionIK` |
| 笛卡尔路径 | `/compute_cartesian_path` | `moveit_msgs/srv/GetCartesianPath` |
| 场景更新/读取 | `/apply_planning_scene`、`/get_planning_scene` | `ApplyPlanningScene`、`GetPlanningScene` |
| 碰撞/约束检查 | `/check_state_validity` | `moveit_msgs/srv/GetStateValidity` |
| 左臂执行 | `/left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| 右臂执行 | `/right_joint_trajectory_controller/follow_joint_trajectory` | 同上 |

这些是目标接口/已有配置声明，不是当前已经启动的服务器。本轮只读 `ros2 action list -t` 为空。MoveIt 与低层轨迹控制器是独立部分，[官方控制器接口说明](https://moveit.picknik.ai/humble/doc/examples/controller_configuration/controller_configuration_tutorial.html)与上述边界一致。

本机已有 `left_arm` / `right_arm` SRDF 组，各七轴；关节名为 `openarm_left_joint1..7` / `openarm_right_joint1..7`。KDL 运动学配置已存在。原 MoveIt 配置仍包含普通两指夹爪，不能用这些 gripper 组代表 O6。`moveit_controllers.yaml` 使用 left/right_joint_trajectory_controller；同目录 ros2_controllers.yaml 却使用 left/right_arm_controller，需统一所选启动配置。bringup 的 v10 控制器文件已有与目标 action 名一致的命名，但仍需修复硬件驱动后再启动。

## 不能照搬的细节

1. **关闭部分碰撞检查。** 主脚本第 52 行 `_POST_GRASP_COLLISION_CHECKS_ENABLED=False`，闭手检查标记 skipped，抬升路径会设置 avoid_collisions=false。不能作为默认安全策略。
2. **执行速度参数无效。** 执行脚本定义了 `--velocity-scaling`，AST 中没有任何 `args.velocity_scaling` 的读取；传 0.05 不会把已保存轨迹变为 5% 速度。
3. **执行资格检查不完整。** `_validate_report()` 只在 manual 分支检查 validation_only / execution_eligible；合成报告在 automatic 模式下带 validation_only=true、execution_eligible=false 仍返回空错误列表。这里只做函数级离线验证，未提交轨迹。
4. **重采样不等于动力学限幅。** 20 ms 线性重采样后用梯度算速度、加速度字段直接置零，并不能证明真实插值加速度为零或关节加速度受限。应明确每关节速度/加速度/jerk，时间参数化后再验证最终路径。[MoveIt 时间参数化说明](https://moveit.picknik.ai/humble/doc/examples/time_parameterization/time_parameterization_tutorial.html)
5. **启动/停止边界。** 本机旧硬件插件 on_activate() 会 enable_all() 然后 return_to_zero()；O6 旧驱动也有启动默认姿态。执行脚本部分异常路径只发异步 cancel 后退出，没有等待取消确认。必须把这两端一起处理。
6. **配置来自不同机器。** 导出文件默认右臂、world、openarm_right_hand_tcp、右手镜像+70°模型；本机无手的臂 URDF 不包含该 TCP。左右物理映射为 can0 左、can1 右，J3/J4 VMAX=10，均须明确配置。
7. **关节百分比速度不是绝对安全速度。** 本机 URDF 的部分速度限位超过 20 rad/s、现有 MoveIt YAML 还关闭了加速度限幅；不能仅看到 0.03/0.05 缩放就认为足够保守。

## 适合本机的流程

Agent 给出目标/约束 → 从真实整机快照规划 → 检查全身和环境碰撞 → 生成最终带时间参数的轨迹 → 同一整机 MuJoCo 预览 → 执行入口复核后发送 → 真实反馈更新整机状态。

首版无需点云、CUDA 或 cuRobo。MoveIt/OMPL 负责运动规划；MuJoCo 用于统一模型、反馈显示、轨迹预览及必要的物理检查。若以后接入在 MuJoCo 中运行的规划算法，它仍输出同一轨迹格式，并经过同一个真机执行入口，不能绕过验证直接写 CAN。

应提取的应用接口可简化为 `read_state()`、`plan_joint_goal(arm, q)`、`plan_tcp_goal(arm, pose, frame)`、`check_trajectory(plan)`、`preview(plan_id)`、`execute(plan_id)`、`cancel(execution_id)`。这是设计接口，当前尚未实现为可调用的真机 API。

规划报告保存：真实起点/时间戳、完整机器人状态、目标/坐标系、最终关节轨迹、模型与场景版本、限速策略、检查结果及内容摘要。预览应播放最终会发送的轨迹；执行不偷偷重新规划，不依赖模型滑块初始值。若底盘位置、升降高度、另一只臂或场景改变，旧规划必须失效或重新验证。首版机械臂执行期间底盘和升降保持静止，并明确控制来源互斥。

下一步所需的是本机整机几何/安装信息，以及无启动自动运动的臂/手驱动。当前只读状态接口和已验证底盘遥控可以继续使用；尚未完成整机 MuJoCo 场景或机械臂实机执行。

## 用户整机 URDF 的第一轮适配（2026-10-16 晚间）

### 已完成与文件位置

- 原始归档：`URDF/mobile_robot_original_urdf_mujoco_v2.zip`，SHA256 `bda569ae58e7931046e1c8f6d4f7d01c0859f11c17a707bb7115d7291a785cd5`。解压到 `URDF/mobile_robot_original/`；195 个文件通过归档附带校验和。加入 `URDF/COLCON_IGNORE`，避免资产包参与底盘编译。未修改包内原始文件。
- 几何来源统一采用用户提供的 `urdf/mobile_robot_original.urdf`，保留全部尺寸、关节位置/轴向和网格，不替换成旧 OpenArm 模型。68 个 link、45 个运动关节，其中 35 个独立关节、10 个 O6 联动关节。
- 本机适配：`simulation/config/whole_robot_mapping.json`。按名字及明确的总线/通道映射，不按 URDF 关节遍历顺序推断数组顺序。所有 `calibrated` 仍为 false；这里的身份/单位核对不冒充物理标定。候选显示必须显式使用 `--preview-candidates`。
- `scripts/whole_robot_mapping.py` 只处理保存的数据；`scripts/preview_whole_robot.py` 加载一个完整模型，显示记录时刻的候选姿态，无 ROS/CAN 接口，也没有任何真机输出。
- `log/whole_robot_mapping_20261016/` 保存原始只读快照、用户姿态描述、映射结果、模型运动学校验和整机截图。截图是**录制快照**，不是持续实时镜像，也不是校准完成的真机数字孪生。

### 有证据支持的映射调整

双臂：can0=机器人左臂，can1=机器人右臂，各 motor ID 1..7 对应 `openarm_{left,right}_joint1..7`。读取值为按实际 PMAX 解码后的 rad。原硬件插件 read() 也是直接使用电机位置，但当前 CAD 参考姿态与编码器零点是否一致，仍需验证。当前静态小角度不能推断 14 个轴的正负方向；没有把当前读数自动减为零。

舵角：`/all_steering_angles` 是 FL、FR、RL、RR，已经减过标定零位并 wrap，映射时不再减一次。模型舵轴均为 +Z，CAD 参考滚动方向是车身 X。既有标定零位 6.0768 / 8.1967 / 3.7062 / 12.0477 rad 仅作为上游标定证据记录。

轮毂：控制代码 `swerve_node.cpp` 向 node1 通道 1 写 FR、通道 2 写 FL，node2 写 RL/RR；发布器却把 node1 通道 1/2 分别命名为 FL/FR。昨日被动前推记录 `direction_measurement.json` 对应编码器增量为 [-,+,-,-]。因此模型适配为：

| 模型轮子 | `/all_wheel_position` 数组下标 | 原始计数→模型正方向 | `/all_wheel_rpm`→模型正方向 |
|---|---:|---:|---:|
| FL | 1 | +1 | -1 |
| FR | 0 | -1 | +1 |
| RL | 2 | -1 | +1 |
| RR | 3 | -1 | +1 |

RPM 发布器已对驱动原始速度取负，所以它的修正符号与原始计数相反。正滚动方向约定：CAD 舵角零位时，轮轴 +Y 正转对应车身向 +X 前进。每输出圈计数仍未知，因此四个 wheel qpos 保持未映射，不把 RPM 当位置。此轮没有更改正在运行的发布器或底盘控制，适配仅发生在模型输入侧。

升降：输入是 motor revolutions，不是米；映射的 scale 保留 null。模型关系为安装座高度 `1.3713605457 + lift_joint` 米。只有测得实际高度参考和每圈位移后才能设置换算。截图中的升降 q=0 是 CAD 参考，不是把 57.78 圈解释成当前高度。

O6：左 can0/0x28，右 can1/0x27。按 SDK 原始反馈通道顺序：拇指 pitch、拇指 yaw、食指、中指、无名指、小指。使用 `q=(255-raw)/255*span`，span=[0.58,1.36,1.6,1.6,1.6,1.6] rad。输入选用原始六通道，避免再对已经转换的 JointState 做一次反向转换。其余 10 个关节按原始 mimic 关系生成，不伪称独立编码器测量。

### 明确保留的差异与待标定项

1. **底盘运动学尺寸不同。** 用户模型的四轮中心 XY 为 ±0.175 m，中心距为 0.35×0.35 m，中心到轮组约 0.24749 m。当前控制配置 `chassis_radius=0.0875`，代码生成 XY≈±0.06187 m，两者约差 2.828 倍。轮碰撞代理半径 0.103 m 对应周长约 0.64717 m，与控制周长 0.647 接近。模型几何按用户文件保留，控制参数没有改动；后续里程计必须使用真实几何，转速/角速度标定另行检查。
2. **O6 范围冲突。** 左拇指 yaw：SDK 最大值 1.36 rad，URDF 上限 1.30 rad。左拇指 IP：mimic=2.29，父关节上限 0.58，推得 1.3282 rad，超过子关节上限 1.08 rad。保留原始数据和模型定义，明确报告冲突，不静默缩放或裁剪；这些范围不能直接用作真机控制限位。
3. **用户静态姿态观察。** 双臂伸直，掌心内前约 60°，拇指向前。记录在 `user_reference_pose.json`。CAD 零位时手根局部 +X 的平面朝向是左右 ∓90°；直接用当前编码器候选映射后约 ∓87°。若 60° 是相对车身前向的角度，提示约 30° 安装方向/零点差异，但描述精度和角度基准不足以唯一归因到法兰或某个腕关节。没有直接写入 ±30° 修正或重设编码器零位。
4. **限位与动力学。** 包内手臂 ±π、effort=1、velocity=1 以及升降 -0.6..0 是交接文件注明的预览值；原始惯量、碰撞代理和动力学未物理验证。运动学一致不等于可执行或碰撞验证通过。
5. **相机与世界位置。** 该模型 ZED 位于 mast 固定支路，不随升降安装座移动；这是本模型的定义，需与安装实物核对。没有 `/odom` 或已验证定位，因此场景固定在 CAD 原点。不会从控制指令制造“真实”世界位姿。
6. **反馈时间。** 上半身使用 boot_id、总线身份、单关节/手原始字段时间和故障状态筛选。底盘话题没有硬件采样时间，缓存重复发布仍可能发生；只报告“录制时收到”，不把它作为硬件实时健康证明。

### 本机验证与重现

模型包要求 MuJoCo 3.16.0。原 `.venv-sim` 的 3.3.4 对 URDF mimic 的导入结果不同，未升级或覆盖它；新建独立 `.venv-whole-robot`，安装版本保存在 `simulation/requirements-whole-robot.txt`。验证采用低优先级、逐模型独立进程，避免同时驻留多份高精度 CAD；单份模型编译峰值约 2.6 GiB。

本机没有 ensurepip，因此隔离环境通过 `python3 -m venv --without-pip .venv-whole-robot` 创建，系统 pip 仅用 `--target .venv-whole-robot/lib/python3.10/site-packages -r simulation/requirements-whole-robot.txt` 安装到独立目录，没有向 ROS/system Python 安装这些依赖。

- 四个文件（URDF、基础 MJCF、固定场景、浮动场景）各 13 组姿态 × 68 link 的独立 FK 比较通过；最大位置差约 6.8e-14 m、旋转矩阵元素差约 1.1e-12。
- 11 项输入适配测试通过：前轮通道互换、编码器/RPM 符号、舵角不重复减零、O6 通道顺序、未知比例拒绝、旧 boot/过期/错误总线/故障/NaN/重复映射拒绝。
- 实际保存的快照可映射 30/35 个独立关节：14 臂 + 12 手 + 4 舵角；生成 10 个 mimic。升降与四个轮转角显式保留 CAD 参考；这一帧没有关节超出模型范围，但并未覆盖全行程。
- 底盘和三个只读采集服务保持原 MainPID，NRestarts=0。本轮没有发送运动目标、使能、回零、复位或更改真机配置。

```bash
cd ~/svtrobo_4ws
# 仅离线输入适配检查，不连接机器人
python3 -m unittest discover -s src/svtrobo_swerve/test -p test_whole_robot_mapping.py -v

# 保存的真机读数 → 单个整机模型候选预览；缺少 --view 时只检查、不弹窗口
bash scripts/start_whole_robot_preview.sh \
  --snapshot log/whole_robot_mapping_20261016/feedback_snapshot.json \
  --preview-candidates --view

# 如需重新保存当下读数（仍是一次快照，不是连续镜像）
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
python3 scripts/capture_whole_robot_snapshot.py --output log/whole_robot_mapping_20261016/latest_snapshot.json
```

下一步先把掌心朝向与模型对照，分别确定固定安装变换和关节零点；之后逐轴验证正方向、补齐升降比例/高度和轮编码器比例。用户给出的“约 60°”保留为观察依据，不作为未经验证的精确角度。无需因为收到完整模型就启动机械臂执行控制器。

## 2026-10-17：有限的原生关节微动验证

用户本轮明确要求在旁观察由 Codex 规划并执行小幅机械臂动作；已确认双臂空载下垂、周围 10 cm 无障碍，左前臂手动转动后已恢复。该授权适用于本轮，不等于后续无人值守动作或任意轨迹授权。

新增 `scripts/arm_microtrial.py`（纯 Python，不依赖 ROS 执行控制器）。它仅允许选定侧 J5，使用当次实测原生编码器角度作为起点；4 秒五次曲线到 +2°、4 秒返回，再到 -2°、返回，首尾共约 20 秒。规划峰值速度 0.01636 rad/s、加速度 0.01260 rad/s²；实际速度由反馈单独监视，不能把规划速度当成电机硬限速。

- 默认只读 `/run/svtrobo-telemetry/upper_body.json`，输出规划，不连接执行接口。
- 真机 `--execute` 要求底盘和上半身轮询服务均 inactive，持有底盘锁，F710 D 模式回中，14 电机均失能且静止，实读控制模式与 PMAX/VMAX/TMAX 符合已核对值。连续轮询服务暂时停止是为了避免其查询报文可能干扰电机超时机制。
- 发送层只允许选定总线 J5 的使能/失能、当前起点 ±2° MIT 目标和 RID9 临时超时参数；拒绝其他关节、手、回零、故障清除和 Flash 保存。其余 13 关节保持失能，仅做反馈查询。
- MIT 命令先以 Kp=0、非零阻尼预置，收到使能反馈后逐渐增加 Kp，目标从实测位置起步。当前试验参数 Kp=15、Kd=1.5 尚未完成全部验收，不是通用控制参数。
- 检查单轴实际位移 4°、速度 0.20 rad/s、报告力矩 0.60 Nm、跟踪误差 3°、温度 50°C；其他轴位移不超过 1°、速度不超过 0.05 rad/s。反馈使用内核 SocketCAN 接收时间，不能用出队时间把积压帧伪装为新反馈。
- 手柄 B、STOP 文件、进程信号均可终止。父进程在子进程心跳丢失 0.25 秒或总时限超出后先结束写入进程，再发送失能并读取确认；这不是安全认证的硬实时控制器。
- 只对所测 J5 临时设 RID9=10000，按厂商文档每计数 50 µs，即 0.5 秒；失能确认后恢复原值 0，未保存 Flash。已验证设置/读回与恢复，尚未通过实际断链验证固件超时动作。
- 报告区分指令流 `completed` 和实际 `tracking_accepted`，后者要求各端点误差 ≤0.75° 且对应时间样本存在；任一不满足，执行命令返回非零。原 `right_01` 版本没有内置到位验收，另有 `tracking_review.json`，不可把其 completed=true 当作到位。

实际仅执行右臂 J5 三轮，手指与左臂未动作：

| 试验 | Kp / Kd | 实际相对角度范围 | 结果 |
|---|---|---|---|
| right_01 | 5 / 0.7 | -0.44° ～ +0.24° | 指令结束，到位不通过 |
| right_02 | 10 / 1 | -1.18° ～ +1.51° | 指令结束，反向/回程到位不通过 |
| right_03 | 15 / 1.5 | -1.70° ～ +1.38° | 约 19.4 秒，右 J2 速度保护触发，立即失能 |

第三轮右 J5 最大记录速度 0.1392 rad/s、力矩 0.1832 Nm；其他关节最大记录位移约 0.022°。触发 J2 的那一帧未被旧版异常路径保存，不能凭邻近帧确定其原因。随后全失能只读 12 秒，右 J2 位置范围仍约 0.022°，速度范围 ±0.03297 rad/s，未复现超限。已增加异常帧记录，保留原阈值，并询问用户是否触碰、看到抖动或线缆牵拉，等待确认再继续；没有将保护当作误报绕过。

所有试验结束均确认 J5 状态 0；19:24 恢复原底盘与上半身只读服务，没有添加开机机械臂使能。红灯与反馈状态 0 对应失能，依据 [达妙控制协议 V1.4](https://github.com/dmBots/damiao-document) 的使能/失能说明；14 电机均有反馈，本轮未发现再次断线的证据。

完整证据在 `log/arm_microtrial_20261017/`：`session_report.json`、`right_j5_tracking.png`、各轮 `before.json`/`samples.jsonl`/`worker_result.json`/`result.json`、失能噪声采样。代码通过 11 项测试，包含错误目的关节/回零/Flash/越界目标拦截、缺失/过期/故障反馈，以及注入未指令关节运动后必须失能的执行路径。

板端只读复核入口（本次脚本直接运行，无需编译；未改变 ROS 驱动）：

```bash
cd ~/svtrobo_4ws
python3 scripts/arm_microtrial.py --side right
python3 -m unittest discover -s src/svtrobo_swerve/test -p test_arm_microtrial.py -v
```

本轮没有验证完整七关节控制、笛卡尔规划、碰撞规避或 MuJoCo 到真机执行，也没有把整机映射的 `calibrated` 改为 true。旧硬件插件 `on_activate()` 仍含 `enable_all()` 和 `return_to_zero()`，不可直接启动来代替此受限试验。

## 2026-10-17 晚间：协调腕部试验及全臂持续保持

下列状态优先于上节的“三轮”和“全部失能”历史记录。

`right_04` 再次执行右 J5 ±2°，约 17.46 秒在最后回程停止：左 J5 原始帧 `0580027fc8011e1c` 报告速度 -0.051282 rad/s，超过未指令关节 0.05 rad/s 阈值；该帧位置相对起点变化 0。后续 15 秒失能读数未复现此速度，原因仍未确定，阈值没有放宽。右 J5 已确认失能。用户反馈未看到动作。

随后用户要求增加幅度、多关节一起运动，新增 `scripts/arm_wrist_trial.py`，发送层仅允许 can1/J5/J6/J7，轨迹为 J5 +6°、J6 +4°、J7 保持起始值，8 秒同向五次曲线、2 秒保持、8 秒返回，含首尾共 22 秒。原保护保留，增加 RID81 输出轴位置查询及交叉检查。读取的 J5/J6 减速比均为 10，控制位置与输出轴读数接近；没有自行再除以 10。候选 URDF 视觉网格包围盒角点扫过位移最大约 27.1 mm，但映射尚未物理标定，这不是碰撞验证。

19:59:30 执行 `wrist_01`：指令流完成，无保护触发；右 J5 反馈变化最大 5.464°，独立输出轴读数变化 5.361°；右 J6 分别为 2.667°、2.637°；J7 保持误差不超过 0.022°。J6 在去程停留阶段距目标仍差 1.333°，超过本协调试验预设 1° 容差，因此 `tracking_accepted=false`、退出码 2。回程误差约 J5 0.437°、J6 0.393°。其他 11 关节最大变化一个编码器刻度约 0.022°。结束确认三个电机状态 0，并恢复原 watchdog=0。用户再次反馈未看到动作；**只确认反馈变化，未获得可见实物运动确认**，此后没有自动追加或放大轨迹。

解析参数时另发现并修复一个独立问题：`inspect_upper_body.py`、`upper_body_telemetry.py` 和微动读取器现在把所有参数回复头 `(motor,0,0x33/0x55)` 与状态帧区分；未支持的 RID 直接忽略。此前未知 RID80/81/9 可能落入姿态解码。此修复不代表已解释速度保护事件，`right_04` 触发的是普通状态帧。

### 用户要求的持续绿灯保持

用户随后明确选择“双臂全部 14 个关节都保持绿灯”。新建 `scripts/arm_pose_hold.py`，20:08:33 以用户级临时 systemd 服务 `svtrobo-arm-hold.service` 启动。全部 14 个电机已反馈状态 1，用户确认“全部变绿，姿态稳定”；35 秒只读观测最大角度变化 0.021857°、速度 0.036630 rad/s、报告力矩 0.065934 Nm。保持仍在运行，不应把本文档当成实时状态，后续须检查服务和新时间戳。

- 从本次实时角度捕获固定目标，发送层要求位置码严格等于该起点；拒绝任何新位置、回零、复位、Flash 或 O6 控制。Kp=15、Kd=1.5，4 秒渐入。不是抓持、拖动示教或全工作空间位置控制器。
- 实际偏差 >2°、速度 >0.20 rad/s、报告力矩 >0.60 Nm、温度 ≥50°C、反馈超过 0.15 秒、故障/失能、外部写入、手柄断连或 B 都触发停机。限制是软件监视阈值，不是固件认证硬限位。
- 父进程监视 0.25 秒心跳，异常先结束写入子进程，再向 14 电机失能并读取确认。全部 RID9 临时设 10000（0.5 秒），确认失能后恢复启动时原值（本次全 0）；未保存 Flash，未实测断线超时动作。
- 持有机械臂与底盘文件锁；启动前底盘和上半身轮询服务必须 inactive，14 电机必须全失能静止、近于已确认下垂姿态，手柄必须 D 模式回中。保持期间原上半身采集处于 offline，实时读数改看 RAM 中 `/run/user/1000/svtrobo-arm-hold.json`。
- B、STOP 文件或停止服务均退出；服务不自动重启、不自动在下次开机使能。退出不自动启动底盘。**不要同时启动腕部试验、旧臂控制器或其他 CAN 写入者。** 后续运动需要在单一控制器中显式整合，不能同时保持两个程序。
- 日志使用有界缓冲（末尾约 20 秒），实时文件覆盖写入 RAM。启动、退出和观察结果保存到 `log/arm_microtrial_20261017/hold_01/`。

当前保持状态与停止方式：

```bash
cd ~/svtrobo_4ws
systemctl --user status svtrobo-arm-hold.service --no-pager
cat /run/user/1000/svtrobo-arm-hold.json

# 需要退出保持时执行；随后检查日志中的 disabled_confirmed=true
systemctl --user stop svtrobo-arm-hold.service
# 手柄 B 也会退出，不用同时执行两种停止方法。
```

代码只读入口 `python3 scripts/arm_pose_hold.py` 不连接控制接口，仅显示固定配置。程序未加入任何 ROS launch 或开机脚本。36 项相关离线测试通过（原微动 11、腕部协调 8、持续保持 7、只读查询 4、采集 6），包含注入力矩故障和 B 后全部 14 电机失能的模拟路径。未做真实故障注入或破坏性的通信断链测试；保持成功不代表模型映射、可见轨迹、全关节规划已经验证。

## 2026-10-17 本轮最终更新：可见前臂往返及固定动作入口

用户要求可见、带语义的动作，并确认环境空旷、本人在旁。本轮新增 `scripts/arm_semantic_trial.py`，复用现有单写入者、预检、14 轴保持和停止路径，仅改变右 J4 的位置目标；左臂、其他右臂关节和 O6 不产生新的动作目标。下列状态优先于前述持续静止保持记录。

### 原生限位与模型方向

旧实机描述 `openarm_description/config/arm/v10/joint_limits.yaml` 的 J4 范围为 **[0,2.443461] rad**。其 J4 Xacro 没有额外 reflect/offset，旧驱动直接读写原生编码器弧度。此前依据 CAD 提出的原生 −20°会跨越下限，已在执行前排除，**未执行负向前探**。

旧右臂基座 Rx(+π/2) 与 J2 的 Rx(+π/2) 使其 J4 正轴在整机中为 −Y，而新 CAD J4 为 +Y。因此使用原生 J4 正向前抬，显示侧负方向作为候选映射。用户确认看到了往返，不代表完成精确轴线、零位、法兰或其余关节标定；模型 `calibrated` 仍为 false。

### 实际结果与最终参数

| 记录 | 实际结果 | 结论 |
|---|---|---|
| `gesture_01` | 原生目标 +20°；约11.25秒到 +14.5786°时报告2.0034 Nm，触发原2 Nm阈值 | 中断，未执行完整回程；随后全部失能并恢复watchdog |
| `retract_01` | 从停止后新鲜姿态目标收回10°，实际收回8.9832°，端点误差1.0168°，峰值0.6906 Nm | 收回及2°验收通过；用户确认右臂实际变化 |
| `wave20_01` | 实际最大 +15.9556°，RID81 +16.0840°；去程误差4.0444°，回程误差0.7431° | 完整往返结束，去程未通过2°跟踪验收；用户确认“看到了，往返清楚且无异常” |

`gesture_01` 的失能确认不等于瞬间停稳：退出时右 J4 仍有回落速度，后来只读观测稳定在13.562°，高于原始3.202°起点约10.36°。因此先用有明确姿态窗口的 `retract` 收回，再进行往返，没有从抬起后的姿态不断叠加前探幅度。

**最终实际执行的 `wave20` 配置**为：5秒准备、8秒五次去程、2秒停留、8秒返回、2秒验收，总25秒；关键时刻 `(5,13,15,23,25)`。原生相对目标 +20°，其余13轴保持起点。右 J1/J2/J4 Kp/Kd仍为30/2.5，其余为15/1.5；仅右 J4的主机反馈力矩阈值从2提高到2.5 Nm，其他阈值不变。**讨论过的 Kp45、6秒单程没有实际执行。** 主机阈值不是固件硬限扭，零前馈也不表示零反馈力矩。

`wave20_01` 峰值反馈力矩2.0991 Nm、速度0.17827 rad/s，其余13轴最大漂移0.1967°。仍保留原生限位、实际速度0.20 rad/s、运行跟随误差5°、RID81交叉核验、温度、反馈新鲜度、B、调度/父子心跳及单写入者保护。没有自动重复或自动加参数重试。45项臂控制离线测试通过。

这证明了受限的原生关节路径可以产生用户可见的实物往返；**不应称为精确20°到位、MoveIt路径验收、整机碰撞验证或完整数字孪生映射完成**。`stream_completed=true` 与 `tracking_accepted=false` 是不同事实，用户观察不能覆盖数值验收。原始证据保存在 `log/arm_microtrial_20261017/wave20_01/tracking.json` 和 `trajectory.jsonl`；用户反馈晚于自动报告生成。

### 当前状态与后续复用

记录时用户级 `svtrobo-arm-action-wave20.service` active，14轴状态1/绿灯，处于 `hold_after_gesture`。旧静止保持与收回服务已停止；底盘和上半身轮询服务 inactive。实时状态仍写入 `/run/user/1000/svtrobo-arm-hold.json`。当前服务不会重复动作；B或停止服务后按原路径失能并恢复临时watchdog，不自动恢复底盘。

后续相同动作直接复用固定profile，不再每次重新分析模型或创建新的执行脚本。每次只需核对用户在旁、当前姿态及新鲜输入，停止旧单写入者并确认失能/静止，再让现有preflight自动核验并运行；新建日志目录保留证据。当前服务在运行时不能直接执行第二个控制进程。

```bash
cd ~/svtrobo_4ws

# 只读查看配置和当前服务；不会发送动作
python3 scripts/arm_semantic_trial.py --profile wave20
systemctl --user status svtrobo-arm-action-wave20.service --no-pager
cat /run/user/1000/svtrobo-arm-hold.json

# 需要结束当前保持时执行；随后确认失能并已静止
systemctl --user stop svtrobo-arm-action-wave20.service

# 已完成上述接管检查、用户在旁且准备重复动作时才执行。
# preflight失败会停止；成功后执行一次25秒往返并持续保持，B退出。
python3 scripts/arm_semantic_trial.py --profile wave20 --execute \
  --output "log/arm_microtrial_20261017/wave20_$(date +%Y%m%d_%H%M%S)"
```

这是直接运行的Python入口，无需重新编译ROS包。若改幅度、运动关节、原生限位或控制参数，则需针对变化重新检查，不能沿用本次观察宣称其他路径已验证。

日常三步操作见 [arm_action_quickstart.md](arm_action_quickstart.md)。末次复核动作服务 MainPID=204580、14轴持续使能，距离/ZED采集 active，底盘/上半身轮询 inactive。已将用户观察补记到 `session_report.json` 与 `wave20_01/tracking.json`，保留去程数值验收失败，并保存本轮源代码快照。

## 2026-10-17 后续更新：duet 双臂分段往返

下列记录优先于上节 wave20 服务状态。用户要求连续动作、双臂及双手；本阶段只执行双臂固定动作，独立 `hand_flex_trial` 仍在准备，记录时未执行手指动作。

`scripts/arm_semantic_trial.py --profile duet` 复用已有预检、单写入者、14 轴保持与停止路径。两侧 J4 原生目标分别 +20°：5～13 秒左肘前抬、13～15 秒停留、15～23 秒返回；23～31 秒右肘前抬、31～33 秒停留、33～41 秒返回；41～49 秒双肘前抬、49～51 秒停留、51～59 秒返回，61 秒验收后持续保持，不自动重复。其他 12 轴目标固定。两侧 J1/J2/J4 Kp/Kd=30/2.5，肩 J1/J2 主机力矩阈值2 Nm、两肘2.5 Nm；其余15/1.5和0.60 Nm。实际速度0.20 rad/s、保持漂移2°、运行跟随误差5°、最终到位2°等保护继续生效。

旧左臂基座 Rx(−π/2) 和 reflect=−1 后的 J2 Rx(−π/2) 累计 Rx(−π)，使旧 J4 的局部 +Y 成为整机 −Y；新 CAD 左 J4 也是 −Y。因此左原生正向对应 CAD 左正向，右原生正向对应 CAD 右负向。此为坐标证据，不能代替全部真实映射标定。左起点 −0.006675822 rad 低于旧描述名义零点；仅在本次捕获负起点绝对值小于1°时，允许命令下界为该起点，实际反馈额外容许1位置LSB。没有重写编码器零点、将当前姿态强制标为零或开放整段负角行程；`zero_calibrated=false`。

`duet_01/tracking.json` 实测指令流完整结束，整体到位验收失败：

| 指标 | 左 J4 / can0:4 | 右 J4 / can1:4 |
|---|---:|---:|
| 最大相对角度 | 16.37085° | 16.32713° |
| RID81 最大相对角度 | 16.43555° | 16.69922° |
| 单臂去程端点误差 | 3.62915° | 3.78215° |
| 双臂去程端点误差 | 3.95701° | 3.67287° |
| 最后回程误差 | 0.85242° | 0.37157° |
| 峰值报告力矩 | 2.14017 Nm | 2.12650 Nm |
| 峰值反馈速度 | 0.197802 rad/s | 0.168498 rad/s |

四个去程端点均超过2°容差，各返回端点通过。其他12轴最大漂移1.11470°，虽低于2°停止阈值，仍应保留并观察。左肘峰速已逼近0.20 rad/s阈值，**下一次不可直接缩短时间或加速**。`stream_completed=true`、`tracking_accepted=false`；用户随后确认本轮三段双臂动作均正常。尚不能宣称精确20°、全臂任意路径、模型全面标定或双手动作已验证。

记录时 `svtrobo-arm-duet.service` active、14轴状态1，阶段 `hold_after_gesture`；旧 `svtrobo-arm-action-wave20.service` 正常停止，底盘和上半身轮询仍停止。两个J4都核对独立RID81新鲜度和位置一致性；实时文件保留右侧 `output_delta_deg`，新增 `output_delta_deg_by_joint`，报告 `elbows` 分别包含两肘端点与峰值力矩/速度。50项臂控制离线测试通过，包括三段目标包络、左起点例外、两个输出反馈、完整后保持，以及旧 profile 配置恢复。

```bash
cd ~/svtrobo_4ws
# 只读查看固定计划与当前状态
python3 scripts/arm_semantic_trial.py --profile duet
systemctl --user status svtrobo-arm-duet.service --no-pager
cat /run/user/1000/svtrobo-arm-hold.json

# 按 B 或需要结束本轮保持时执行此命令，随后确认失能且静止
systemctl --user stop svtrobo-arm-duet.service
```

完整证据为 `log/arm_microtrial_20261017/duet_01/tracking.json`、`trajectory.jsonl` 和 `before.json`。上述仅是记录时状态；后续仍需核对新鲜时间戳，不要并行启动第二个臂控制写入者。

## 2026-10-17 最新更新：34秒快版双臂与独立手部试验

用户随后确认61秒 `duet_01`“手臂都正常”，并明确要求两倍速度。旧duet仍保留原配置；新增固定 `duet_fast` 已单独检查并执行一次：5～9秒左肘前抬、9～10秒停留、10～14秒返回；14～18秒右肘前抬、18～19秒停留、19～23秒返回；23～27秒双肘前抬、27～28秒停留、28～32秒返回，34秒验收后持续保持。幅度均为原生+20°，准备时间未缩短，不自动循环或追加重试。

只有两J4主机实际速度监视阈值从0.20改为0.35 rad/s；其他12轴及所有非fast profile维持0.20。增益、肘部2.5 Nm力矩阈值、5°运行跟随、2°独立输出一致性与2°到位容差均不变。报告把计划峰速 **0.1636246 rad/s** 与实测峰速分开，不将轨迹斜率当成电机实测速度或固件硬限速。

`duet_fast_01/tracking.json`：`stream_completed=true`、`tracking_accepted=false`。

| 指标 | 左 J4 | 右 J4 |
|---|---:|---:|
| 最大实际相对角度 | 15.95557° | 16.30528° |
| 独立RID81最大相对角度 | 16.17188° | 16.61133° |
| 单臂去程误差 | 4.04443° | 3.73844° |
| 双臂去程误差 | 4.04443° | 3.71658° |
| 最后回程误差 | 0.74314° | 1.11470° |
| 峰值报告力矩 | 2.09915 Nm | 2.04444 Nm |
| 峰值反馈速度 | 0.236874 rad/s | 0.183150 rad/s |

其余12轴最大漂移0.48085°。去程精度仍未通过，不能把完整结束写成20°精确到位。用户最终确认快版双臂和手部均“都看清了，手臂和双手都正常”。模型映射仍未全面标定。

记录时用户级 `svtrobo-arm-duet-fast.service` active，14轴处于 `hold_after_gesture`；不自动再运动。当前复用入口为 `python3 scripts/arm_semantic_trial.py --profile duet_fast`（无`--execute`只读）。按B或停止该服务按臂控制退出路径失能，不能把它当成独立手部程序的停止命令。臂控制54项离线测试通过，包括快版分域速度、旧配置恢复、双RID81故障和完整后保持。

独立 `hand_flex_trial` 的 `hand_flex_03` 已完整完成两轮实机动作，用户确认双手正常。两侧四指各覆盖32 raw跨度，拇指位置未改变，返回到起点1 raw附近，当前位置冻结已确认，程序正常退出。其当前范围严格限于双手四指32 raw幅度、两次往返约28秒，拇指固定；查询间隔8ms、位置指令间隔50ms。停止时发送当前位置冻结，**不代表手电机失能**，也没有已验证的硬件watchdog保证；通信丢失下不能保证冻结命令已到达。14项手部离线测试通过；本轮位置反馈与用户现场观察均已确认。不得因要停手而直接结束仍负责14臂关节保持的进程，应分别按控制器接口处理并核对最终状态。

```bash
cd ~/svtrobo_4ws
# 只读入口与臂服务状态
python3 scripts/arm_semantic_trial.py --profile duet_fast
systemctl --user status svtrobo-arm-duet-fast.service --no-pager

# 需要退出当前臂保持时使用；不是独立手部程序的停止命令
systemctl --user stop svtrobo-arm-duet-fast.service
```

O6 调试记录：`hand_flex_01` 因启动时缺少位置反馈退出，未发送位置目标；`hand_flex_02` 完成第一轮并进入第二轮后，左手故障字段超时，冻结未确认。随后只读确认手指位置稳定、故障码0。将同总线所有手部报文间隔限制为至少8 ms，位置写保持至少50 ms，每轮轮询一个字段并等待两侧新回复、缺失侧限次重试后，`hand_flex_03` 两轮完整通过。没有放宽反馈时限，没有写速度/力矩配置、零位、Flash或手部复位。手部停止是位置冻结，不是硬件失能；手指当前接近本轮捕获姿态，不应宣称全部完全张开。
