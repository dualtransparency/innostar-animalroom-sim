# AmazingHand 发布端控制说明

本文说明**控制端（web / 其它 ROS 节点）**应如何向 `amazing_hand` 发指令，以及如何订阅关节反馈。

前提：板端已启动

```bash
ros2 launch amazing_hand amazing_hand.launch.py
```

Web 经 rosbridge 连接同一 ROS 域即可，消息字段与下文一致。

---

## 1. 话题一览

| 话题 | 控制端行为 | 消息类型 | 作用 |
|------|------------|----------|------|
| `/amazing_hand/enable` | **发布** | `std_msgs/Bool` | 力矩开/关 |
| `/amazing_hand/speed` | **发布** | `std_msgs/Float64MultiArray` | 运动速度 |
| `/amazing_hand/cmd` | **发布** | `std_msgs/Float64MultiArray` | 16 关节目标角（度） |
| `/amazing_hand/gesture` | **发布** | `std_msgs/String` | 命名手势（可选） |
| `/amazing_hand/joint_states` | **订阅** | `std_msgs/Float64MultiArray` | 16 关节当前角（度） |

推荐控制顺序：

1. 力矩使能（默认 `auto_enable: true`，启动已使能；否则发 `enable = true`）
2. （可选）发布 `speed`
3. 发布 `cmd` 或 `gesture`（启动不会自动动作）
4. 订阅 `joint_states` 做界面回显

`cmd` 与 `gesture` 不要同时狂发冲突动作；手势内部会写舵机，随后可用 `cmd` 精细覆盖。

---

## 2. 关节数组约定（`cmd` / `joint_states`）

- 类型：`std_msgs/Float64MultiArray`  
- 字段：只使用 `data`  
- **长度必须为 16**  
- 单位：**度（°）**，绝对关节角（不是相对中位偏移）  
- `layout` 可空，驱动端忽略  

### 下标与舵机 ID

| 下标 | 手 | 手指 | 舵机 ID |
|------|----|------|---------|
| 0, 1 | 右 | 食指 | 1, 2 |
| 2, 3 | 右 | 中指 | 3, 4 |
| 4, 5 | 右 | 无名指 | 5, 6 |
| 6, 7 | 右 | 拇指 | 7, 8 |
| 8, 9 | 左 | 食指 | 15, 16 |
| 10, 11 | 左 | 中指 | 13, 14 |
| 12, 13 | 左 | 无名指 | 11, 12 |
| 14, 15 | 左 | 拇指 | 17, 18 |

左手掌相对右手镜像装配时，解剖食指/无名对应的物理 ID 对调（11/12 ↔ 15/16）。

```
data = [
  R_index_1, R_index_2, R_mid_1, R_mid_2, R_ring_1, R_ring_2, R_thumb_1, R_thumb_2,
  L_index_1, L_index_2, L_mid_1, L_mid_2, L_ring_1, L_ring_2, L_thumb_1, L_thumb_2
]
```

驱动收到后按 `write_goal_position(id, deg2rad(data[i]))` 下发。长度不是 16 会被丢弃并打日志。

中位标定在节点参数 `middle_pos_right` / `middle_pos_left`。手势按「中位 + 相对角」生成绝对角；**发布端发 `cmd` 时请直接发绝对角**（可用反馈值或自己的标定表计算）。

---

## 3. 使能 `/amazing_hand/enable`

```text
std_msgs/Bool
data: true   # 开力矩
data: false  # 关力矩（松弛）
```

### ros2 CLI

```bash
ros2 topic pub --once /amazing_hand/enable std_msgs/msg/Bool "{data: true}"
```

### rosbridge / JS（示意）

```js
const enable = new ROSLIB.Topic({
  ros,
  name: '/amazing_hand/enable',
  messageType: 'std_msgs/Bool',
});
enable.publish({ data: true });
```

---

## 4. 速度 `/amazing_hand/speed`

```text
std_msgs/Float64MultiArray
data: [v]           # 长度 1：16 个关节共用速度 v
data: [v0..v15]     # 长度 16：逐关节速度
```

未发布时使用参数 `default_speed`（默认 `7.0`）。长度既不是 1 也不是 16 会被忽略。

### CLI

```bash
# 全局速度
ros2 topic pub --once /amazing_hand/speed std_msgs/msg/Float64MultiArray "{data: [5.0]}"
```

### JS

```js
const speed = new ROSLIB.Topic({
  ros,
  name: '/amazing_hand/speed',
  messageType: 'std_msgs/Float64MultiArray',
});
speed.publish({ data: [5.0] });
```

---

## 5. 关节控制 `/amazing_hand/cmd`（主控制通道）

每收到一帧即下发 16 个目标角。发布频率建议不超过反馈频率（默认约 20 Hz）；点动可用 `--once` / 单次 publish。

### CLI

```bash
# 16 个绝对角（示例全 0，请换成标定后的安全姿态）
ros2 topic pub --once /amazing_hand/cmd std_msgs/msg/Float64MultiArray \
  "{data: [0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0]}"
```

### JS

```js
const cmd = new ROSLIB.Topic({
  ros,
  name: '/amazing_hand/cmd',
  messageType: 'std_msgs/Float64MultiArray',
});

// angles: number[16]，单位度
cmd.publish({ data: angles });
```

### Python（其它节点）

```python
from std_msgs.msg import Float64MultiArray

msg = Float64MultiArray()
msg.data = [0.0] * 16   # 换成目标角
pub.publish(msg)
```

---

## 6. 手势 `/amazing_hand/gesture`（可选）

适合网页按钮一键动作。`data` 为小写字符串：

| `data` | 动作 |
|--------|------|
| `home` | 回到中位标定 |
| `open` | 张开 |
| `close` | 握拳 |
| `spread` | 展开 |
| `clench` | 合拢 |
| `point` | 指人 |
| `perfect` | OK |
| `victory` | 胜利 |
| `scissors` | 剪刀 |
| `pinched` | 捏合 |
| `middle_finger` | 竖中指 |

未知字符串会被忽略。

### CLI

```bash
ros2 topic pub --once /amazing_hand/gesture std_msgs/msg/String "{data: open}"
```

### JS

```js
const gesture = new ROSLIB.Topic({
  ros,
  name: '/amazing_hand/gesture',
  messageType: 'std_msgs/String',
});
gesture.publish({ data: 'open' });
```

---

## 7. 反馈 `/amazing_hand/joint_states`（发布端订阅）

- 类型、长度、下标与 `/amazing_hand/cmd` 相同  
- 单位：度  
- 默认约 `feedback_rate`（20 Hz）周期发布  
- 读舵机失败时可能回退为最近一次命令角  

### CLI

```bash
ros2 topic echo /amazing_hand/joint_states
```

### 控制频率 `/amazing_hand/rate`

每秒统计一次（可用参数 `stats_period`）：

| data[i] | 含义 |
|---------|------|
| 0 | `cmd` 收到频率 (Hz) |
| 1 | 实际写舵机频率 (Hz) |
| 2 | `joint_states` 发布频率 (Hz) |
| 3 | 单次写总线平均耗时 (ms) |

也可用：`/amazing_hand/cmd_hz`、`/amazing_hand/feedback_hz`（`std_msgs/Float32`）。

```bash
ros2 topic echo /amazing_hand/rate
# 或
ros2 topic echo /amazing_hand/cmd_hz
```

节点日志也会每秒打印一行：`频率: cmd收=... cmd写=... feedback=...`。

### JS

```js
const fb = new ROSLIB.Topic({
  ros,
  name: '/amazing_hand/joint_states',
  messageType: 'std_msgs/Float64MultiArray',
});
fb.subscribe((msg) => {
  const joints = msg.data; // length 16
  // 更新 UI
});
```

---

## 8. Web 最小流程（示意）

```js
// 1) 使能
enable.publish({ data: true });

// 2) 设速度（可选）
speed.publish({ data: [5.0] });

// 3a) 手势按钮
gesture.publish({ data: 'open' });

// 3b) 或滑条 / 拖动：持续发 16 维绝对角
cmd.publish({ data: uiAngles16 });

// 4) 订阅回显
fb.subscribe((msg) => renderHand(msg.data));
```

---

## 9. 注意

- `cmd.data.length` 必须为 **16**，否则本帧无效  
- 角度为**绝对角（度）**，与 demo 脚本里的「相对中位偏移」不同；若只有相对角，请先加上节点中的中位再发  
- 串口独占：不要与升降等共用同一 `serial_port`  
- 同一时间只应有一个控制源持续发 `cmd`，避免抢控  
