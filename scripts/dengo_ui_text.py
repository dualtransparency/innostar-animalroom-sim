#!/usr/bin/env python3
"""English presentation of legacy display text; never rewrites control data.

Unknown names and raw diagnostics remain readable. Call ui_title for names so
only a complete known preset/title is translated, not parts of a user name.
"""
import re

TEXT = {'模型能力：运动学轨迹与关节映射预览；碰撞与动力学未验证。执行条件单独检查。': 'Kinematic path and joint-mapping preview. Collision and '
                                          'dynamics are not validated; execution is checked separately.',
 '地图航点': 'Map waypoints',
 '前进 20 厘米 · 仅模型预览': 'Forward 20 cm · model preview only',
 '已停稳，但里程估计的到点误差超过本计划容差': "Stopped, but odometry reports a position error outside this plan's tolerance",
 '转舵准备时轮速超过 1 RPM，需暂停转舵并确认停稳': 'Wheel speed exceeds 1 RPM during steering preparation; steering is '
                               'paused until stationary',
 '轮组暂未稳定，本次转舵已暂停，原路线保留': 'Wheel alignment is not stable; steering is paused and the route is retained',
 '当前里程位置与本段起点不一致': "Current odometry position differs from this segment's start",
 '当前里程朝向与本段起始朝向不一致': "Current heading differs from this segment's initial heading",
 '里程估计的横向偏差超过本段范围': "Lateral odometry error exceeds this segment's limit",
 '里程估计的航向偏差超过本段范围': "Heading error exceeds this segment's limit",
 '持续输出后未检测到足够的里程进展': 'Not enough odometry progress detected while commanding motion',
 '本段执行超时': 'Segment execution timed out',
 '连续 5 次测得障碍距离小于 20 cm': 'Five consecutive obstacle readings below 20 cm',
 '测距反馈缺失或过期': 'Range feedback is missing or stale',
 '测距暂时缺失，等待有效反馈': 'Range feedback briefly unavailable; waiting for valid readings',
 '测距反馈持续缺失已达 1 秒': 'Range feedback unavailable for at least one second',
 '里程反馈不可用': 'Odometry unavailable',
 '障碍保护已停车，等待重新规划': 'Obstacle stop; waiting for replanning',
 '测距方向尚未确认': 'Range sensor directions are unverified',
 '近距离读数确认中': 'Confirming near-obstacle readings',
 '连续近障读数触发暂停，任务保留': 'Repeated near readings paused the task; route retained',
 '提前制动暂停，等待足够通行距离': 'Predictive braking pause; waiting for clearance',
 '等待障碍离开，任务保留': 'Waiting for obstacle clearance; task retained',
 '正在确认四轮停稳': 'Confirming all four wheels have stopped',
 '制动距离尚不足，继续等待': 'Insufficient braking clearance; waiting',
 '检测到其他近障，继续等待': 'Another nearby obstacle detected; waiting',
 '障碍已解除，准备继续原目标': 'Obstacle cleared; preparing to resume the same target',
 '等待超时，任务保持；请改路或取消': 'Wait timed out; task held. Change the route or cancel',
 '累计等待已达上限，任务保持': 'Total wait limit reached; task held',
 '同一区域反复遇障，等待改路或取消': 'Repeated obstacle in this area; change route or cancel',
 '近障次数已达上限，任务保持': 'Obstacle-event limit reached; task held',
 '缺少制动恢复距离，请检查': 'Braking release distance is missing',
 '所需恢复距离超出测距范围，请调整速度': 'Required release distance exceeds sensor range; reduce speed',
 '上次底盘路线已完成\n臂手表达已中断/略过': 'Previous base route completed\nArm / hand expression interrupted or skipped',
 '警告：臂手异常，正在暂停并确认停稳': 'Warning: arm / hand fault. Pausing to confirm a stop',
 '模型预览：接口断连，当前校验状态不可用': 'Preview: disconnected; validation status unavailable',
 '底盘路线完成，臂手表达已中断/略过': 'Base route completed; arm / hand expression skipped',
 '已停止，四轮停车已确认': 'Stopped; all four wheels confirmed stationary',
 '试走尚未完成': 'Movement trial incomplete',
 '已完成': 'Completed',
 '已中止': 'Aborted',
 '原始电机转数': 'Raw motor revolutions',
 '高度未标定 · 仅 ROS 接收时刻': 'Height uncalibrated · ROS receipt time only',
 '编译轨迹时长或分段无效': 'Invalid compiled duration or segments',
 '实测速度越过保持限值（原始故障：': 'Measured speed exceeded holding limit (raw fault:',
 '左臂': 'Left arm',
 '右臂': 'Right arm',
 ' 实测速度越过保持限值（原始故障：': ' measured speed exceeded holding limit (raw fault:',
 '。新计划仍需重新预览并明确点击执行。': '. A new plan needs a new preview and an explicit Execute click.',
 '。可重新选择计划；路线请先点击“保留路线，从当前位置重新出发”，再预览校验。': '. Select a new plan, or rebase the route to the current '
                                           'pose before previewing.',
 '\n路线从当前位置重新出发，再预览校验': '\nRebase the route to the current position, then validate it again',
 '底盘任务保留；仅在上身和轮组停止确认通过后继续原路线，确认失败仍停止。': 'Base task retained. Resume only after upper-body and wheel '
                                        'stop confirmation; remain stopped if confirmation fails.',
 '警告：臂手表达已停止，仅继续底盘': 'Warning: arm / hand expression stopped; base-only continuation',
 '测距：要求有效反馈，缺测时停车等待': 'Ranging: valid feedback required; hold on missing data',
 '测距保护：连续 5 次低于 20 cm 时暂停；满足 35 cm / 3 次恢复条件并检查原目标后续行。\n信号暂失立即停车等待；1 秒内连续收到 2 次新鲜有效读数后继续原路线，缺测达 1 秒则中止并保存剩余路线。\n会按距离和反馈可见性提前降速或暂停；此票据未启用主动侧绕，近障停车不代表完整避障。': 'Pause '
                                                                                                                                                            'after '
                                                                                                                                                            'five '
                                                                                                                                                            'readings '
                                                                                                                                                            'below '
                                                                                                                                                            '20 '
                                                                                                                                                            'cm. '
                                                                                                                                                            'Resume '
                                                                                                                                                            'after '
                                                                                                                                                            'three '
                                                                                                                                                            'readings '
                                                                                                                                                            'above '
                                                                                                                                                            '35 '
                                                                                                                                                            'cm '
                                                                                                                                                            'and '
                                                                                                                                                            'a '
                                                                                                                                                            'target '
                                                                                                                                                            'check.\n'
                                                                                                                                                            'Stop '
                                                                                                                                                            'on '
                                                                                                                                                            'signal '
                                                                                                                                                            'loss; '
                                                                                                                                                            'resume '
                                                                                                                                                            'after '
                                                                                                                                                            'two '
                                                                                                                                                            'valid '
                                                                                                                                                            'readings '
                                                                                                                                                            'within '
                                                                                                                                                            'one '
                                                                                                                                                            'second. '
                                                                                                                                                            'After '
                                                                                                                                                            'one '
                                                                                                                                                            'second, '
                                                                                                                                                            'abort '
                                                                                                                                                            'and '
                                                                                                                                                            'save '
                                                                                                                                                            'the '
                                                                                                                                                            'remaining '
                                                                                                                                                            'route.\n'
                                                                                                                                                            'Speed '
                                                                                                                                                            'may '
                                                                                                                                                            'reduce '
                                                                                                                                                            'or '
                                                                                                                                                            'pause '
                                                                                                                                                            'early. '
                                                                                                                                                            'Active '
                                                                                                                                                            'sidestepping '
                                                                                                                                                            'is '
                                                                                                                                                            'not '
                                                                                                                                                            'enabled '
                                                                                                                                                            'for '
                                                                                                                                                            'this '
                                                                                                                                                            'ticket; '
                                                                                                                                                            'a '
                                                                                                                                                            'range '
                                                                                                                                                            'stop '
                                                                                                                                                            'is '
                                                                                                                                                            'not '
                                                                                                                                                            'complete '
                                                                                                                                                            'avoidance.',
 '真机执行：接口断连，当前执行状态待确认': 'Execution: disconnected; stop status unconfirmed',
 '真机执行：接口未就绪': 'Execution: interface not ready',
 '执行接口未连接；缓存中的校验结果不能作为当前执行依据。': 'Execution interface disconnected. Cached checks cannot authorize '
                                'current execution.',
 '真机执行：故障保持，需检查后恢复': 'Execution: fault held; inspect before recovery',
 '已完成，四轮停车已确认': 'Completed; all four wheels confirmed stationary',
 '流程结束，仍需停车确认': 'Sequence finished; stop confirmation pending',
 '已中止：': 'Aborted:',
 ' · 执行接口已结束': ' · execution interface closed',
 '，执行接口已结束': '; execution interface closed',
 '前': 'Front',
 '右': 'Right',
 '后': 'Rear',
 '左': 'Left',
 '方向已确认': 'Directions verified',
 '方向未确认 · 沿用旧标签': 'Directions unverified · previous labels retained',
 '整段关键帧已采样校验；等待首帧显示确认。': 'Keyframes checked; waiting for the first rendered frame',
 '计划与模型预览绑定同一版本。': 'Plan and model preview share the same version.',
 '真实 RGB 快照 · 未校正 · 不是仿真渲染': 'Live RGB snapshot · unrectified · not a simulated render',
 '编译轨迹分段时长无效': 'Invalid compiled segment duration',
 '前侧': 'Front',
 '后侧': 'Rear',
 '右侧': 'Right',
 '左侧': 'Left',
 '停止请求': 'Stop request',
 '执行请求': 'Execution request',
 '上次结果：': 'Previous result:',
 '上次计划已中止并停稳：': 'Previous plan aborted and stopped:',
 '上次中止已停稳 · ': 'Previous abort confirmed stopped · ',
 '提示：此计划仅执行底盘，臂手已略过': 'Notice: base-only plan; arm / hand expression skipped',
 '测距：等待后台确认当前策略': 'Ranging: waiting for the current backend policy',
 '测距继续采集；当前执行策略尚未确认。近障停车不代表完整避障。': 'Ranging is still active. Execution policy is not yet confirmed; a '
                                   'near-obstacle stop is not complete avoidance.',
 '测距：路线已授权低速局部避障，原目标保留': 'Ranging: local low-speed recovery enabled; original target retained',
 '正常巡航仍按所选测距策略运行；预测制动或连续近距触发后，先确认停车，再选择退离、侧移和接回原目标。\n恢复阶段的新方向必须有新鲜测距；每步≤20cm、速度≤0.05m/s、总恢复路径≤1m。臂手维持姿态，随后续接。\nCodex仅选择有限候选，超时由本地反馈规划；暂无合法路线时保留任务。四条射线不代表完整空间覆盖。': 'Cruise '
                                                                                                                                                                   'uses '
                                                                                                                                                                   'the '
                                                                                                                                                                   'selected '
                                                                                                                                                                   'range '
                                                                                                                                                                   'policy. '
                                                                                                                                                                   'After '
                                                                                                                                                                   'predictive '
                                                                                                                                                                   'braking '
                                                                                                                                                                   'or '
                                                                                                                                                                   'repeated '
                                                                                                                                                                   'near '
                                                                                                                                                                   'readings, '
                                                                                                                                                                   'confirm '
                                                                                                                                                                   'a '
                                                                                                                                                                   'stop '
                                                                                                                                                                   'before '
                                                                                                                                                                   'retreating, '
                                                                                                                                                                   'sidestepping '
                                                                                                                                                                   'and '
                                                                                                                                                                   'rejoining '
                                                                                                                                                                   'the '
                                                                                                                                                                   'target.\n'
                                                                                                                                                                   'Recovery '
                                                                                                                                                                   'directions '
                                                                                                                                                                   'require '
                                                                                                                                                                   'fresh '
                                                                                                                                                                   'ranges: '
                                                                                                                                                                   'each '
                                                                                                                                                                   'step '
                                                                                                                                                                   '≤20 '
                                                                                                                                                                   'cm, '
                                                                                                                                                                   'speed '
                                                                                                                                                                   '≤0.05 '
                                                                                                                                                                   'm/s, '
                                                                                                                                                                   'total '
                                                                                                                                                                   'recovery '
                                                                                                                                                                   'path '
                                                                                                                                                                   '≤1 '
                                                                                                                                                                   'm. '
                                                                                                                                                                   'Arms '
                                                                                                                                                                   'hold '
                                                                                                                                                                   'position, '
                                                                                                                                                                   'then '
                                                                                                                                                                   'the '
                                                                                                                                                                   'task '
                                                                                                                                                                   'resumes.\n'
                                                                                                                                                                   'Codex '
                                                                                                                                                                   'selects '
                                                                                                                                                                   'from '
                                                                                                                                                                   'bounded '
                                                                                                                                                                   'candidates; '
                                                                                                                                                                   'local '
                                                                                                                                                                   'feedback '
                                                                                                                                                                   'planning '
                                                                                                                                                                   'handles '
                                                                                                                                                                   'timeouts. '
                                                                                                                                                                   'Hold '
                                                                                                                                                                   'if '
                                                                                                                                                                   'no '
                                                                                                                                                                   'route '
                                                                                                                                                                   'is '
                                                                                                                                                                   'valid. '
                                                                                                                                                                   'Four '
                                                                                                                                                                   'rays '
                                                                                                                                                                   'do '
                                                                                                                                                                   'not '
                                                                                                                                                                   'cover '
                                                                                                                                                                   'the '
                                                                                                                                                                   'entire '
                                                                                                                                                                   'environment.',
 '测距：忽略无效样本，有效读数参与近障停车': 'Ranging: ignore invalid samples; valid ranges trigger near-obstacle stops',
 '测距持续采集；无效、缺失或过期样本跳过，不因此阻断、暂停或中止路线。缺测时平移动态上限 0.10 m/s。\n同一方向连续 5 次新鲜有效读数低于 20 cm 时暂停；满足 35 cm / 3 次恢复条件并检查原目标后续行。\n会按距离和反馈可见性提前降速或暂停；此票据未启用主动侧绕。重新预览路线可核对局部恢复策略，不代表完整避障。': 'Ranging '
                                                                                                                                                                            'remains '
                                                                                                                                                                            'active. '
                                                                                                                                                                            'Invalid, '
                                                                                                                                                                            'missing '
                                                                                                                                                                            'or '
                                                                                                                                                                            'stale '
                                                                                                                                                                            'samples '
                                                                                                                                                                            'do '
                                                                                                                                                                            'not '
                                                                                                                                                                            'block '
                                                                                                                                                                            'or '
                                                                                                                                                                            'abort '
                                                                                                                                                                            'a '
                                                                                                                                                                            'route; '
                                                                                                                                                                            'translation '
                                                                                                                                                                            'is '
                                                                                                                                                                            'limited '
                                                                                                                                                                            'to '
                                                                                                                                                                            '0.10 '
                                                                                                                                                                            'm/s '
                                                                                                                                                                            'while '
                                                                                                                                                                            'data '
                                                                                                                                                                            'is '
                                                                                                                                                                            'missing.\n'
                                                                                                                                                                            'Five '
                                                                                                                                                                            'fresh '
                                                                                                                                                                            'readings '
                                                                                                                                                                            'below '
                                                                                                                                                                            '20 '
                                                                                                                                                                            'cm '
                                                                                                                                                                            'pause '
                                                                                                                                                                            'the '
                                                                                                                                                                            'route. '
                                                                                                                                                                            'Three '
                                                                                                                                                                            'readings '
                                                                                                                                                                            'above '
                                                                                                                                                                            '35 '
                                                                                                                                                                            'cm '
                                                                                                                                                                            'and '
                                                                                                                                                                            'a '
                                                                                                                                                                            'target '
                                                                                                                                                                            'check '
                                                                                                                                                                            'permit '
                                                                                                                                                                            'resumption.\n'
                                                                                                                                                                            'Speed '
                                                                                                                                                                            'may '
                                                                                                                                                                            'reduce '
                                                                                                                                                                            'or '
                                                                                                                                                                            'pause '
                                                                                                                                                                            'early. '
                                                                                                                                                                            'Active '
                                                                                                                                                                            'sidestepping '
                                                                                                                                                                            'is '
                                                                                                                                                                            'not '
                                                                                                                                                                            'enabled '
                                                                                                                                                                            'for '
                                                                                                                                                                            'this '
                                                                                                                                                                            'ticket. '
                                                                                                                                                                            'Preview '
                                                                                                                                                                            'again '
                                                                                                                                                                            'to '
                                                                                                                                                                            'inspect '
                                                                                                                                                                            'recovery '
                                                                                                                                                                            'policy; '
                                                                                                                                                                            'this '
                                                                                                                                                                            'is '
                                                                                                                                                                            'not '
                                                                                                                                                                            'complete '
                                                                                                                                                                            'avoidance.',
 '测距反馈无效或过期。': 'Range feedback invalid or stale.',
 '编译程序拒绝': 'Compiled program rejected',
 '模型预览：准备未完成': 'Preview: preparation incomplete',
 '模型预览：本地校验未通过': 'Preview: local checks did not pass',
 '；四轮停车已确认': '; four-wheel stop confirmed',
 '；停车仍待确认': '; stop confirmation pending',
 '本次': 'Current trial',
 '上次试走结果（非实时）· ': 'Previous trial result (historical) · ',
 '暂无读数': 'No reading',
 '信号不足': 'Weak signal',
 '不可用': 'Unavailable',
 ' 圈': ' rev',
 'SVT · 整机数字孪生工作台': 'Dengo · Robot Studio',
 '现场镜像': 'Live mirror',
 '仿真预览': 'Simulation',
 '全屏展示  F11': 'Display mode  F11',
 '等待数据': 'Waiting for data',
 '实时镜像 · 候选映射': 'Live · candidate',
 '跟随视角': 'Follow view',
 '等待关节数据': 'Waiting for joint data',
 '预览并校验': 'Preview & validate',
 '暂停预览': 'Pause preview',
 '未播放': 'Not playing',
 '现场里程是局部估计\n不等于世界定位': 'Local odometry estimate\nNot a world position',
 '双臂  /  14 关节': 'Arms / 14 joints',
 '角度来自真机反馈；模型方向与零位仍有候选项。': 'Measured joint angles. Axis signs and zero positions still need '
                           'calibration.',
 '灵巧手  /  双 O6': 'Hands / dual O6',
 '0–255 为设备原始通道；可视化转换仍待实物标定。': '0–255 raw device channels. Visual angle mapping needs physical '
                               'calibration.',
 '底盘与升降': 'Base & lift',
 '车轮相位未知；升降显示原始转数，不推算米。': 'Wheel phase is unknown. Lift reports raw revolutions, not metres.',
 'RGB、深度与 IMU': 'Vision, depth & IMU',
 '深度为双目估计，未接入避障。': 'Stereo depth estimate; not used for obstacle avoidance.',
 '热红外  /  Tiny-1C': 'Thermal / Tiny-1C',
 '等待热像与设备温度反馈': 'Waiting for thermal image and temperature',
 '等待热红外图像': 'Waiting for thermal image',
 '四向测距': 'Four-way ranging',
 '方向未确认 · 不作为已验证避障依据': 'Directions unverified; not validated for avoidance',
 '高级数据与来源': 'Data & provenance',
 '概览': 'Overview',
 '自主预览': 'Plan',
 '模型动画不会自动执行；真机仅执行上方同一哈希、通过后台校验的当前计划。': 'Preview never starts the robot. Execute applies only to the '
                                        'current compiled, validated plan.',
 '现场遥测  ·  全身模型  ·  等待新鲜反馈': 'Live telemetry · whole-body model · waiting for fresh feedback',
 '请选择动作或路线': 'Choose an action or route',
 '模型预览：等待当前计划': 'Preview: waiting for a plan',
 '预览校验': 'Preview',
 '真机执行': 'Execute',
 '停止计划': 'Stop',
 '执行详情与校验原因': 'Execution details',
 '后台未连接': 'Backend disconnected',
 '计划已更新，请预览并校验。': 'Plan changed. Preview and validate again.',
 '已提交只读编译校验；准备过程不会使能或转舵。': 'Read-only checks submitted. Preparation does not enable motors or steer '
                           'wheels.',
 '编译计划预览 · 尚未执行': 'Compiled preview · not executed',
 '模型预览已加载；真机能否执行，请看“当前计划”顶部的执行状态与具体原因。': 'Model preview loaded. Current execution readiness and reasons '
                                         'appear in the plan panel.',
 '执行请求已提交 · 等待仲裁确认；不会自动重复。': 'Execution request submitted · waiting for arbitration. It will not repeat '
                             'automatically.',
 '可选择或准备下一计划': 'Choose or prepare the next plan',
 '当前计划已准备': 'Current plan prepared',
 '执行请求已接受': 'Execution request accepted',
 '调整轮组方向': 'Aligning wheels',
 '轮组已对齐': 'Wheels aligned',
 '执行中': 'Running',
 '正在停止': 'Stopping',
 '测距暂失，停车等待恢复': 'Range signal lost; stopped while waiting for recovery',
 '测距保护停车': 'Range-protection stop',
 '暂停等待障碍离开（任务保留）': 'Waiting for obstacle clearance; task retained',
 '正在恢复原路线': 'Resuming original route',
 '保持等待，请改路或取消': 'Task held; change route or cancel',
 '核验停止/保持': 'Verifying stop / hold',
 '本次已结束': 'This run has ended',
 '故障保持': 'Fault held',
 '只读校验中': 'Read-only validation',
 '动作库': 'Actions',
 '等待路点': 'Waiting for waypoints',
 '臂手表达：左右交替招引': 'Arm & hand gestures: alternating beckon',
 '编辑 / 新建自定义路线': 'Edit or create a route',
 '路线名称': 'Route name',
 '自定义路线': 'Custom route',
 '平移请求上限 0.03–0.50 m/s；实际按距离、反馈与加减速降速，不是恒速。': 'Requested translation cap: 0.03–0.50 m/s. Actual speed '
                                              'varies with distance, feedback and acceleration.',
 '小幅升降（等待高度与机械限位标定）': 'Small lift motion · awaiting height and limit calibration',
 '暂停': 'Pause',
 '左眼 RGB · 已校正 · 与深度来自同一帧': 'Left RGB · rectified · paired with depth from the same frame',
 '预览含未知或非有限关节值': 'Preview contains unknown or nonfinite joint values',
 '编译预览关节不属于当前模型': 'Compiled preview joints do not belong to this model',
 '预览底座位置或姿态无效': 'Invalid preview base position or orientation',
 ' 速度保护': ' speed protection',
 '模型预览与本次执行都采用仅底盘计划；不会自动执行或重试臂手。': 'Preview and execution use the base-only plan. Arms and hands will '
                                   'not run or retry automatically.',
 '准备未完成': 'Preparation incomplete',
 '模型预览：已校验并显示': 'Preview: validated and displayed',
 '模型预览：可用，等待显示校验': 'Preview: available; awaiting display checks',
 '模型预览：请点击“预览并校验”': 'Preview: click Preview & validate',
 '请查看停止确认与设备反馈': 'Inspect stop confirmation and device feedback',
 '暂停等待测距恢复': 'Paused for range recovery',
 '测距保护停车中': 'Range protection stopping',
 '转舵暂停，等待轮组稳定后继续': 'Steering paused until wheels are stable',
 '自主避障：等待轮组稳定后继续': 'Local recovery: waiting for stable wheels',
 '自主避障：确认停稳': 'Local recovery: confirming stop',
 '自主避障：Codex 选择候选': 'Local recovery: Codex selecting a candidate',
 '自主避障：调整轮组': 'Local recovery: aligning wheels',
 '自主避障：低速退离或侧移': 'Local recovery: slow retreat or sidestep',
 '自主避障：重新测距与判断': 'Local recovery: measuring and reassessing',
 '自主避障：接回未完成目标': 'Local recovery: rejoining the remaining target',
 '任务保留：暂无可执行绕行': 'Task retained: no executable detour',
 '暂停核验上身停止（任务保留）': 'Checking upper-body stop; task retained',
 '仅底盘继续原路线': 'Base continues the original route',
 '正在确认停稳': 'Confirming stationary state',
 '准备执行，轮组对齐': 'Preparing execution; aligning wheels',
 '准备执行，轮组已对齐': 'Preparing execution; wheels aligned',
 '真机执行：': 'Execution:',
 '真机执行未就绪 · 模型预览未通过': 'Execution not ready · model preview failed',
 '；异常：': '; error:',
 '网格 ': 'Grid ',
 ' m · 局部 X / Y（米） · 滚轮缩放 / 右键拖动': ' m · local X / Y (m) · scroll to zoom / right-drag to pan',
 '点击添加仿真路点 · 仅本地预览': 'Click to add preview waypoints · local preview only',
 '整机数字孪生工作台': 'Robot Studio',
 '⌁\n自主预览': 'Plan',
 '◉\n运行概览': 'Overview',
 '▤\n动作库': 'Actions',
 '机器人全身姿态': 'Whole-body Robot Pose',
 '重置视角': 'Reset view',
 '截图': 'Capture',
 '拖动旋转  ·  右键平移  ·  滚轮缩放': 'Drag to orbit · right-drag to pan · scroll to zoom',
 '回到实况': 'Back to live',
 '局部里程与轨迹': 'Odometry & Route',
 '航向 / °': 'Heading / °',
 '累计路程 / m': 'Distance / m',
 '定位': 'Locate',
 '适合': 'Fit',
 '左眼 RGB': 'Left RGB',
 '深度 · CPU': 'Depth · CPU',
 '当前计划已变化，旧执行票据已撤销；尚未提交真机执行。': 'The plan changed and its previous ticket was revoked. No execution was '
                               'submitted.',
 '计划后台未连接；可以选择仅模型演示。': 'Planning backend disconnected. Model-only demonstrations remain available.',
 '现场镜像：绿色为实测，蓝色为已编译计划。停止按钮、手柄 B 或实体急停可中止。': 'Live mirror: blue is measured, amber is the compiled plan. '
                                            'Stop, gamepad B or the physical E-stop can interrupt.',
 '停止请求已提交 · 等待底盘与上身停止/保持确认。': 'Stop request submitted · waiting for base and upper-body confirmation.',
 '执行器已确认停止，可选择并预览下一计划。': 'Actuators confirmed stopped. Choose and preview the next plan.',
 '执行器已确认停止': 'Actuators confirmed stopped',
 '暂停核验上身停止（底盘任务保留）': 'Checking upper-body stop; base task retained',
 '臂手表达已停止，底盘继续原路线': 'Arm / hand expression stopped; base continues the route',
 '转舵暂停：等待轮组稳定后继续': 'Steering paused until wheels are stable',
 '自主避障：重新观察': 'Local recovery: observing again',
 '自主避障：接回原目标': 'Local recovery: rejoining the target',
 '执行接口断连 · 等待停止确认': 'Execution disconnected · waiting for stop confirmation',
 '本地预览拒绝': 'Local preview rejected',
 '，另含对齐和反馈等待。速度为上限，会随距离、反馈、加减速和短段长度降低；旋转保持单独限速。': ', plus alignment and feedback waiting. Speed is a '
                                                  'cap; distance, feedback, acceleration and short '
                                                  'segments can lower it. Rotation has a separate '
                                                  'limit.',
 '\n上次结果（非实时）：': '\nPrevious result (historical):',
 '动作与表达': 'Move with intention.',
 '选择后进入上方当前计划。\n预览校验通过后，再明确点击执行。': 'Choose an expression for the current plan.\n'
                                   'Preview it, then explicitly choose Execute.',
 '加载 GPT / 语义规划 JSON': 'Import GPT / semantic plan JSON',
 '仅模型演示（不执行）': 'Model-only demonstration',
 '路线工作区': 'Make your next move.',
 '点选路线 → 上方预览校验 → 真机执行': 'Choose a route → Preview → Execute',
 '保留路线，从当前位置重新出发': 'Rebase route to current pose',
 '臂手起始姿态不符合时，可取消此项并重新预览，仅执行底盘路线。': 'If the initial arm posture is unsuitable, clear this option and '
                                   'preview a base-only route.',
 '从当前位置新建自定义路线': 'New route from current pose',
 '循环次数': 'Loops',
 '请求速度上限': 'Requested speed cap',
 '生成模板路点': 'Create template waypoints',
 '在地图添加路点': 'Add waypoints on the map',
 '撤销末点': 'Undo last',
 '清空': 'Clear',
 '保留路线形状，从当前位置重新出发': 'Keep route shape; rebase to current pose',
 '保存到路线库': 'Save to route library',
 '载入已停稳的中断路线': 'Load stopped-route checkpoint',
 '预览并校验路线与臂手动作': 'Preview route, arms & hands',
 '仅演示底盘轨迹（不校验执行）': 'Base path demo only · no execution checks',
 '现场同步': 'Live sync',
 '仅仿真 · 真机不执行': 'Simulation only',
 '尚未收到遥测快照': 'No telemetry snapshot received',
 '映射刚刚改变，请等待下一帧': 'Mapping just changed; wait for the next frame',
 '继续': 'Resume',
 '导入内容仅为候选；需后台按同一 schema 编译、预览校验后才能执行。': 'Imported content is a proposal. It needs backend compilation '
                                         'and matching preview checks before execution.',
 '自定义路线 · 请添加途经点': 'Custom route · add waypoints',
 '已记录当前起点；点击里程图添加途经点，完成后预览并校验。': 'Current start recorded. Add waypoints on the odometry map, then '
                                 'preview and validate.',
 '自定义路线编辑中；保存和编辑不会让真机运动。': 'Editing a custom route. Saving and editing do not move the robot.',
 '点击里程图添加途经点；可缩放、右键平移，或用“当前位置”回到机器人附近。': 'Click the odometry map to add waypoints. Scroll to zoom, '
                                         'right-drag to pan, or Locate to return to the robot.',
 '路线设置已更新，请重新预览并校验。': 'Route settings changed. Preview and validate again.',
 '请先暂停当前预览，再编辑路点。': 'Pause the current preview before editing waypoints.',
 '路点已更新，旧票据已撤销。': 'Waypoints changed; previous ticket revoked.',
 '路点已清空；下一次点击从当前位姿建立新起点': 'Waypoints cleared. The next click starts from the current pose.',
 '末点已撤销，请重新预览。': 'Last waypoint removed. Preview again.',
 '旧路线请求上限 0.02 m/s 已原样保留；请明确提高到至少 0.03 m/s 后重新预览，系统不会静默提高请求速度。': 'Previous 0.02 m/s cap retained. '
                                                                 'Explicitly raise it to at least 0.03 '
                                                                 'm/s before previewing; the system '
                                                                 'will not silently increase it.',
 '模板已从当前位姿生成，可预览路线与臂手动作。': 'Template placed at the current pose. Preview the route and arm / hand '
                           'actions.',
 '仅演示底盘轨迹；要查看与执行一致的臂手动作，请使用“预览并校验”。': 'Base-path demonstration only. Use Preview & validate to see the '
                                      'arm / hand motions used by execution.',
 '操作未完成：': 'Action incomplete:',
 '；候选映射待标定。': '; candidate mapping needs calibration.',
 '左手': 'Left hand',
 '右手': 'Right hand',
 '前左 FL': 'Front left FL',
 '前右 FR': 'Front right FR',
 '后左 RL': 'Rear left RL',
 '后右 RR': 'Rear right RR',
 '\n四轮绝对相位未标定。': '\nAbsolute wheel phase is uncalibrated.',
 ' · 仅显示，未接入避障': ' · display only; not used for avoidance',
 '四向测距  /  ': 'Four-way ranging /  ',
 '/4 有效': '/4 valid',
 '左眼 RGB · 已校正': 'RGB · rectified',
 '左眼 RGB · 未校正': 'RGB · unrectified',
 '深度 · CPU ': 'Depth · CPU ',
 ' · 当前帧': ' · current frame',
 ' · 近 0.3 m / 远 8.0 m · 未接入避障': ' · near 0.3 m / far 8.0 m · not used for avoidance',
 '关闭': 'Close',
 '无法保存窗口截图': 'Could not save the window screenshot',
 '截图已保存：': 'Screenshot saved:',
 '预览映射未完整：': 'Preview mapping incomplete:',
 '提示：起始肘角与旧调试姿态不同': 'Notice: initial elbow angle differs from the previous test posture',
 '提示：有非阻断警告，请查看执行详情': 'Notice: nonblocking warnings; see execution details',
 '模型预览：尚未完成 · ': 'Preview: incomplete · ',
 '测距暂失，已停车等待有效反馈恢复。': 'Range signal lost; stopped until valid feedback returns.',
 '四路测距局部避障；尚无完整环境地图与扫掠空间验证。': 'Local avoidance uses four range rays. A complete environment map and '
                              'swept-volume checks are not available.',
 '请先选择动作或生成路线': 'Choose an action or create a route first',
 '准备未完成：': 'Preparation incomplete:',
 '本次点击未新增执行：': 'No new execution was submitted by this click:',
 '；必要时使用实体急停或手柄 B。': '; use the physical E-stop or gamepad B if needed.',
 '模型预览：接口不可用，当前校验状态未知': 'Preview: interface unavailable; validation status unknown',
 '本地预览拒绝：': 'Local preview rejected:',
 '停止状态待确认': 'Stop status unconfirmed',
 '反馈断连或过期，停止状态待确认': 'Feedback disconnected or stale; stop status unconfirmed',
 '计划后台未连接': 'Planning backend disconnected',
 '提示 / 警告（不单独阻断执行）：': 'Nonblocking notices / warnings:',
 '共 ': 'Total ',
 ' 段': ' segments',
 '计划版本': 'Plan version',
 '当前步骤': 'Current step',
 '本段实际进度': 'Segment progress',
 '横向 / 航向偏差': 'Lateral / heading error',
 '请求 / 编译平移上限': 'Requested / compiled translation cap',
 '本段限速 / 实测轴向速度': 'Segment cap / measured axial speed',
 '\n动作采样约 ': '\nSampled action duration ≈ ',
 '执行中请保持现场镜像，结束后可继续模型演示': 'Stay in Live mirror during execution. Model demos are available after it '
                          'ends.',
 '仅模型演示，执行票据已撤销：': 'Model-only demonstration; execution ticket revoked:',
 '加载规划 JSON': 'Import plan JSON',
 '规划 JSON 超过大小限制': 'Plan JSON exceeds the size limit',
 '任务仍在执行或等待停车确认，结束后可新建路线': 'Task is running or awaiting stop confirmation. Create a route when it '
                           'finishes.',
 '机器人已离开原起点；请新建路线，或点击“从当前位置重新出发”保留路线形状': 'Robot has left the original start. Create a new route or '
                                         'rebase the existing shape to the current pose.',
 '路线已清空，请重新生成': 'Route cleared; create it again',
 '”；以后加载时按当前朝向重新放置，仍需预览校验。': '”. Loading will place it at the current heading; preview checks are still '
                             'required.',
 '路线库为空，请先保存一条自定义路线': 'Route library is empty. Save a custom route first.',
 '已载入剩余位置目标，保留原局部坐标；转向将重新规划。请核对环境并重新预览，之后手动执行。': 'Remaining position targets loaded in the original '
                                                 'local frame. Turns will be replanned. Check '
                                                 'surroundings, preview, then execute manually.',
 '中断路线已载入，未自动恢复运动。请先确认原障碍已清除或编辑绕行途经点，再预览校验。': 'Interrupted route loaded without resuming motion. Clear '
                                              'the obstacle or edit a detour, then preview and '
                                              'validate.',
 '已保留路线形状，起点和朝向改为当前位姿；请重新预览。': 'Route shape retained; start and heading now use the current pose. '
                               'Preview again.',
 '请先在里程图添加途经点，或生成/加载路线': 'Add waypoints on the odometry map, or create / load a route first',
 '起点已变化，请先点击“从当前位置重新出发”': 'Start position changed; rebase to the current pose first',
 '模板路线': 'Template route',
 '升降 · ': 'Lift · ',
 '双目采样': 'Stereo capture',
 '陀螺相对航向': 'Relative gyro heading',
 '偏航角速度': 'Yaw rate',
 'IMU 温度': 'IMU temperature',
 '热像采样': 'Thermal capture',
 '最低 / 最高': 'Minimum / maximum',
 '中心温度': 'Centre temperature',
 '序列记录': 'Sequence recording',
 '暂不可用': 'Unavailable',
 ' / 中心 ': ' / centre ',
 ' · 完成': ' · complete',
 '保存工作台截图': 'Save studio screenshot',
 '执行准备中': 'Preparing execution',
 '真机执行未就绪 · ': 'Execution not ready · ',
 ' 项阻断': ' blockers',
 '真机执行：已就绪，等待明确点击执行': 'Execution: ready for an explicit Execute click',
 '真机执行：未就绪': 'Execution: not ready',
 '固定 · ': 'Template · ',
 '已存 · ': 'Saved · ',
 '机器人已离开旧路线起点，请点击路线区“保留路线，从当前位置重新出发”，再预览校验；不会自动执行': "Robot has left this route's start. Rebase the "
                                                    'route to the current pose, then preview. This does '
                                                    'not execute automatically.',
 '停止请求未确认：': 'Stop request unconfirmed:',
 '计划接口不可用：': 'Plan interface unavailable:',
 '尚未编译': 'Not compiled',
 '起点已变化；请新建自定义路线或从当前位置重新定位后再编辑': 'Start changed. Create a new route or rebase it to the current pose '
                                 'before editing.',
 '已保存“': 'Saved “',
 '路线已加载到当前起点与朝向；请预览并校验后执行。': 'Route placed at the current start and heading. Preview and validate '
                             'before execution.',
 '载入中断路线检查点': 'Load interrupted-route checkpoint',
 '    左 / 右': '    Left / right',
 '新鲜反馈 ': 'Fresh feedback ',
 '/14 · 使能 ': '/14 · enabled ',
 ' · 失能 ': ' · disabled ',
 ' · 其他状态 ': ' · other ',
 '\n最高驱动温度 ': '\nHighest motor temperature ',
 ' 原始通道': ' raw channels',
 '暂无新鲜反馈': 'No fresh feedback',
 '未就绪': 'Not ready',
 '未在记录': 'Not recording',
 '图像解码失败': 'Image decode failed',
 '热像数据不可用': 'Thermal unavailable',
 'CPU 双目深度估计': 'CPU stereo depth estimate',
 'Tiny-1C 热红外': 'Tiny-1C thermal',
 ' · 路程 ': ' · distance ',
 ' m · 剩余 ': ' m · remaining ',
 '模型映射版本已改变，请重新预览并校验。': 'Model mapping changed. Preview and validate again.',
 '底座未知': 'Base unknown',
 '同一编译计划已完成关键帧校验并显示。': 'The same compiled plan passed keyframe checks and was displayed.',
 '有效局部估计': 'Valid local estimate',
 '当前里程不可用': 'Odometry unavailable',
 '冻结局部估计': 'Frozen local estimate',
 '未观测 CAD 原点': 'Unobserved CAD origin',
 '界面预览已暂停：': 'Interface preview paused:',
 '恢复第 ': 'Recovery step ',
 ' 步 · ': ' · ',
 ' cm · 原路线目标保留': ' cm · original target retained',
 '旧请求上限 0.02 m/s 已保留，低于实机可执行范围；请明确调整到至少 0.03 m/s 后重新预览。': 'Previous 0.02 m/s cap retained, below the '
                                                          'executable range. Explicitly select at least '
                                                          '0.03 m/s and preview again.',
 ' 帧': ' frames',
 '深度暂不可用': 'Depth unavailable',
 '相机数据不可用': 'Camera unavailable',
 ' / 最高 ': ' / maximum ',
 ' 数据流': ' streams',
 '● 数据读取异常': '● Telemetry read error',
 '姿态保留 · 当前数据不可用': 'Pose retained · current data unavailable',
 ' · 历史有缺口': ' · history has gaps',
 '现场遥测 · 映射 ': 'Live telemetry · mapping ',
 ' 帧 · 真机执行需匹配当前编译计划与单次票据': ' frames · execution requires the current compiled plan and a single-use '
                            'ticket',
 ' · 当前读取异常': ' · current read error',
 'Codex 建议：': 'Codex suggestion:',
 '本地反馈规划：': 'Local feedback plan:',
 '等待模型预览和执行条件校验': 'Waiting for model preview and execution checks',
 '正在记录 · ': 'Recording · ',
 '局部估计': 'Local estimate',
 '底座位置保留': 'Previous base position retained',
 '底座使用未观测 CAD 原点': 'Base uses an unobserved CAD origin',
 ' 映射 / ': ' mapped / ',
 ' 保留或未知 · ': ' held or unknown · ',
 '遥测读取失败，姿态冻结：': 'Telemetry read failed; pose frozen:',
 '仿真 X ': 'Simulation X ',
 ' m\n航向 ': ' m\nHeading ',
 ' · 最低 ': ' · minimum ',
 '停步观察': 'Pause & observe',
 '邀请跟随': 'Follow me',
 '后退让行': 'Make room',
 '左侧引导': 'This way · left',
 '右侧引导': 'This way · right',
 '右侧意图': 'This way · right',
 '双手欢迎': 'A warm welcome',
 '右手招呼': 'Say hello',
 '左侧绕行引导': 'Guide around · left',
 '右侧绕行引导': 'Guide around · right',
 '左右确认': 'Look both ways',
 '小范围闭合巡游': 'Neighbourhood loop',
 '左侧礼让巡游': 'Yield to the left',
 '右侧礼让巡游': 'Yield to the right',
 '前进与返回': 'Out & back',
 '空间导航': 'Navigation',
 '社交表达': 'Expression',
 '协同表达': 'Whole-body',
 '方向未确认': 'Directions unverified',
 '边长25厘米的闭合方形，每圈1米。': 'A 25 cm square, returning to the start. One metre per loop.',
 '先左移，再前进，沿闭合路线返回。': 'Move left, move forward, then close the loop.',
 '先右移，再前进，沿闭合路线返回。': 'Move right, move forward, then close the loop.',
 '向前30厘米，再沿原路返回。': 'Move forward 30 cm, then return along the same path.',
 '准备过程不会使能或转舵': 'Preparation does not enable motors or steer wheels',
 '前进 20 厘米': 'Forward 20 cm',
 '邀请同行': 'Come along',
 '向左让行': 'Yield left',
 '向右让行': 'Yield right',
 '停步示意': 'Pause & signal',
 '后退保持距离': 'Make room',
 '左前方引导': 'Guide diagonally left',
 '右前方引导': 'Guide diagonally right',
 '向左转向观察': 'Look left',
 '向右转向观察': 'Look right',
 '双手问候': 'A warm welcome',
 '基础动作': 'Essentials',
 '基础底盘动作，保持双臂和双手姿态。': 'Move the base while keeping arms and hands in place.',
 '双臂与四指招引，向前移动25厘米。': 'Invite with both arms and fingers as Dengo moves forward 25 cm.',
 '左臂示意，向自身左侧平移25厘米。': 'Gesture with the left arm and move 25 cm to the robot’s left.',
 '右臂示意，向自身右侧平移25厘米。': 'Gesture with the right arm and move 25 cm to the robot’s right.',
 '底座保持不动，抬起双前臂后放回。': 'Stay in place, lift both forearms, then return.',
 '双臂简短示意，同时后退25厘米。': 'A short two-arm gesture while stepping back 25 cm.',
 '左手指示方向，沿左前方斜行约25厘米。': 'Guide with the left hand while moving diagonally forward-left about 25 cm.',
 '右手指示方向，沿右前方斜行约25厘米。': 'Guide with the right hand while moving diagonally forward-right about 25 cm.',
 '底座左转15度，左前臂轻抬。': 'Turn left 15° and lift the left forearm slightly.',
 '底座右转15度，右前臂轻抬。': 'Turn right 15° and lift the right forearm slightly.',
 '原地抬起双前臂，两次四指屈伸示意。': 'Lift both forearms in place and flex four fingers twice.',
 '原地抬右前臂，四指屈伸后返回。': 'Lift the right forearm in place, flex four fingers, then return.',
 '先左移20厘米，再向前25厘米，左手配合示意。': 'Move left 20 cm, then forward 25 cm with a left-hand cue.',
 '先右移20厘米，再向前25厘米，右手配合示意。': 'Move right 20 cm, then forward 25 cm with a right-hand cue.',
 '先左转12度，再回到起始朝向，两臂依次示意。': 'Turn left 12°, then return to the starting heading with alternating arm '
                           'cues.',
 '轮组故障': 'Wheel fault',
 '起始肘角': 'initial elbow angle',
 '任务保留': 'task retained',
 '仅底盘继续': 'base-only continuation',
 '臂手表达已停止': 'arm / hand expression stopped',
 '停止请求已提交': 'Stop request submitted',
 '右肘从实测': 'Right elbow starts at measured ',
 '起步；旧近零姿态仅作提示。': ' ; previous near-zero posture is advisory only.'}

_CJK = re.compile(r'[\u4e00-\u9fff]')
# Longest phrases first prevents e.g. a full status being broken by a short label.
_PARTS = sorted(((k,v) for k,v in TEXT.items() if len(k.strip()) > 1), key=lambda p:len(p[0]), reverse=True)


def ui_title(value):
    text = str(value or '')
    return TEXT.get(text, text)


def ui_text(value):
    text = str(value if value is not None else '')
    if not _CJK.search(text):
        return text
    if text in TEXT:
        return TEXT[text]
    for original, translated in _PARTS:
        if original in text:
            text = text.replace(original, translated)
    return text.replace('：', ': ').replace('；', '; ').replace('（', ' (').replace('）', ')')
