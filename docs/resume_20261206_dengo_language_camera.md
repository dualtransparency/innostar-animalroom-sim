# 接续：Dengo话术与相机预览开关

用户要求去除语音“仿真”前缀、偶尔用Dengo主语、梳理语言并增加测试，为次日实验室实测准备；MuJoCo加入不用一直开启的camera开关。

已完成：

- `engineer_speech_events.py`统一自然、简短工程语言；模式仍保留于元数据及UI。实验室不再误称动物或笼位，开始用Dengo，正常过程省略主语。门口检查/记录只描述进入环节，不伪称实体执行或采集成功。
- UI顶部`Camera preview`持久化开关：Studio读图/解码/预览/自动机器人相机视角暂停；关闭时明确Off并清理旧帧。共享相机采集、传感器数据、Welfare、任务证据截图/几何可见性照常。这不是摄像头电源或采集服务开关。
- 图像worker按generation抛弃切换前在途帧；普通数据页、底部卡、全屏、弹窗入口均覆盖。
- 修复实验室轻量测试/可选语音路径中缺少`_voice_planning_id`时读取异常，未修改运动控制逻辑。

验证：164项语音及场景测试、14项实验室/预览测试、5项新增开关测试、46项既有图像/显示测试、实际Dashboard离屏检查通过。64条话术合成成功。

四生产场景回放报告：`log/engineer_speech_language_20261206/offline_scenario_matrix.json`；覆盖9m实验室任务、模拟行人阻挡后恢复、双笼巡查等。

当前窗口是新一轮`check_engineer_voice_simulation.py`的simulation-only GUI，完成后保留。联合报告：`log/engineer_speech_workflow/20261206_221241_201344/result.json`。21条播放成功；累计7.172720532m；camera切换不改变任务；最终关闭预览并保存设置。没有创建真机客户端，没有发送机器人指令/修改CAN、ROS、系统服务或驱动。

次日：用户到场后再核对实验室尺寸、中心起点、身体朝向和地图对应，先短段核对执行回执、停止、里程，再完整路线。不要仅凭本轮软件测试宣布物理执行合格。设施真机编排尚未增加整任务里程播报，基础执行界面已接入的真机语音路径也仍需实物验证。

语言/界面说明：`docs/engineer_voice_language.md`，运行说明`docs/engineer_voice.md`；起点与物理测试流程`docs/laboratory_execution_sop.md`。未提交或推送Git，保留已有脏文件。
