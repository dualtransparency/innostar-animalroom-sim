# 2026-12-06 仿真流程播报补全

已加入行走、具体门的开关、实际房间进入、目标笼位到达、臂手互动、观察和动物可见。SimulationNarrator只读生产仿真时间线；到房间由实际模型XY跨房间边界判断。可见性读取真实MuJoCo相机与动物几何，最多5条射线，不改模型，不用真实相机和云端识别。

队列分state/activity/milestone，保留独立到达与可见信息，普通活动短句允许播完；暂停、停止和关键故障仍优先。中文房间和笼位由受限字段生成，未接入自由模型文本。所有流程均标明仿真，实验室场景不冒称动物。

完整可见、可听验收通过：`log/engineer_speech_workflow/20261206_211837_747821/result.json`。比格犬1307房左侧上层1号笼，7.17m、96.92s仿真，15句完整播出；观察到目标头部的模拟视线证据。真实执行客户端一直禁止，无机器人运动指令。界面停留在完成状态，仍为纯仿真。

入口：现有Studio语音面板。复测脚本 `scripts/check_engineer_voice_simulation.py`；它自动跑仿真和声音，使用前关闭已有Studio。正常开机Studio不会自动执行此测试。

主要文件：engineer_simulation_narration.py、engineer_sim_visibility.py、engineer_speech_events.py、engineer_voice.py、animalroom_workspace.py。文档 `docs/engineer_voice.md` 已更新。未提交或推送Git。
