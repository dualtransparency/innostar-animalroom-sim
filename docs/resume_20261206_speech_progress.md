# Engineer voice：里程、状态与简短行进交流

用户要求加入走了多少米、机器人状态、正常行进交流。已实现单向本地播报，没有麦克风/ASR/语音控制，未操作真机、CAN、ROS、驱动或系统服务。

## 本轮变更

- 新增 `scripts/engineer_speech_progress.py`：实际仿真frame的XY累计；20秒低频进度，35秒首次交流/随后45秒，10秒错峰；完成汇总。断流/跳变/中途接入时不称完整里程。
- 新增 `scripts/engineer_physical_narration.py`：已有MotionPlanClient view + OdometryTrail summary，必须同一任务准备阶段起点、连续同源新鲜反馈；只称里程计估计；真机交流同样低频，绕障/暂停/故障时静默。无I/O/控制依赖。
- `engineer_speech_events.py`：受限数字和枚举模板、低优先级进度与独立汇总通道。
- `engineer_voice.py`：Progress & conversation持久化开关、Status按钮、统一播报run ID与跨模式清理；通知保持非阻塞。
- `animalroom_workspace.py` / `twin_dashboard.py`：复用已有状态，未增加轮询。
- `check_engineer_voice_simulation.py`：仿真全流程验收增补距离/Status/交流/总结检查；暂停10秒，点击Status。

## 验证结果

- 151项 `test_engineer_*.py` 通过，真实Dashboard离屏检查通过。
- 仿真日志：`log/engineer_speech_workflow/20261206_214234_062830/result.json`。
- 21条完整播放回执，仿真96.92s、墙钟135.30s。
- 实际仿真里程7.1727204958m，与UI7.1727205320m一致；播报取1位小数。
- 所有新增类别都成功播放，原开门/房间/笼位/动物/手势/观察/完成保持。
- `physical_client_absent=true`。真机语音路径只做了离线测试，未实物执行。

## 当前窗口与后续

目前运行 `scripts/check_engineer_voice_simulation.py`，simulation-only，任务完成后保持打开，测试定时器已停，不自动重跑。正常Studio开机不会自动执行测试任务。新版物理交流适配在最后仿真运行期间补测完成，下一次正常启动会加载它；本次当前仿真不涉及物理分支。

设施真机编排保留已有步骤/停止播报，尚未接入全任务累计语音；不把设施显示XY折线当合格里程。后续如需要，按整任务身份复用可靠里程源，不能直接累加每个底层请求。当前Status无合格快照时说明不可用。

详见 `docs/engineer_voice.md`。本轮未提交Git或上传仓库；已有脏文件保留。
