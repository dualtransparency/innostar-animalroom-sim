# 2026-12-06：工程师语音播报进度

已实现普通话单音色本地播报：Piper华严medium，独立speech-tools环境。固定事件短句缓存读取，未缓存时才加载模型，CPU单线程。UI右栏下方有开关、100%语音流音量、Test和Silence；设置持久化。Welfare期间普通自动通知暂停，关键告警仍可提示。

规划/预览/Agent事件来自原UI回调，真机状态来自原有只读反馈；无新增控制客户端、CAN/ROS请求、机器人服务或驱动修改。区分提交回执、实测确认、停止确认、缺测、障碍和终态，不读自由Agent输出。启动不重播历史任务。

事件/队列策略31项、Qt调度20项、合成缓存8项、相关现有UI单测58项及实际EngineerVoice离屏Dashboard检查通过。仅播放“语音播报已就绪”一次，USB音频输出正常结束。没有运行任何机器人运动；真实运动播报尚待用户下一次正常操作核对。

Studio保持原有 `--simulation-only --windowed --welfare` 参数重开，语音面板已接入；这不是启用真机执行。之前镜子游戏、媒体播放和传感器显示保留。运行说明见 `docs/engineer_voice.md`，日志 `log/engineer_speech_20261206/`。

部署：`bash scripts/setup_engineer_speech.sh` 安装独立环境、验证模型哈希并无声预热；不需要改系统Python。模型未加入仓库，许可证与来源位于 `external/engineer_speech/`。未提交或推送Git。
