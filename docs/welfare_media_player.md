# 动物福利：情景编排与 Studio 全屏播放

2026-12-06 更新。入口为 Dengo / Innostar Animal Care 左侧 **Welfare**。
本版按用户后续要求，把单文件播放台扩展为人工点击触发的情景编排；原始媒体来源与许可仍保存在 `assets/welfare/实验动物房视听交互方案.md`。

新增独立的`Mirror interaction`小游戏：5秒镜面后渐变进入热红外灰度画面，详见[照镜子互动说明](welfare_mirror_game.md)。它与媒体播放互斥，不改变已有编排。

## 现在如何使用

1. 选择物种：Rhesus macaque、Cynomolgus macaque 或 Beagle。
2. 查看情景卡片的媒体顺序，点击相应编排的播放按钮；媒体段连续执行，没有自动 quiet interval。
3. 当前 Studio 主窗口自动进入媒体全屏，不必先打开独立 Animal display，也不必勾选 Active choice。
4. 全屏默认面向动物：音乐显示黑底动态猴子／狗，视频保留原画面，不常驻文字、按钮或进度条。点击画面可临时唤出操作员控制，5秒后自动隐藏；Stop media取消整套编排，Back to Studio或Esc停播并返回，Space停止编排，F11退出媒体全屏。
5. 视频在全屏中按比例铺满，裁去必要的边缘，不拉伸；控制条作为浮层出现，不改变画面大小。普通操作员预览保留完整画面。
6. 音乐角色会摆动身体、手脚、耳朵／尾巴、眨眼和张嘴。动画时钟独立于曲目位置，连续换曲时保留角色与画面，不重置动作。实际曲目、进度、解码电平、输出设备仍可在操作员界面及临时浮层查看。独立动物窗口保留为可选的第二显示器输出。

**点击按钮代表操作员发起，不代表动物主动选择。** 新记录使用 `initiation=operator/program`，没有人工提供的动物选择证据时 `choice_observed=false`。原来的 Active choice 是沿用原方案的逐次确认，本版按用户要求不再将其作为手动播放入口的必要操作。

同类影像仍需要单独启用，V02 仍仅供工作人员审片，不进入动物播放编排；V05 已撤下。播放不会发送机器人运动请求，不启用 CAN、ROS 或执行器。

## 预设编排

| 编排 | 场景标签 | 内容概要 |
|---|---|---|
| Routine listening | 平稳清醒、日常活动后 | 猴：溪水/风叶；犬：《月光》/《G 弦》。两段完整播放，连续执行。 |
| Beagle relaxation videos | 比格犬影音体验 | 新导入的犬用视频1 V10 → 视频2 V11，两项完整播放、保留原声，合计约28分34秒，无安静间隔。 |
| Nature scenes | 主动探索、对环境画面有兴趣 | 有声林溪V06 → 有声树叶V07，连续播放。 |
| Slow nature exploration | 对缓慢动景好奇 | 树叶动画V08，保留原声。 |
| Familiar sensory option | 重复已在本地平稳接受的选项 | 猴：风叶A02；犬：《月光》A06。均完整播放并显示动态角色。 |
| Quiet observation | 休息、警戒、回避、状态不确定 | 90秒暗屏，不增加声音，供照护员观察与检查诱因。 |
| Familiar social imagery | 群体稳定、适合观察同类的猴个体 | 恒河猴V01或食蟹猴V04，分别启用后播放一次。犬不提供此项。 |
| Still / motion / sound | 探索感官偏好 | S02静图 → 静音V07 → 有声V07；只有该对照预设的视觉段主动静音。 |

这些是**观察情景和体验候选**，不是情绪诊断或已验证的疗愈处方。软件不会根据一次注视、卧下、吠叫或一个摄像头画面断言动物的情绪。明显回避、警戒或不适时先停止刺激、观察诱因；原始方案中的照护流程仍适用。

按用户最新要求，媒体段之间与播放结束后的自动安静等待均已取消；旧版本保存的 cooldown 也不再阻挡新播放。预设中的音频／视频默认完整播放，收到解码器的文件结束事件后进入下一段，不再以60秒或15分钟总长强制截断。单文件控件默认Full track，也可主动选择限时片段；静图及明确选择的Quiet observation仍按设定时长结束。不会无限循环。停止、退出、媒体错误或程序关闭会取消后续步骤，重新开机不会恢复编排。Quiet observation 是单独主动选择的90秒观察任务，不会自动插入其他编排。

## 音频是否真的在播放

操作员界面显示实际解码状态（Loading / Buffering / Playing）、媒体播放位置和完整时长／主动选择的片段期限。声音条来自 QAudioBufferOutput 提供的解码PCM样本，按最多10Hz更新，不是随机动画。

信号单位为数字音频 **dBFS**，不是现场 **dB SPL**，不测量扬声器或动物耳位的声压；系统静音、音箱断开时，解码信号仍可能存在。`MUTED` 表示播放器主动静音，并非文件没有音轨。V06/V07/V08均已实际解码核验含非静音AAC音轨；前8秒平均电平约−30至−32dBFS。音乐默认显示黑底动态角色，动画是设计好的表现动作，不是动物情绪或实际声压的测量。纯暗屏仍是可主动选择的显示方式；Clean image可以立即隐藏控制条。

USB音箱接入或系统默认输出改变后，每一段开始播放前会重新选择当前系统默认音频设备。普通面板和全屏临时浮层显示 `Selected output` 设备名称；没有可用输出时，有声播放会明确报错。播放过程中不自动迁移设备，避免突然从另一只音箱出声。设备名称表示软件选择的输出，不等于现场已听到声音。

2026-12-06按用户要求，系统默认USB音箱主音量设为100%，通过PulseAudio的device-restore记忆；没有在启动脚本中发现强制80%的设置。系统主音量和播放器数字增益是不同层级。原有5%、10%、20%数字增益范围保持不变；预设默认使用各自记录的10%设置。编排卡片/时间线展示其实际配置，单文件控件不暗中覆盖预设。现场使用前仍需用实际音箱检查输出。

## 后续导航与交互触发接口

当前提供纯Python建议接口，**尚未接入导航到达事件、情绪识别模型或后台自动播放**。可把“到达位置、观察标签、物种、时间与置信度”转换成一个待确认的编排建议：

```python
import time
from welfare_program import WelfareTriggerSuggestions

suggestions = WelfareTriggerSuggestions(time.monotonic)
proposal = suggestions.suggest({
    'event_id': 'visit-001-observation-001',
    'source': 'navigation_arrival',
    'species': 'beagle',
    'observed_context': 'curious',
    'observed_monotonic_s': time.monotonic(),
    'confidence': 0.9,
})
# proposal含program_id、来源、是否需人工复核；不会播放或移动机器人。
```

接口区分观察来源，拒绝过期事件和重复事件；低置信度、警戒或未知情景建议安静观察与人工复核。返回 `auto_play=false`、`requires_operator_action=true`。后续接入应把导航停止/到点、观察证据、个体历史、退出信号与媒体任务的生命周期一并协调；不能把“到达笼位”直接当成动物已经选择接受媒体。

## 数据与实现

- `scripts/welfare_media.py`：整段／限时播放状态、媒体来源校验与本地记录。
- `scripts/welfare_program.py`：有限编排状态机、物种校验、未来触发建议。
- `simulation/config/welfare_programs.json`：8种编排、分段媒体、时长、声音和情景标签；比格犬影音编排仅在Beagle选项下出现。
- `scripts/welfare_media_ui.py`：播放台、Studio媒体全屏、实际音频信号。
- `scripts/welfare_music_ui.py`：音乐专用黑底角色动画，原生QPainter关节化图形；独立约30fps动画计时，不逐帧读取文件。
- `assets/welfare/ui/beagle.png`、`cynomolgus.png`：上版原创静态角色仍保留；本版动态画面由代码绘制，不依赖切换这些静图。
- `simulation/config/welfare_media.json`、`assets/welfare/`：21项原始媒体及2项本地犬用视频，记录来源、许可信息和SHA256。
- `~/.local/state/dengo/welfare/`：会话、编排开始/结束/取消和人工观察记录，不存入代码仓库。

全屏媒体使用现有Studio窗口中的独立页面，返回后保留场景和原有规划状态；不改变真机执行权限。播放时跳过被遮住的3D视图渲染，遥测/任务状态继续维护。视频只解码一次，图像供主窗口/可选第二屏共享，不逐帧写磁盘。日志只记录事件，非高频写入。

完整播放使用真实解码位置与文件结束事件；加载耗时不从媒体时长中扣除。限时片段仍依赖GUI计时，操作系统或整个GUI冻结时不能保证立即停播。连续歌曲的画面与动作时钟不中断；音频仍由单个Qt解码器切换源，不宣称采样级无缝拼接。技术解码验证不等于现场声音校准或动物福利效果验证。

## 已导入的比格犬影音

用户指定的 [Relax My Dog缓解狗狗焦虑的音乐视频](https://www.bilibili.com/video/BV1KT411g7v3/)曾因下载返回HTTP403/567未能导入；2026-12-06用户另行下载两个文件到`dog videos/`，现在已导入本地媒体库。

| ID | 原始文件 | 本地媒体库文件 | 完整时长 |
|---|---|---|---|
| V10 | `dog videos/dog_relax_video1.mp4` | `assets/welfare/media/V10_dog_relax_1.mp4` | 约11分30秒 |
| V11 | `dog videos/dog_relaxvideo2.mp4` | `assets/welfare/media/V11_dog_relax_2.mp4` | 约17分4秒 |

两项均保留原始H.264 1080p/30fps画面和AAC立体声音轨，复制前后SHA256一致，没有转码或裁剪源文件。选择Welfare → Animal: Beagle → **Beagle relaxation videos**，会直接进入Studio媒体全屏，先V10后V11，**两个文件完整播放，总计约28分34秒**，没有quiet interval。不再使用此前的每段一分钟限制。也可在单文件列表中分别选取V10、V11。

两项以`source_archive: null`标记本地导入，原始21项ZIP恢复仍保留大小/哈希校验且不会覆盖新视频。其他主机需要另行复制这两个本地媒体文件，原始ZIP不包含它们。导入记录见`log/welfare_dog_import_20261206/import_manifest.json`。

文件内仅标注Bilibili XCoder，没有来源页面、作者或授权字段；未把先前链接未经核实地指定给某个文件，也未将用户提供的视频视作开放授权媒体。它们是用户选择的体验候选，不代表已验证的焦虑治疗。

## 本机运行

本次是Python界面与配置更新，无需重新编译ROS或重启机器人服务。正常关闭旧窗口后：

```bash
cd ~/svtrobo_4ws
bash scripts/start_digital_twin.sh --simulation-only --scenario dog --windowed --welfare
```

猴房场景将dog改为monkey。`--simulation-only`不会构造真机执行客户端。程序启动与加载编排目录均不自动出声。

现有独立GUI环境使用匹配的 `PySide6-Essentials / Addons / shiboken6 == 6.8.3`；不要装进系统ROS Python。缺少Addons时：

```bash
.venv-whole-robot/bin/python -m pip install --no-deps 'PySide6-Addons==6.8.3'
# 本机venv没有pip时，使用系统pip模块，但目标仍为该venv：
PYTHONPATH=/usr/lib/python3/dist-packages .venv-whole-robot/bin/python -m pip install --no-deps 'PySide6-Addons==6.8.3'
```

参考：[Qt QAudioBufferOutput](https://doc.qt.io/qtforpython-6.8/PySide6/QtMultimedia/QAudioBufferOutput.html)、[QMediaPlayer](https://doc.qt.io/qtforpython-6.8/PySide6/QtMultimedia/QMediaPlayer.html)。
