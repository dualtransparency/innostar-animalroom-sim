# Thermal mirror：动物照镜子互动

2026-12-06。入口：Studio → Welfare → **Mirror interaction**。

## 操作

1. Input选择`Live thermal camera`。相机未连接时，可主动选择`Demo · synthetic silhouette`测试流程；Demo始终是合成数据，不是实时相机。
2. Detection选择`Human face · test model`测试人脸，或`Warm regions · any subject`跟随温暖区域。
3. Interaction选择`Thermal spotlight`局部热色、`Gentle trail`轻微拖尾、`Floating treats`漂浮食物图标、`Soft halo`柔光或`Mirror only`纯镜面。默认使用局部热色；游戏运行时也可切换，不重新播放开场、不重新启动检测进程。
4. 点击`Start mirror game`：在Studio全屏显示圆形金属镜框和镜面，保持5秒，然后以约1.5秒渐变到灰度图。图像按中心等比例放大并裁成圆形，不拉伸；竖幅热像上下和圆形边缘外的部分会裁掉。
5. 轻触全屏可唤出临时控制。`Try mirror effect`可手动预览效果，不依赖识别成功；`Stop media`停止，Esc返回，空格停止。

小游戏与已有音乐／视频互斥。退出时停止动画、读帧计时器和检测子进程；之后可以继续正常播放媒体。启动Studio不会自动开始游戏。游戏没有声音、机器人运动请求或自主导航接口。

## 图像与识别

镜面使用现有Tiny-1C采集服务发布的原始温度矩阵生成灰度，不把伪彩JPEG转灰度。读取`/run/svtrobo-telemetry/thermal.json`及其校验过的NPY矩阵；沿用当前相机安装的顺时针90度方向，再水平翻转形成镜像。相机由现有采集服务独占，小游戏不再次打开USB或摄像头。

检测框只在内部定位效果，不在镜面上绘制。`Thermal spotlight`在灰度背景的检测区域加入柔边热色层；色彩来自同一实时热像的显示映射，不是额外测温数据，也不表示温度校准通过。`Gentle trail`跟随检测位置留下逐渐消失的光点，`Soft halo`显示柔和光晕；`Floating treats`使用鸡腿、牛排、胡萝卜和香蕉的矢量小图标作装饰互动，不代表识别到了真实食物、动物偏好或喂食建议。无有效检测时不会将背景伪称为动物，操作员仍可使用`Try mirror effect`预览。

读取检查启动ID、原始采集时间、文件路径、矩阵格式、摘要和双缓冲一致性。旧帧不续期，约0.6秒失去新数据便不再标记为实时，淡回镜面，并清除操作员缩略图。摄像头恢复后新帧可再次渐变进入，不必重新启动游戏。

人脸测试采用[OpenCV Zoo YuNet](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet)的`2023mar`版本，模型约233KB，适配独立环境中的OpenCV4.10。模型、固定提交、SHA256及MIT许可证保存在`external/welfare_mirror/`。这是人脸候选框检测，不识别个人身份。模型原本用于可见光人脸，当前热红外准确率没有完成现场验证。

无可靠人脸时，可回退到明亮热区的连通区域；界面明确标记`warm_region`。这种区域可能是人、动物、暖设备或背景，**不能据此认定动物种类、动物脸、情绪或健康状态**。本阶段不提供猴类专用分类或像素级分割，后续可用真实热像样本替换检测器，镜子交互流程不依赖该替换。

## 性能与运行边界

- 图像读取最高10Hz；没有相机时降至2Hz；相同帧复用内存，不逐帧重复加载矩阵。
- 检测在独立Python子进程，OpenCV单线程，最多2Hz，最多一个未完成请求，不堆积任务。
- 检测超过1.5秒则清理该子进程并退避重试；镜面显示继续工作。停止小游戏只终止它自己的检测进程。
- 镜面渐变／效果约30fps，渲染不打开文件或模型，不通过云端发送图像。
- 圆形镜框和玻璃底图按窗口尺寸缓存；局部热色只在传感器原始分辨率合成，食物图标缓存矢量路径。在本机1850×1016离屏渲染检查中，各模式中位绘制耗时约6–9ms，实际显示帧率仍取决于系统负载。
- 不自动录制摄像头数据；仅记录游戏开始／停止及选择项。
- 本机小图离线推理约11ms；这不是满载系统性能保证，也不是热像识别准确率结果。

## 部署与验证

独立检测环境：`~/.local/share/dengo/mirror-tools/`。不会修改系统ROS Python或Studio GUI环境。本机已完成安装；其他主机运行：

```bash
cd ~/svtrobo_4ws
bash scripts/setup_welfare_mirror.sh
bash scripts/start_digital_twin.sh --simulation-only --windowed --welfare
```

若现有代理不可用，可对安装子进程显式使用`MIRROR_SETUP_DIRECT=1`，不更改系统代理。模型固定版本与哈希校验失败时不会覆盖现有文件。运行游戏期间不联网下载模型。

验证包括原始矩阵解析、方向、缓存和失效、5秒镜面及渐变、缺设备、检测协议边界、真实YuNet加载、停止回收子进程、普通媒体回归和Dashboard集成。证据在`log/welfare_mirror_20261206/`。截图和流程检测使用明确标记的合成示例。Tiny-1C随后已恢复连接，真实灰度读帧40次均有效，采集服务约25帧/秒；当时检测结果为热区域回退，不构成真人热像人脸识别准确率验证。

## 本次异常关机检查

上次journal最后记录17:58:52，wtmp记录会话异常结束，没有正常关机序列。已有`ReadKMsg=no`日志隔离配置下，另检查了rsyslog内核日志，也未找到可确认的关机原因；不能因此排除未落盘的故障。当前曾读到CPU85–87°C，但这不足以证明此次由过热导致。

没有改驱动、CAN、采集服务、系统日志配置或电源设置。只读报告：`log/welfare_mirror_20261206/shutdown_readonly.txt`。最初检查时Tiny-1C与ZED均未USB枚举；Tiny-1C随后恢复连接，用户已看到真实镜面画面。关机原因仍未确定。
