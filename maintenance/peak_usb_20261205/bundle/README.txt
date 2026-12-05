Dengo USB-CAN 日志洪泛修复包 — 软件准备，尚未启用
目标：Ubuntu 22.04 HWE，正在使用的内核 6.8.0-149-generic，x86_64。

当前状态
用户不在机器人旁。本次仅下载源码、离线编译、测试、打包和只读检查。
没有安装/卸载/加载驱动，没有重启服务/主机，没有设置 CAN 或发送机器人指令。
当前运行的仍是 Ubuntu 原驱动，日志洪泛尚未在运行中的系统中消除。

修复范围
- 使用匹配本机的 linux-hwe-6.8 6.8.0-149.149~22.04.1 源码和本机内核头文件。
- GCC 12.3 工具链只解压到本工程维护目录，没有修改系统编译器/软件包。
- 原版重编译模块的 srcversion 与已安装 Ubuntu 模块完全一致：
  63D6FC7BB14A7436209EBE5；vermagic 亦匹配。
- 回移上游对 peak_usb 接收解码错误输出的修复：取消重复转储，只打印实际
  收到的字节数，为错误输出限频。
- 增加独立的核心日志预算：整个驱动最多每5秒输出2组接收错误摘要/转储。
  摘要包含回调接口名、解码返回值、实际长度；保留标准限频抑制计数。
  回调接口名用于定位适配器上下文，不等于已确认哪个电机/通道的帧异常。
- 没有改 CAN 命令、波特率、ID、解析规则、错误返回路径或 USB 重提交流程。
- 此补丁处理日志洪泛；造成解码失败的具体硬件/固件/协议原因尚未确定。

来源与验证
manifest.json：原驱动/候选驱动校验值、srcversion、vermagic、构建信息。
source_downloads.json：Ubuntu 源码和本地编译器下载来源、大小、SHA256。
peak_usb-log-ratelimit.patch：针对匹配原版源码的完整可审查补丁。
source_baseline/、source_patched/：完整驱动文件，保留上游许可头。
validation/：构建日志、回调行为离线测试、独立代码审查及构建验证。
SHA256SUMS：交付文件校验值。没有把大量原始 CAN/内核转储写入包中。
source.dsc 的签名已做密码学验证；公钥来自 Ubuntu keyserver，本机 Web of
Trust 为 undefined。来源同时由官方 HTTPS、源码 SHA256 和原版 srcversion
匹配交叉核对。该签名验证不应被表述为已建立本机个人信任链。

重新构建（可选，不安装）
   bash build-module.sh
本机可复用维护目录中已解压的 GCC12；独立解压本包后可提供
CC=/absolute/path/to/gcc-12。构建需要匹配版本的内核 headers/Module.symvers。
输出放在新建 rebuild.* 目录，不覆盖已验证的 peak_usb.ko。
调试路径等会影响二进制 SHA256；重新构建的产物需要重新审查/生成 manifest，
不能仅替换本包内的 ko 而沿用旧校验值。

使用方式
1. 现在可以执行的只读检查（不需要 sudo，不会安装或启用）：
   cd ~/svtrobo_4ws/maintenance/peak_usb_20261205/bundle
   bash manage-next-boot.sh check
   python3 audit.py --output before.json

2. 以后进入维护时段：人员在场、机器人停稳，执行器电源断开，主机保留供电。
   先保存任务和 UI 状态，然后准备下次启动使用候选驱动：
   sudo bash manage-next-boot.sh stage

   stage 仅把版本固定的模块放入：
   /lib/modules/6.8.0-149-generic/updates/dengo-logfix/peak_usb.ko
   并运行 depmod。原 Ubuntu 模块文件不会被覆盖。
   如现有 initramfs 包含 peak_usb，脚本同步重建该版本 initramfs。
   脚本不会运行 rmmod、insmod、modprobe、ip link、机器人服务重启或 reboot。
   本机原 initramfs 的只读检查未发现 peak_usb；以 stage 当时的检查为准。

3. 在人员监督、执行器仍断电的条件下，单独进行维护重启。
   重启后先核对 CAN 接口编号和设备路径、加载的 srcversion、日志量、传感器反馈。
   不直接通过运行运动来验证驱动：
   python3 audit.py --output after.json
   cat /sys/module/peak_usb/srcversion
   modinfo -n peak_usb

   加载的 srcversion 应匹配 manifest.json 的 patched_srcversion。
   modinfo -n 只说明磁盘上的选择；真正已加载版本应以 /sys/module 信息核对。
   需要连续观察日志，不把短尾部采样速率当作长期平均值。
   看摘要中的 errno/接口，继续定位解码异常；日志减少不等于设备故障已修复。

回滚
   sudo bash manage-next-boot.sh rollback
   在相同维护条件下另行重启，再核对已加载 srcversion 恢复为原版。

rollback 只删除与本包哈希一致的专用 override，并恢复原 Ubuntu 模块选择。
若发现目标文件被其他版本修改，脚本拒绝删除，保留现场供人工核对。
stage 发生失败时尝试恢复先前的磁盘选择；不会热重载正在运行的驱动。

兼容边界
- 只适用于 manifest 固定的内核版本；更新内核后需要重新构建和审查。
- 候选模块为本地编译的外部、未签名模块。本机检查为 Secure Boot 关闭。
  Secure Boot 打开后应走受信任的签名/密钥流程，不能直接套用本包。
  加载本地模块可能设置内核的外部/未签名 taint 标志。
- 离线构建和测试已经完成，但本包没有宣称经过这台机器的运行时驱动验收。
- 原有 Journal 约500MiB上限及文本日志轮转继续保留，不清空有用诊断。

来源参考
https://lists.openwall.net/linux-kernel/2026/11/26/1054
https://mirrors.ustc.edu.cn/ubuntu/pool/main/l/linux-hwe-6.8/
