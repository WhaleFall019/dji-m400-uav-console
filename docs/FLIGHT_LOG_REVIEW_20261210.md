# 2026-12-10 起飞任务与 FPV 检查

本次只读取日志、状态和代码，没有发送起飞、移动、降落或识别启动指令，没有修改飞行控制参数或部署新程序。妙算 SSH 正常。遥控器调试连接尚未恢复。

## 已确认的时间线（北京时间）

| 用户口令 | 原生自动起飞开始 | 原生报告自动起飞完成 | 后续目标高度动作 | 终止记录 |
| --- | --- | --- | --- | --- |
| 起飞三米 | 14:05:57.432 | 14:06:15.169 | 14:06:15.574 开始 ROS_MOTION，尚未提交起飞步骤完成回执 | 14:06:50 控制台收到 /flight/stop，14:06:51 返回“实机计划已停止”及 HTTP 409 |
| 起飞两米 | 14:11:15.113 | 14:11:32.838 | 14:11:33.017 开始 ROS_MOTION，尚未提交起飞步骤完成回执 | 14:11:49 收到 /emergency-land，14:11:50 返回“实机计划已停止”及 HTTP 409；14:12:16.095 确认降落完成 |

两次都成功取得 PSDK 摇杆控制权、通过自动起飞状态检查；不是飞控拒绝自动起飞。用户确认现场表现为“飞机已悬停，但控制台一直显示执行中”。

14:07–14:09 期间，前移 5 米、前移 10 米、后移 10 米，以及 90/180/45 度转向和左移指令均有实机成功回执。不能把整个控制链路判断为完全中断。

控制台日志使用 UTC，原生日志使用北京时间，已将两者统一到 UTC+8。不要将 06:xx 和 14:xx 误认为两组不同飞行。

## 代码确认的问题与判断边界

1. 起飞任务由“DJI 自动起飞”和“移动到用户指定高度”两个阶段组成，队列仅在两个阶段都完成后推进。当前没有分别在界面说明这两个阶段。
2. `FlightRunner.guard` 和 `FlightPlans.altitude` 使用 POSITION_FUSED.altitude 的差值作为高度；`RosMotion::Run` 也用该字段计算垂直目标误差。PSDK 3.17 头文件定义这是 WGS84 椭球高度，文档给出的 GPS 垂直精度为小于 5 米，不能直接据此承诺 0.25 米到位判定。
3. 所有相对移动，包括纯垂直升高，都同时要求水平误差不超过 0.35 米、垂直误差不超过 0.25 米，并连续满足 6 个 50ms 周期。任一项不满足，目标高度阶段就继续等待。该阈值与数据源组合可靠性不足。
4. 用户此前指定的固定水平 2m/s、垂直 1m/s、无接近减速逻辑仍有效。本次未调整这些参数。不能在缺少轨迹证据时断言实际发生上下振荡；用户明确描述为已经悬停。
5. 自动起飞日志中的“相对高度 0.0m”是确定的显示缺陷：该调用传入 climbToTargetHeight=false，局部 height 变量初始化为 0 后未被查询更新，最后仍输出了它。该值不代表实际离地高度为零。
6. 日志存在 PSDK DDS 字符串解析和短时消息队列超时，但当前证据无法证明它们导致这两次目标高度阶段未完成。精确归因还需要原生动作误差、选用高度、速度和终止原因的连续记录，或飞机/遥控器飞行记录。

建议修正：以有效、带新鲜度的融合相对高度统一目标基准与完成判断；分别反馈自动起飞和到指定高度的进度；记录目标/实际高度、水平/垂直误差及动作结果，超时明确报告原因。不能仅将任务强行标记成功。

## FPV 多方向画面

DJI M400 的 Vision Assist 可以提供前、左、右、后、下视方向。前向采用 FPV；其他方向来自机身视觉传感器。未锁定时可跟随飞行方向自动切换，这是 DJI 手册描述的机制。

当前本地 Android 源码只有一个 TextureView，并绑定 ComponentIndexType.FPV；没有创建多个独立相机窗口，也没有调用 Vision Assist 的关闭或方向锁定接口。PSDK 3.17 的 FPV 摄像头编号为 7、默认源为 0，与当前原生配置一致。

因此，多方向画面符合 Vision Assist 行为，但本次尚未取得遥控器当前截图与 VisionAssistStatus，不能断言现场具体开关状态。人员框和跟踪目前假设前向机身视角；后续应保证显示与识别的视向一致，并对视向变化停止或拒绝跟踪，不能只比较分辨率和宽高比。

官方依据：
- [M400 用户手册，Vision Assist，第52页](https://dl.djicdn.com/downloads/Matrice_400/UM/20251112/Matrice_400_User_Manual_v1.02_en.pdf#page=52)
- [DJI MSDK ICameraStreamManager：enableVisionAssist/setVisionAssistViewDirection](https://developer.dji.com/api-reference-v5/android-api/Components/IMediaDataCenter/ICameraStreamManager.html)
- [DJI PSDK FC Subscription：POSITION_FUSED 定义](https://developer.dji.com/doc/payload-sdk-api-reference/en/module/fc-subscription.html)

## 当前连接与原始证据

Mac Wi-Fi 为 10.166.145.113；妙算通过 en7/192.168.77.2 直接连接，SSH 成功。172.101.7.108 路由走 utun8/198.18.0.1，TCP 建连并未得到 ADB CNXN/AUTH 回复；重连 ADB 和重启本机 ADB 服务均未恢复。用户确认遥控器 IP 未变。应核对 Mac 与遥控器的网络可达性或改用 USB，不能将端口表面可连视为调试连接成功。

本地原始证据：
- `/Users/yuzechen/Documents/ChatGPT/DJI/.tools/flight-current-20261210.log`
- `/Users/yuzechen/Documents/ChatGPT/DJI/.tools/console-latest-flight.log`
- `/Users/yuzechen/Documents/ChatGPT/DJI/.tools/latest-native-telemetry-readonly.txt`

当时采集的原生程序 SHA-256：ace7959f967a13d41405c920dd946d1ae134c1b99ec96ff6adda5914a0bae290。

后续已部署融合高度及分轴完成判定修复，当前状态见 PERSONNEL_VISION.md 和 provenance/current-components.json。
