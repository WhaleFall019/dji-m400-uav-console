# DJI M400 妙算部署快照

本仓库当前主分支以 **妙算 192.168.77.2 上实际部署的文件**为来源。采集时间为 2026-12-10 09:28（北京时间）。设备源码在妙算上直接打包、记录哈希，Mac 仅用于传输和上传，没有用 Mac 工作区源码替代设备文件。

| 路径 | 来源与用途 |
|---|---|
| `workspace/m400/app/` | 当前 M400 控制台前后端、任务规划器、语音与 PSDK/ROS 桥接 |
| `workspace/m400/start.sh`、`listen_mic3.py` | 妙算上的启动与麦克风入口 |
| `workspace/m400/ros2_stage1/` | 设备上的 ROS 2 工程源码、脚本和检查文件 |
| `workspace/m4e/app/`、`workspace/m4e-console/app/` | 设备上保留的共享应用与控制台文件；M400 使用其中部分模型和运行库 |
| `native/source/` | 妙算 `.restore-flight-build-20261207/source` 中的原生控制程序源码 |
| `native/runtime/` | `/open_app/m3_widget_gimbal_v2` 的启动脚本、控件与脱敏配置 |
| `provenance/device-files.json` | 每个设备文件的原始路径、哈希、模式、链接目标和脱敏记录 |
| `release/` | 为本次备份生成的附件清单与校验值，不是设备业务源码 |

## 模型和可执行文件

见 [Release v2026.12.10-manifold](https://github.com/WhaleFall019/dji-m400-uav-console/releases/tag/v2026.12.10-manifold)。附件包含妙算的 Qwen 模型、Paraformer 模型、当前 PSDK 可执行文件，以及在妙算生成的源码压缩包。

另保留既有 `M400UavConsole-0.6.3-json.apk` 遥控器备份。它由 Mac 编译，2026-12-09 已在 DJI RC PLUS 2 安装并验证正常任务显示 JSON；它不是从妙算提取的文件。遥控器 Android 源码没有混入本次设备源码快照。

下载附件后，可在同一目录运行 `shasum -a 256 -c SHA256SUMS` 核对完整性。附件的来源、大小和 SHA-256 见 [release/assets.json](release/assets.json)。

## 使用边界

这是部署文件备份，不是可直接刷写的系统镜像。模型与原生可执行文件保存在 Release；原始软链接保持不变，因此模型和被排除的运行库尚未恢复时，部分链接不会解析。Docker 镜像、完整 ROS/CUDA/llama 运行环境、IPC 状态、缓存、录音、飞行日志、保存的任务和历史构建不在本次备份范围内。

两份 `m3_gimbal.cfg` 的应用账号、ID、密钥、许可证和序列号已脱敏，不能直接使用 `<REDACTED>` 连接设备。清单同时记录原文件与发布文件的哈希，其余文件逐个按设备哈希验证。原生源码来自设备上既存的构建目录，本次没有重新编译或执行飞行任务。

此提交替换了此前混入 Mac 工作区文件的主分支内容；旧提交仅保留在 Git 历史中，不应当作这次妙算部署快照。
