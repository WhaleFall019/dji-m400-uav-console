# M400 UAV Console

妙算 3 上的 Qwen 自然语言控制台、ROS 2/PSDK 桥接、RC Plus 2 图传应用与模型备份。

主项目仓库是 [Gitee DJI-PSDK](https://gitee.com/seven_2024/DJI-PSDK)。本仓库保存当前 UAV 控制台部署分支及其模型、APK 和机载程序的可追溯快照；主仓库的人员跟踪与编队功能尚未合并到该分支。

## 当前版本

| 组件 | 版本或状态 |
| --- | --- |
| Qwen | Qwen3-1.7B-v9，Q8_0 GGUF，1,834,426,336 字节 |
| 语音识别 | Paraformer INT8 ONNX |
| 遥控器 APK | `0.6.3-json`，versionCode 9 |
| PSDK | 设备日志识别为 `V3.17.0-beta.0-build.2379` |
| 图传 | M400 载荷口 3，可靠 MOP 通道 `8896` |
| 网关 | 妙算 `127.0.0.1:18104` |
| Mic 3 | 双声道 `2ca3:4015`、四声道 `2ca3:4115` |

正常任务和仿真模式均显示 Qwen 任务计划 JSON。规划只保留本次要求的起降动作；“在空中画正方形”不会自动补起飞和降落，缺少边长时保留路径并提示补充距离。

## 目录

| 路径 | 用途 |
| --- | --- |
| `m400/app/console/` | 网关、控制台页面、动作队列、图传 RPC、优先降落 |
| `m400/app/planner/` | Qwen 提示词、结构化计划、参数与起降动作校验 |
| `m400/app/audio/` | Mic 3 USB 采集与 Paraformer 接入 |
| `m400/app/ros_bridge/` | 基础飞行、相对移动和 Assistant 2 仿真接口 |
| `m400/app/psdk/` | 为现有机载工程增加功能的补丁与桥接源码 |
| `m400/native-controller/` | 当前部署的机载控制器源码快照及配置示例 |
| `m400/remote-console/` | RC Plus 2 Android 图传应用源码 |
| `m400/mac/` | Assistant 2 状态桥和 SSH 转发连接脚本 |
| `m400/parking_scene/` | 独立的本地停车场模型演示 |
| `m400/ros2_stage1/` | ROS 2 C++ 接入验证工程 |
| `m4e_ros_bridge/` | 共享音频、原始 M4E 控制台与 ROS 2 基础模块 |
| `models/manifest.json` | Release 文件名、大小和 SHA-256 |
| `docs/UPSTREAM_COMPATIBILITY.md` | Gitee 主仓库的可复用功能与整合冲突 |

运行仍依赖妙算现有 Box 容器、ROS 2 Humble、CUDA、llama.cpp 和 ASR 运行时。系统镜像、开发工具缓存、现场日志和凭证不放入 Git 历史。

## 模型与安装程序

大文件通过 [Releases](https://github.com/WhaleFall019/dji-m400-uav-console/releases) 分发：

- `qwen3-1.7b-v9-q8_0.gguf`：完整的当前 Qwen 模型。
- `paraformer-int8-models-20261209.tar.gz`：ASR ONNX、tokens 与词表。
- `M400UavConsole-0.6.3-json.apk`：可安装的遥控器图传应用。
- `m3_widget_gimbal-aarch64-psdk3.17.0`：当前部署的 ARM64 机载程序。
- `SHA256SUMS`：上述附件的完整性校验值。

已登录 GitHub CLI 后，在仓库根目录运行 `bash scripts/download_release_assets.sh` 下载并校验附件。

## 构建遥控器图传 APK

安装 JDK 17、Gradle 与 Android SDK 35，将 `m400/remote-console/local.properties.example` 复制为 `local.properties` 并填入本项目的 DJI MSDK 应用 Key。

```bash
gradle -p m400/remote-console assembleDebug
```

已有 DJI 本地 Maven 缓存时，可设置 `UAV_DJI_ARTIFACT_CACHE` 指向该 Maven 目录。`build-preview.sh` 用于轻量联调版；正式图传版通过上述 Gradle 项目构建。

## 构建机载程序

在可运行 ARM64 程序的对应构建环境中，明确指定已验证的 DJI PSDK 路径：

```bash
cmake -S m400/native-controller -B m400/native-controller/build -DPSDK_ROOT=/path/to/Payload-SDK-3.17.0
cmake --build m400/native-controller/build --parallel 4
```

`cfg/m3_gimbal.cfg.example` 内的凭证为占位符，使用前需根据设备应用配置填写。此分支与 Gitee R7.3 的安装产物共用机载程序入口，整合前请先阅读兼容性说明。

## 本地检查

```bash
PYTHONPATH=m400/app python3 -m unittest discover -s m400/app/planner -p 'test_*.py'
PYTHONPATH=m400/app python3 -m unittest discover -s m400/app/console -p 'test_*.py'
python3 -m unittest m4e_ros_bridge.audio.test_mic3_usb_capture
```

当前变更已完成 38 项规划与执行传输检查、9 条真实 Qwen 规划回归、Mic 3 四声道采集，以及遥控器正常任务 JSON 显示验证。这些检查不代表两个 PSDK 分支已经完成合并或实飞验证。
