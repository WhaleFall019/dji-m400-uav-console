# DJI M400 · 妙算实机部署备份

本次快照直接采自 **192.168.77.2 实机**，采集日期为 **2026-12-14**。391 个源码及配置文件逐项核对 SHA-256，保留原始代码软链接；凭据配置的 2 个文件已脱敏。没有使用 Mac 工作区源码替代设备文件，也没有重启服务、重新编译或执行飞行动作。

## 当前实机依据

设备 `build-info.json` 标记为 `0.8.17-uplink-db4d65f24107`，但其中的原生构建记录已经过时：

| 项目 | 实机观测 |
| --- | --- |
| 正在运行的程序 | `/home/dji/m3_widget_gimbal_v2/build/m3_widget_gimbal` |
| 运行程序 SHA-256 | `08949460e754f049ce6ad34d9b4056c14a932d371d284aaf9c558a7a159eb920` |
| 与运行程序一致的构建目录 | `/home/dji/box/workspace/m400/.psdk-clean-20261214` |
| 原清单声明的二进制 | `db4d65f2410747dd2bc563348a179d56ae206b86a26bb6c42f869ed1008bfd12` |
| 原清单声明的源码目录 | `.uplink-20261214/source` |

**备份采用实际运行程序及其匹配的 psdk-clean 构建源码。** 设备上的原始 `build-info.json` 保持原样保存，差异记录在 [当前文件来源清单](provenance/current-deployment-files.json)，没有为让版本号一致而改写实机记录。

## 文件范围

| 路径 | 来源 |
| --- | --- |
| `workspace/m400/app/` | 实机控制台、Qwen 提示词与规划约束、语音、技能、ROS/PSDK 桥接、日志工具及配套测试源码 |
| `workspace/m400/start.sh`、`query_logs.sh`、`listen_mic3.py`、`ros2_stage1/` | 实机启动、日志查询和 ROS 工程 |
| `native/source/` | 实机 psdk-clean 构建源码及其第三方头文件 |
| `native/runtime/`、`native/patches/` | 实机启动、控件、脱敏配置，以及 psdk-clean 原始补丁 |
| `workspace/m4e*/app/` | 实机保留的共享应用与 ASR 依赖分发包 |
| `provenance/current-deployment-files.json` | 本次采集的设备路径、解析路径、原始与发布哈希、软链接、脱敏及排除记录 |
| `release/*20261214*` | 本次生成的附件和模型引用清单 |

历史 `clients/`、`docs/` 和旧版 `provenance/` 保留在仓库中，**没有重新从遥控器或 Mac 采集，不代表本次实机快照或当前遥控器安装状态**。本次不新增遥控器 APK 备份。

## 下载和恢复

本次 [Release v2026.12.14-manifold](https://github.com/WhaleFall019/dji-m400-uav-console/releases/tag/v2026.12.14-manifold) 保存实机源码压缩包、实际运行的原生程序、来源清单和 SHA-256 校验值。下载附件后运行：

```sh
shasum -a 256 -c SHA256SUMS-20261214
```

Qwen 和 Paraformer 权重与既有备份逐项匹配，继续引用 [v2026.12.10-manifold 模型附件](https://github.com/WhaleFall019/dji-m400-uav-console/releases/tag/v2026.12.10-manifold)，没有重复上传。当前设备模型文件的完整哈希和对应下载链接见 [模型清单](release/models-20261214.json)。提示词、JSON Schema、动作过滤和语音别名属于程序文件，已按实机当前内容采集。

这是代码与部署文件备份，不是系统镜像。完整容器、ROS/CUDA/llama 环境、IPC 状态、缓存、录音、飞行日志、保存任务和私钥不在本次备份中。恢复时需要安装 PSDK 3.17.0 及运行依赖，并自行填写脱敏的账号配置；不要直接用 `<REDACTED>` 连接设备。

本次只做采集和完整性核验，不对飞行修复效果作新的验证结论。
