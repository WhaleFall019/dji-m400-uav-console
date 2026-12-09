# Gitee 主仓库兼容性分析

核对日期：2026-12-09。主仓库：[seven_2024/DJI-PSDK](https://gitee.com/seven_2024/DJI-PSDK)，分支 `master`，提交 `68c3c5bc1420da72e130be2eada862f9395894d7`，文档发布版本 R7.3。

本仓库的 `m400/native-controller/` 是妙算当前运行构建的源码快照，机载程序 SHA-256 为 `e7eb9a0ecd71c729bb83e5e7046f6c9026150e7224d09c408550ccb5d49d6a38`。以下为源码、构建脚本及已部署接口的对照，未进行两个分支的合并部署。

## 结论

两边属于同一个 `m3_widget_gimbal` 工程的不同功能分支。可整合为一个机载 PSDK 应用，保留主仓库的视觉/航迹能力，并接入本分支的 Qwen、ROS 2 与 UAV 图传桥。主仓库构建产物直接替换当前程序，会缺失本分支的桥接功能。

主仓库根 README 指定 `dji_route_gimbal_simple_20261203/psdk/` 为原地更新的主源码，`dji_voice_recon_20261204/psdk/` 为完整发布源码兜底。此次核对的核心控制器、MOP、Vehicle 与 CMake 文件在这两个目录中一致。

## 可复用内容

| 模块 | 可以用于当前项目的部分 | 接入条件 |
| --- | --- | --- |
| `VisionService` / `VisionFollowBridge` | 相机取流、检测框、异步加载与人员跟踪 | 保留独立视觉工作线程，将跟踪运动交给统一飞控工作线程 |
| `ReconPreparation` / `VisualFollowMission` | 定向转向、搜索、稳定目标选择和跟踪 | 增加 Qwen 对应动作协议、参数与任务状态回传 |
| `TrackMission` / `TrackStore` / `TrackTrace` | 航迹保存、执行、拍照与返航、过程记录 | 适配当前 JSON/ROS 2 协议和取消逻辑 |
| `ControlHandover` / `GroundTakeoffTracker` | 控制权交接确认、地面起飞基准管理 | 与本分支遥测和停止逻辑统一后验证 |
| MOP 分级发送队列 | 飞行回执优先，高频检测框和 RTK 使用覆盖槽 | 保留各通道独立会话，避免把视觉数据挤入控制回执队列 |
| 部署预检与恢复锁 | 核对运行程序、配置、原启动入口，部署失败恢复旧程序 | 在校验中补入当前 ROS socket、UAV 通道和控制台状态 |

## 已确认的冲突与边界

### 程序替换与接口缺失

两边都使用 `/home/dji/m3_widget_gimbal_v2/build/m3_widget_gimbal`。主仓库安装器 `deploy_helper.install()` 原地替换实际启动的该程序，并沿用原启动入口。

主仓库没有本分支的 `UavStatusMop`、`RosFlightBridge`、`RosMotion`、`RosPsdkData` 和 `SimulatorTakeoff` 等文件。其原始产物不会提供当前控制台所需的 `psdk.sock`、遥测数据 socket 和 `UAV_STATUS/UAV_RPC`。

### SDK 版本选择

当前运行程序识别为 `V3.17.0-beta.0-build.2379`。主仓库 `build_psdk.sh` 接受外部 `PSDK_ROOT`，也会按机器上的目录搜索 3.17/3.18；CMake 的缺省目录写着 3.18，但这不能证明实际构建使用了 3.18。

整合时应锁定同一套 SDK 头文件、ARM64 静态库、平台 HAL/OSAL 和工具链，并记录摘要，不能仅按文件夹名称判断兼容性。

### MOP 协议

主仓库使用通道 `8888`，包含 `TRK`、`VIS`、`MAP` 和 `UPG` 协议；当前 UAV 应用使用 `8896` 上的 `UAV_STATUS/UAV_RPC`，后端访问 `18104` 网关。两个通道号可在一个应用内保留，但协议和客户端不能直接互换。

主仓库 `8888` 发送队列为对象级共享，并明确实施单客户端闸门；不应让两个客户端同时抢占该会话。

### 飞控工作线程与控制权

两边都使用 `FlightController`、`TaskWorker` 和代次令牌。主仓库为航线、编队、跟踪和侦察复用同一飞控线程；本分支新增 `ROS_MOTION`、`SIMULATION_TAKEOFF`、`BASIC_TAKEOFF` 等执行入口。

整合必须合并调度、取消、优先降落和 RC/MSDK 接管处理，避免两个业务线程同时获取控制权、修改摇杆坐标系或发送速度。

### 固定场地与坐标语义

主仓库 R7 的 `FleetReference.h` 包含固定场地参考坐标、33° 航向、5 米间距和固定机号终点；本分支相对移动按任务开始时的机头方向转换到地理坐标系。固定场地编队目标不能直接用作任意地点的 Qwen 相对运动目标。

R7.3 将部分 RTK/场地/高度限制改为日志。它们是主仓库特定业务策略，不应在接入时顺带移除本分支的距离、参数、状态和仿真会话校验。

### Android 与模型运行时

主仓库 Android 部分是 `com.airia.drone...` 现有工程的增量补丁，当前 UAV 应用是 `dev.manifold.uavconsole` WebView 图传控制台。可借鉴协议客户端和任务交互，不能直接覆盖当前 Android 工程。

YOLO/TensorRT 与 Qwen/Paraformer 分工不同，可保持各自模块。主仓库视觉后端通过 `M3_FOLLOW_BACKEND_ABI=1` 动态加载，并按设备环境构建引擎；GPU 内存、依赖和相机/云台占用需在整合后实测。

`MAP` 三维重建默认未启用，需要额外 OpenCV、Eigen、Sophus 和对应编译开关，不能把协议入口视为已经可用的重建功能。

## 兼容性检查结果

- 主仓库发布包 `validate_bundle.py --psdk`：13 个发布源文件完整性检查通过。
- 对当前部署源码运行 `apply_update.py --psdk ... --check`：基线检查拒绝，未写入文件。
- 全部基线守卫中，`TrackMission.cc`、`VisualTrackStore.h` 缺失，`VehicleBase.h`、`WidgetHandler.cc` 与主仓库认可的基线不同。
- 共有模块中有 17 个文件内容不同，涉及 Vehicle、FlightController、MOP、Pipeline、Widget 和配置层。
- 此前运行的跟随程序备份 SHA-256 为 `7c979f656bc56b007d3a1e0c6faa5d3d5a41f146e3434b9a297c6ce5040ad2a9`，包含 `FORMATION_HEIGHT_WARN_ONLY_V1`、`FLEET_FUSED_NAV_V2`、`VOICE_RECON_BEARING_V3` 等 R7.3 功能标记，却不含 `UAV_STATUS` 和 `M4E_ROS_BRIDGE_SOCKET`。今天的控制台断联可由这组桥接功能差异直接解释；这不构成底层 SDK 版本冲突的证据。
- 本次没有运行主仓库安装器，没有将主仓库的控制器写入飞机或替换当前机载程序。

## 建议的整合结构

```mermaid
flowchart LR
  A[Qwen / UAV 控制台] --> B[MOP 8896 / ROS 2 桥]
  C[主仓库遥控应用] --> D[MOP 8888]
  B --> E[统一任务调度与取消]
  D --> E
  V[视觉检测线程] --> E
  E --> F[一个 FlightController / TaskWorker]
  F --> G[一套 DJI PSDK Core]
```

以 Gitee 主线为整合基底，迁入当前控制台桥接文件，逐项合并 17 个共有差异文件。先保留现有协议与基本飞行能力，再接入视觉、航迹和拍照；固定场地编队另设显式配置与任务入口。主仓库测试报告也注明 R7.3 未完成目标机 ARM64 编译或实飞，整合产物应另行验证。
