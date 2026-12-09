# M400 第一阶段 ROS 2 飞行控制桥接

妙算项目目录为 `~/box/workspace/m400/ros2_stage1`。两个 ament 包分别提供接口定义和 `rclcpp` 桥接节点。包之间的划分参考了 [psdk_ros2 文档](https://umdlife.github.io/psdk_ros2/documentation/ThePSDKWrapper.html)。飞控实现链接 [DJI Payload SDK 3.17.0](https://github.com/dji-sdk/Payload-SDK/releases/tag/3.17.0)，提交 `6325002b19a0f8e5c3a7e71b0dc6250404b70f04`。SDK ARM64 静态库校验和写在 `build.sh`。

| 功能 | ROS 2 接口 | 类型 | 行为 | 编号 |
|---|---|---|---|---|
| 起飞 | `/drone/takeoff` | Action · `m400_control_interfaces/action/FlightTransition` | 发起起飞，持续返回飞行状态，飞控确认离地后报告成功。 | S1-01 |
| 降落 | `/drone/land` | Action · `m400_control_interfaces/action/FlightTransition` | 发起降落并返回状态反馈，飞控确认落地后报告成功。 | S1-02 |
| 申请控制权 | `/drone/obtain_control` | Service · `std_srvs/srv/Trigger` | 向飞控申请摇杆控制权，实际持有状态以控制权话题为准。 | S1-03 |
| 释放控制权 | `/drone/release_control` | Service · `std_srvs/srv/Trigger` | 清除当前运动指令并向飞控释放本节点的控制权。 | S1-04 |
| 查看控制权状态 | `/drone/control_authority` | Topic · `m400_control_interfaces/msg/ControlAuthority` | 发布当前控制权持有方和最近一次控制权变更事件。 | S1-05 |
| 悬停 | `/drone/hover` | Service · `std_srvs/srv/Trigger` | 在已获控制权且飞控确认处于空中时，提交零速度悬停指令。 | S1-06 |
| 设置机体速度 | `/drone/cmd_vel` | Topic · `geometry_msgs/msg/TwistStamped` | 接收机体系前、左、上三个方向的线速度和偏航角速度。 | S1-07 |
| 设置绝对航向 | `/drone/cmd_yaw` | Topic · `m400_control_interfaces/msg/YawSetpoint` | 接收 `map` 坐标系下的目标航向角，以弧度表示。 | S1-08 |
| 查看飞控和指令状态 | `/drone/control_status` | Topic · `m400_control_interfaces/msg/ControlStatus` | 发布连接、遥测、当前指令、控制权、超时原因和 SDK 返回码。 | S1-09 |

## 构建和隔离测试

在具备 ROS 2 Humble、编译工具和 colcon 的 ARM64 Jammy Box 中运行：

```bash
cd /workspace/m400/ros2_stage1
./build.sh
./run.sh sim
```

妙算已保存项目镜像 `m400-stage1:psdk3.17.0-humble`。镜像提供运行和构建环境，项目源码与编译产物由 Box 挂载工作区提供。

默认的 SDK 位于相邻的 `.stage1-build/Payload-SDK-3.17.0`。如从官方仓库单独检出，可以用 `PSDK_ROOT` 指定 3.17.0 路径。默认启动模式为 `disabled`。`sim` 默认使用 ROS domain 94，并明确标记仿真状态。在同一隔离域、已加载项目 overlay 的第二个进程可以运行 `tests/sim_acceptance.py`。

## 指令约定

- 速度话题使用 `base_link` 的 FLU 机体系，线速度单位为 m/s，`angular.z` 单位为 rad/s。SDK 机身速度坐标为 FRU，桥接集中转换符号。
- 航向话题使用 `map` 的 ENU 绝对航向，东为零，逆时针为正，单位为弧度。SDK 航向角控制强制使用地面系，因此该模式下三个线速度分量均为零。
- 两个输入话题使用 best-effort、volatile、depth 1。必须提供近期、单调递增的 ROS 时间戳。发送周期和失效判定分别采用墙上定时器与单调时钟。控制状态以 ROS 接收时间发布，控制权话题为可靠、transient-local。
- 同一节点独占 Joystick 模式写入。当前速度、绝对航向和触发的悬停共用一个状态机，活动模式下拒绝竞争指令。默认控制频率为 20 Hz，指令有效期为 350 ms，水平速度上限为 1.0 m/s，垂直上限为 0.5 m/s。参数见 `src/m400_stage1/config/stage1.yaml`，上限仍需实际场地安全评审。
- 起降 Action 要求先显式获取控制权，并提交确认字段。以连续的新遥测样本确认飞行结果。已发起的起飞没有独立的 3.17.0 取消接口，已发起的降落使用 SDK 的取消接口并等待状态反馈。
- 失去控制权后清除命令和任务。指令超时且飞控状态仍允许时发送稳定模式下的零速度并释放控制权。通信异常、定位异常或人工接管时，继续观察飞控回执，禁止自动重夺控制权。

## 实机边界

实机后端编入同一个 C++ 可执行文件并使用官方 Manifold 3 HAL/OSAL。启动时获取宿主机恢复任务共享的 `psdk-recovery.lock`，检查 PSDK IPC 是否在监听，初始化后核对机型 103。现场部署还需要确认宿主机的旧 PSDK 客户端已退出，并提供 FunctionFS 连接、有效 DJI PSDK 应用注册和实际操作者 RID。经纬度按 SDK 头文件以弧度传入，RID 高程须使用现场已核对的 SDK 字段语义。项目源码和配置仅保存这些字段的环境变量名称。

当前生产 PSDK 仍由妙算宿主机的 `m3_widget_gimbal` 持有。现场应先完成既有客户端与恢复任务的交接，再验证 3.17.0 连接和实机飞行。第一阶段本次验证结果见 [验收记录](ACCEPTANCE.md)。 [DJI 飞行控制文档](https://developer.dji.com/doc/payload-sdk-tutorial/en/function-overview/advanced-function/flight-control.html)
