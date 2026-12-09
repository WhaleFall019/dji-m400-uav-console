# 妙算 3 的 M4E 控制台与 ROS 2 桥接

`ros_bridge/json_to_ros2.py` 从标准输入读取 `{"action":"takeoff"}` 或 `{"action":"land"}`，调用相应的 ROS 2 服务。`ros_bridge/ros2_bridge.py` 接收请求，通过妙算本机 Unix 套接字交给 DJI PSDK 控制程序。

| 目录 | 内容 |
| --- | --- |
| `audio/` | Mic 3 采集、Paraformer 转写、词表及转写命令行 |
| `console/` | 任务网页、HTTP 网关、执行确认与无桨队列 |
| `planner/` | 模型预演提示和结果校验 |
| `ros_bridge/` | ROS 2 节点、JSON 命令行和 PSDK socket 客户端 |
| `interfaces/` | `m4e_interfaces` 的 ROS 2 消息、服务和 Action 定义 |
| `psdk/` | 原生 C++ 桥接和源码补丁脚本 |
| `deployment/` | 大疆容器启动、Mic 3 自动绑定和 PSDK 恢复 |
| `docs/` | [完整 ROS 2 接口表](docs/PSDK_ROS2_INTERFACES.md) |

| ROS2 服务 | 类型 | PSDK 控制器接收的动作 |
| --- | --- | --- |
| `/m4e/takeoff` | `std_srvs/srv/Trigger` | 起飞 |
| `/m4e/land` | `std_srvs/srv/Trigger` | 降落 |
| `/m4e/bench_motor_pulse` | `std_srvs/srv/SetBool` | 地面电机启停，固定目标 1000 毫秒 |
| `/m4e/bench_motor_start` | `std_srvs/srv/SetBool` | 启动地面电机并等待停止 |
| `/m4e/bench_motor_stop` | `std_srvs/srv/Trigger` | 结束正在运行的语音无桨测试 |

回执 `success=true` 表示动作进入工作队列。飞控遥测用于确认动作结果。

## 容器与检查

使用大疆官方 `box-*` 管理的 ARM64 Ubuntu 22.04 容器。宿主机运行 `deployment/start-box.sh`，容器入口 `deployment/launch-box.sh` 启动 ROS 2 Humble 接收节点、模型推理和网页。程序默认只在本机进行 DDS 发现。网关使用 `/app/deployment/ros2-python` 运行 `ros_bridge.json_to_ros2`。

在容器内用 `/app/deployment/ros2-python -m ros_bridge.json_to_ros2 --status` 检查控制服务。用 `/app/deployment/ros2-python -m ros_bridge.ros2_bridge --status --socket /app/control-ipc/psdk.sock` 读取 PSDK 执行端状态。通过 `box-exec` 单独进入容器时，先设置 `M4E_ROS2_PREFIX=/workspace/m4e-console/runtime/ros/humble`。

## 编译 PSDK 接入端

对目标设备现有 `m3_widget_gimbal` 源码的副本应用补丁，`PSDK_ROOT` 指向目标设备使用的 Payload SDK 目录。

```bash
python3 psdk/apply_native.py --shared "$PROJECT_COPY"
cmake -S "$PROJECT_COPY" -B "$BUILD_DIR" -DPSDK_ROOT="$PSDK_ROOT"
cmake --build "$BUILD_DIR" --parallel 4
```

`interfaces/` 是独立的 ament CMake 包。用 ARM64 Ubuntu 22.04 的 ROS 2 Humble 环境编译，安装到 ROS 2 Humble 前缀。使用当前妙算运行时构建时，可把该前缀传给 CMake 的 `CMAKE_PREFIX_PATH` 与 `CMAKE_INSTALL_PREFIX`。构建依赖包括 C/C++ 工具链、Python 3.10 开发头文件、NumPy、empy、lark、setuptools、catkin_pkg 和 ROS 2 的 rosidl 生成器。

编译后的程序由妙算原有的 `m3_service.sh` 启动，沿用 Pilot 控件、MOP 和现有 PSDK 配置。启动脚本把 `M4E_ROS_BRIDGE_SOCKET` 指向 `~/box/workspace/m4e-console/state/control-ipc/psdk.sock`，并用 `M4E_ROS_BRIDGE_ALLOW_ROOT=1` 允许大疆容器中的网关和 ROS 2 访问这个本机 socket。通过 `M4E_ROS_BRIDGE_READ_ONLY=1` 可以只查询状态。

## 网页

控制台通过同源的 `POST /api/m4e/microphone` 读取妙算上 DJI Mic 3 的录音流，支持双声道 USB `2ca3:4015` 和四声道 USB `2ca3:4115`。大疆容器工具将接收器的 USB 节点透传进容器，`mic3_usb_capture.py` 按声道数读取 48 kHz、24 位音频，混合为单声道 float32 供识别使用。命令行的 `--channel 1` 至 `--channel 4` 可选择独立输入，双声道模式保留 `left`、`right` 和 `mix` 选项。

妙算的 `/m4e` 真实执行模式预览起飞或降落的单步 JSON。确认后才提交 ROS2 请求。无桨语音模式启动前要求飞控提供新鲜的地面遥测，并确认电机已停止。

可通过 `/#bench` 直接进入无桨模式。点「开始录音」即确认全部螺旋桨已拆除、机身已固定。停顿时网页自动截取语音片段。Paraformer 将原话转写后，1.7B 模型判断意图。明确的起飞、降落和「起飞一秒后降落」分别映射为地面电机开始、停止和固定 1000 毫秒启停。网页同时显示原始转写、模型输入和模型 JSON。

待机时说「前往飞机头部」等其他指令，网页会展示 1.7B 模型生成的语音预演。长语音每段最多 30 秒，仍送 Paraformer 并展示转写和预演。点击「停止监听」时，剩余录音进入同一预演流程。

语音无桨测试从电机启动请求发出起计时，8 秒后由妙算上的 PSDK 控制器发出停机请求。「降落」可以提前停止。「停止监听」用于关闭麦克风，妙算上的停机计时仍有效。原有固定脉冲服务仍使用 1000 毫秒计时。SDK 回执和飞控遥测存在延迟，网页用遥测区分入队和已停机。

无桨动作由妙算上的队列串行下发。录音和转写持续运行，新动作进入待执行列表。普通停止指令会优先交给当前无桨动作。「强制关闭无桨电机」结束无桨监听并清空待执行动作，再请求当前地面电机停止。

如果 PSDK 在申请飞控控制权时返回 `0x1C00000006`，控制台会提示检查遥控器连接和 N（普通）档。此时程序在发送电机启动请求前结束。

部署时保留 `audio/`、`console/`、`planner/`、`ros_bridge/`、`deployment/` 的相对路径，使这些目录都位于 `/app` 下。模型与运行时资源由妙算现有容器提供。早期部署文件位于 `deployment/legacy/`。
