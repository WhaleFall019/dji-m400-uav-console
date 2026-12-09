# 妙算 3 语音与模型服务

部署使用大疆官方 `box-*` 管理的 `m4e-console` 容器。基础环境是 ARM64 Ubuntu 22.04，模型推理使用 CUDA 11.4、llama.cpp 和 Qwen3-1.7B v9。容器还运行 Paraformer INT8、DJI Mic 3 采集、网页和 ROS 2 Humble。

## 启动和打开网页

在 Mac 上建立 SSH 转发并登录妙算。

```bash
ssh -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:18092:127.0.0.1:18092 \
  dji@192.168.77.2
```

在同一 SSH 会话中运行。

```bash
"$HOME/box/workspace/m4e-console/app/deployment/start-box.sh"
box-ps
box-logs --tail 40 m4e-console
```

保持 SSH 会话打开，访问 [无人机任务控制台](http://127.0.0.1:18092/m4e)。打开页面会提交 PSDK 恢复请求。妙算每分钟处理一次请求。执行进程已退出时，妙算会清理已失效的接口文件、启动执行进程并创建新接口。执行进程仍在运行时，可自行重建丢失的接口文件，页面会自动更新接入状态。

正常任务和无桨启停测试共用 Paraformer 原文、Qwen 意图 JSON 和无桨执行队列。

## 在终端运行 Paraformer

先结束网页录音，释放 DJI Mic 3。然后在 Mac 终端运行以下命令，看到「正在录音」后说话。该命令只调用 Paraformer 转写接口。

```bash
ssh -t dji@192.168.77.2 \
  'box-exec -it m4e-console -- python3 /app/audio/paraformer_cli.py --seconds 5'
```

## 实时查看语音和模型结果

在 Mac 的另一个终端执行以下命令。

```bash
ssh -t dji@192.168.77.2 \
  'box-logs --tail 0 -f m4e-console 2>&1 | grep --line-buffered -E "PARAFORMER_ASR|QWEN_INTENT"'
```

`PARAFORMER_ASR` 中的 `raw_text` 是原始转写，`audio_ms` 是音频长度，`rms_dbfs` 和 `peak_dbfs` 是识别输入的平均和峰值电平。`QWEN_INTENT` 中的 `input_text` 和 `raw_output` 分别是模型实际收到的文字和输出。日志保存在容器日志中。

在无桨模式下说「起飞一秒后降落」会将 1000 毫秒测试加入待执行列表。录音与动作执行独立运行。点击「强制关闭无桨电机」会停止无桨监听、清空待执行列表，并优先发出停机请求。

## 检查状态

在 Mac 上打开 [服务健康状态](http://127.0.0.1:18092/health)。`asr` 和 `model` 都应显示 `ready`。容器日志中的 `offloaded 29/29 layers to GPU` 表示模型已完整加载到 Orin GPU。

在妙算上检查 ROS 2 服务发现。

```bash
box-exec m4e-console -- env \
  M4E_ROS2_PREFIX=/workspace/m4e-console/runtime/ros/humble \
  /app/deployment/ros2-python -m ros_bridge.json_to_ros2 --status
```

模型、应用和 ROS 2 文件保存在妙算的 `~/box/workspace/m4e-console`，容器中对应 `/workspace/m4e-console`。启动脚本按 Mic 3 的 USB 标识查找当前设备节点，通过大疆官方 `--device` 选项透传。网页使用单声道 float32 USB 采集流。

妙算开机由 `m3_service.sh` 启动 `m3_widget_gimbal`。Pilot 控件、遥控器的 MOP 和容器中的 ROS 2 使用同一个 PSDK 进程。ROS 2 通过 `~/box/workspace/m4e-console/state/control-ipc/` 下的 `psdk.sock` 提交飞行请求，通过 `psdk.sock.data` 收发遥测、双目和相机数据。详见 [PSDK 的 ROS 2 接口表](m4e_ros_bridge/docs/PSDK_ROS2_INTERFACES.md)。

通过 [实机链路状态](http://127.0.0.1:18092/api/m4e/status) 检查接入结果。成功时 `ready` 显示 `true`，`flight_state` 显示当前飞控状态。

在妙算上执行 `box-stop m4e-console` 停止服务。
