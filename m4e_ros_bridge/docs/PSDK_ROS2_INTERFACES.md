# M4E PSDK 与 ROS 2 接口表

妙算 3 的 `m3_widget_gimbal` 承载 DJI PSDK 3.17。大疆官方容器 `m4e-console` 内的 ROS 2 Humble 节点 `m4e_psdk_bridge` 通过 Unix socket 访问它。ROS 2 默认在妙算本机发现节点。

## 数据话题

| 功能 | ROS 2 话题 | 消息类型 | 数据来源与坐标系 | 实机验证 |
| --- | --- | --- | --- | --- |
| 前向双目左图 | `/m4e/stereo/left/image_rect` | `sensor_msgs/msg/Image` | PSDK 前向左目，`m4e_stereo_left_optical` | SDK 接受订阅，测试窗口内无 SDK 图像回调 |
| 前向双目右图 | `/m4e/stereo/right/image_rect` | `sensor_msgs/msg/Image` | PSDK 前向右目，`m4e_stereo_right_optical` | SDK 接受订阅，测试窗口内无 SDK 图像回调 |
| 左右目标定 | `/m4e/stereo/left/camera_info`、`/m4e/stereo/right/camera_info` | `sensor_msgs/msg/CameraInfo` | PSDK 内参和双目外参，和对应图像使用同一时间戳 | 已读取实机 SDK 标定，消息随双目帧发布 |
| IMU | `/m4e/imu/data_raw` | `sensor_msgs/msg/Imu` | PSDK 原始加速度和角速度，FRD 转为 FLU，单位 m/s² 和 rad/s | 已收到实机数据 |
| GNSS | `/m4e/gnss/fix` | `sensor_msgs/msg/NavSatFix` | PSDK GPS 坐标和定位状态。经纬度用度表示，高程基准待确认，`altitude` 为 NaN | 已收到实机状态，当前 `NO_FIX` |
| 无人机位姿 | `/m4e/odometry` | `nav_msgs/msg/Odometry` | PSDK 融合位置、姿态、速度。有效定位后建立 ENU 原点，速度换算到 FLU 机体系 | 已发现话题，待有效定位 |
| 动态坐标变换 | `/tf` | `tf2_msgs/msg/TFMessage` | `m4e_map → m4e_base_link`，来自融合位姿 | 待有效定位 |
| 双目静态坐标变换 | `/tf_static` | `tf2_msgs/msg/TFMessage` | 左光学坐标系到右光学坐标系，来自经校验的 PSDK 双目外参 | 随实机双目帧和标定验证 |

图像订阅默认关闭，通过 `/m4e/stereo/enable` 开关前向双目。传感器和位姿话题使用 ROS 2 Sensor Data QoS，`/tf_static` 使用 transient local。消息使用 ROS 2 接收时间，双目只在两帧的采集时间戳或帧索引配对时发布。实机 SDK 返回左到右 X 平移约 `-64.25`，节点按毫米换算为米，可用 `stereo.translation_scale` 调整。机身到左目光学坐标系的变换需由实际安装标定提供。

位姿、坐标变换、双目图像和标定消息已在妙算容器中通过样例数据验证。实机用例还需要有效 GNSS 定位和 PSDK 图像回调。

PSDK 参考资料 [感知数据](https://developer.dji.com/doc/payload-sdk-tutorial/en/advanced-function/perception-data.html) · [感知 API](https://developer.dji.com/doc/payload-sdk-api-reference/en/practice/perception.html) · [飞行数据订阅](https://developer.dji.com/doc/payload-sdk-tutorial/en/function-overview/basic-function/fc-subscription.html)

## 飞行服务

| 功能 | ROS 2 服务 | 服务类型 | PSDK |
| --- | --- | --- | --- |
| 起飞 | `/m4e/takeoff` | `std_srvs/srv/Trigger` | `DjiFlightController_StartTakeoff` |
| 降落 | `/m4e/land` | `std_srvs/srv/Trigger` | `DjiFlightController_StartLanding` |
| 返航 | `/m4e/return_home` | `std_srvs/srv/Trigger` | `DjiFlightController_StartGoHome` |
| 取消返航 | `/m4e/cancel_return_home` | `std_srvs/srv/Trigger` | `DjiFlightController_CancelGoHome` |
| 取消降落 | `/m4e/cancel_landing` | `std_srvs/srv/Trigger` | `DjiFlightController_CancelLanding` |
| 确认降落 | `/m4e/confirm_landing` | `std_srvs/srv/Trigger` | `DjiFlightController_StartConfirmLanding` |
| 强制降落 | `/m4e/force_landing` | `std_srvs/srv/SetBool` | `data: true` 确认，`DjiFlightController_StartForceLanding` |

以上服务已在妙算上发现。起飞、降落、返航返回的是工作队列回执，结果以实时飞控状态为准。取消、确认和强制降落受飞行状态与飞控模式校验，回执保留 SDK 返回码。实机验证了地面状态拒绝降落、返航、取消和确认请求，以及强制降落的显式确认。 [DJI 飞行控制 API](https://developer.dji.com/doc/payload-sdk-api-reference/en/module/flight-controller.html)

项目已有的无桨服务是 `/m4e/bench_motor_pulse`、`/m4e/bench_motor_start` 和 `/m4e/bench_motor_stop`。前两项为 `std_srvs/srv/SetBool`，最后一项为 `std_srvs/srv/Trigger`。

## 飞行动作、状态与能力

| 功能 | ROS 2 接口 | 类型 | 约定 |
| --- | --- | --- | --- |
| 悬停 | `/m4e/hover` | `m4e_interfaces/action/Hover` | `duration_seconds` 为 0.5–30 秒。请求 DJI 稳定模式的零速度 |
| 旋转 | `/m4e/rotate` | `m4e_interfaces/action/Rotate` | `yaw_radians` 是相对当前航向的转角，ROS 左转为正。绝对值 0.035–π 弧度 |
| 相对移动 | `/m4e/relative_move` | `m4e_interfaces/action/RelativeMove` | `forward_m`、`left_m`、`up_m` 是起始 FLU 机体系位移。水平最多 10 米、垂直绝对值最多 3 米、总位移至少 0.5 米 |
| 任务取消 | ROS 2 标准 Action Cancel | 上述三个 Action 的标准取消接口 | 按目标 UUID 取消。降落与返航仍分别使用 `/m4e/cancel_landing`、`/m4e/cancel_return_home` |
| 无人机状态 | `/m4e/uav_state` | `m4e_interfaces/msg/UavState` | 地面／空中状态、DJI 显示模式、定位有效标志、经纬度、椭球高和 ENU 航向 |
| 飞行健康状态 | `/m4e/vehicle_status` | `m4e_interfaces/msg/VehicleStatus` | 桥接连通、飞控与遥测就绪、运动可用性、电量、GNSS、控制权丢失计数及 HMS 数据状态。未知的电量或定位值为 `-1` |
| 安全事件 | `/m4e/safety_event` | `m4e_interfaces/msg/SafetyEvent` | 桥接连通、飞控、遥测、姿态模式变化及 DJI HMS 告警变化，`active` 标记出现或清除 |
| 能力查询 | `/m4e/get_capabilities` | `m4e_interfaces/srv/GetCapabilities` | 列出当前节点提供的服务、Action 和话题，并返回运动可用状态及原因 |

三个 Action 使用同一个飞控任务线程，要求飞行器已经在空中、处于 GPS 或 SDK 控制模式、有有效定位，并在执行时获得 PSDK 控制权。目标取消或状态变化会结束该目标。动作反馈来自 PSDK 桥接，结果保留原因。接口保留现有 DJI 航电设置。 [DJI PSDK 飞行控制](https://developer.dji.com/doc/payload-sdk-tutorial/en/function-overview/advanced-function/flight-control.html)

状态和安全事件的接收时间由 ROS 2 填写。仅当收到近期 DJI HMS 数据时，`hms_current` 才为真。HMS 告警保留原始代码、组件编号和级别。电量从 PSDK 整机电池话题读取，也支持单电池话题。 [DJI HMS 订阅](https://developer.dji.com/doc/payload-sdk-tutorial/en/function-overview/advanced-function/hms-management.html)

已在妙算上验证三个 Action 注册、地面拒绝、状态与电量发布、HMS 告警和能力查询。Action 取消回执已通过隔离测试，悬停、旋转、相对移动的实际飞行效果和空中取消仍待实飞验证。

## 相机与双目服务

| 功能 | ROS 2 服务 | 服务类型 | 请求和验证状态 |
| --- | --- | --- | --- |
| 查询相机 | `/m4e/camera/state` | `std_srvs/srv/Trigger` | 已实测连接状态、类型和模式 |
| 拍照／录像模式 | `/m4e/camera/video_mode` | `std_srvs/srv/SetBool` | `false` 切换为拍照，`true` 切换为录像。服务已发现 |
| 单张拍照 | `/m4e/camera/photo` | `std_srvs/srv/Trigger` | 调用 Camera Manager 的单拍接口。服务已发现 |
| 录像启停 | `/m4e/camera/record` | `std_srvs/srv/SetBool` | `true` 开始，`false` 停止。服务已发现 |
| 光学变焦 | `/m4e/camera/zoom` | `rcl_interfaces/srv/SetParametersAtomically` | 一个名为 `zoom` 的 double 参数。SDK 校验相机支持与倍率。服务已发现 |
| 前向双目订阅 | `/m4e/stereo/enable` | `std_srvs/srv/SetBool` | `true` 开启，`false` 关闭。SDK 已返回启停成功 |

相机命令由 PSDK Camera Manager 执行，具体能力由相机和固件返回。 [DJI PSDK 平台能力清单](https://developer.dji.com/doc/payload-sdk-tutorial/en/development-preparation/development-platform-overview/open-capability-list.html)

## 在妙算上列出接口

```bash
box-exec -i m4e-console -- env \
  M4E_ROS2_PREFIX=/workspace/m4e-console/runtime/ros/humble \
  /app/deployment/ros2-python - <<'PY'
import rclpy
from time import monotonic
from rclpy.action.graph import get_action_names_and_types

rclpy.init(args=[])
node = rclpy.create_node("m4e_interface_list")
try:
    deadline = monotonic() + 2
    while monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    for title, interfaces in (
        ("services", node.get_service_names_and_types()),
        ("topics", node.get_topic_names_and_types()),
        ("actions", get_action_names_and_types(node)),
    ):
        print(title)
        for name, types in sorted(interfaces):
            if name.startswith("/m4e/") or name in ("/tf", "/tf_static"):
                print(name, ", ".join(types))
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```
