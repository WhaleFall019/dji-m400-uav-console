"""Publish M4E PSDK telemetry and expose camera and stereo ROS 2 services."""

from collections.abc import Mapping
import json
import math
import socket

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import SetParametersAtomically
from sensor_msgs.msg import CameraInfo, Image, Imu, NavSatFix, NavSatStatus
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage

from .psdk_client import BridgeError


MAP = "m4e_map"
BODY = "m4e_base_link"
STEREO_FRAMES = ("m4e_stereo_left_optical", "m4e_stereo_right_optical")
IDENTITY = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
MAX_IMAGE_BYTES = 1920 * 1200 * 2


class DataSocket:
    def __init__(self, path):
        self.path = path

    def request(self, command, timeout=0.2):
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                client.settimeout(timeout)
                client.connect(self.path)
                client.sendall(command.encode("ascii") + b"\n")
                with client.makefile("rb") as stream:
                    line = stream.readline(4097)
                    if len(line) > 4096 or not line.endswith(b"\n"):
                        raise BridgeError("PSDK 返回了不完整的数据头。")
                    reply = json.loads(line)
                    if not isinstance(reply, dict) or not isinstance(reply.get("ok"), bool):
                        raise BridgeError("PSDK 返回了无效的数据头。")
                    payload = []
                    if command.startswith("STEREO_PAIR ") and reply["ok"]:
                        frames = reply.get("frames")
                        if not isinstance(frames, list) or len(frames) not in (0, 2):
                            raise BridgeError("PSDK 返回了无效的双目帧数。")
                        if frames and type(reply.get("sequence")) is not int:
                            raise BridgeError("PSDK 返回了无效的双目序号。")
                        for frame in frames:
                            if not isinstance(frame, Mapping):
                                raise BridgeError("PSDK 返回了无效的双目帧头。")
                            width, height, bpp, size = (
                                frame.get(key) for key in ("width", "height", "bpp", "size")
                            )
                            if (not all(type(x) is int for x in (width, height, bpp, size))
                                    or width <= 0 or height <= 0 or bpp not in (8, 16)
                                    or size != width * height * (bpp // 8) or size > MAX_IMAGE_BYTES):
                                raise BridgeError("PSDK 返回了无效的双目帧尺寸。")
                            pixels = stream.read(size)
                            if len(pixels) != size:
                                raise BridgeError("PSDK 返回了不完整的双目图像。")
                            payload.append(pixels)
                    return reply, payload
        except (OSError, ValueError) as error:
            raise BridgeError(f"本机 PSDK 数据接口无应答或回执无效。{error}") from error


def quaternion_product(a, b):
    x, y, z, w = a
    u, v, s, t = b
    return (w*u + x*t + y*s - z*v, w*v - x*s + y*t + z*u,
            w*s + x*v - y*u + z*t, w*t - x*u - y*v - z*s)


def enu_orientation(q):
    norm = math.hypot(*q)
    if not 0.9 <= norm <= 1.1:
        return None
    root = math.sqrt(0.5)
    return quaternion_product(quaternion_product((root, root, 0., 0.), tuple(v / norm for v in q)),
                              (1., 0., 0., 0.))


def ecef(latitude, longitude, altitude):
    radius = 6378137.0
    e2 = 6.69437999014e-3
    normal = radius / math.sqrt(1 - e2 * math.sin(latitude)**2)
    return ((normal + altitude) * math.cos(latitude) * math.cos(longitude),
            (normal + altitude) * math.cos(latitude) * math.sin(longitude),
            (normal * (1 - e2) + altitude) * math.sin(latitude))


def enu(reference, point):
    lat, lon, altitude = reference
    dx, dy, dz = (b - a for a, b in zip(ecef(lat, lon, altitude), ecef(*point)))
    east = -math.sin(lon)*dx + math.cos(lon)*dy
    north = -math.sin(lat)*(math.cos(lon)*dx + math.sin(lon)*dy) + math.cos(lat)*dz
    up = math.cos(lat)*(math.cos(lon)*dx + math.sin(lon)*dy) + math.sin(lat)*dz
    return east, north, up


def set_xyz(target, values):
    target.x, target.y, target.z = values


def set_xyzw(target, values):
    target.x, target.y, target.z, target.w = values


def sample(data, key, count):
    item = data.get(key, {})
    if not isinstance(item, Mapping):
        return None
    values = item.get("v", [])
    stamp = item.get("t", [])
    if (isinstance(values, list) and len(values) == count
            and all(type(x) in (float, int) and math.isfinite(x) for x in values)
            and isinstance(stamp, list) and len(stamp) == 2 and all(type(x) is int for x in stamp)):
        return stamp[1] or stamp[0] * 1000, tuple(float(x) for x in values)
    return None


class PsdkInterfaces:
    def __init__(self, node, path):
        self.node = node
        self.data = DataSocket(path)
        self.io_group = MutuallyExclusiveCallbackGroup()
        self.imu = node.create_publisher(Imu, "/m4e/imu/data_raw", qos_profile_sensor_data)
        self.fix = node.create_publisher(NavSatFix, "/m4e/gnss/fix", qos_profile_sensor_data)
        self.odom = node.create_publisher(Odometry, "/m4e/odometry", qos_profile_sensor_data)
        self.tf = node.create_publisher(TFMessage, "/tf", 10)
        self.tf_static = node.create_publisher(
            TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.images = [node.create_publisher(Image, f"/m4e/stereo/{side}/image_rect", qos_profile_sensor_data)
                       for side in ("left", "right")]
        self.infos = [node.create_publisher(CameraInfo, f"/m4e/stereo/{side}/camera_info", qos_profile_sensor_data)
                      for side in ("left", "right")]
        self.origin = None
        self.received = {}
        self.stereo_enabled = False
        self.stereo_sequence = 0
        self.baseline = None
        self.translation_scale = node.declare_parameter("stereo.translation_scale", 0.001).value
        node.create_timer(0.02, self.telemetry, callback_group=self.io_group)
        node.create_timer(0.05, self.stereo, callback_group=self.io_group)
        for name, service_type, command in (
            ("camera/state", Trigger, "CAMERA_STATE"),
            ("camera/photo", Trigger, "CAMERA_PHOTO"),
            ("camera/video_mode", SetBool, ("CAMERA_MODE_VIDEO", "CAMERA_MODE_PHOTO")),
            ("camera/record", SetBool, ("CAMERA_RECORD_START", "CAMERA_RECORD_STOP")),
            ("stereo/enable", SetBool, ("STEREO_ON", "STEREO_OFF")),
        ):
            node.create_service(
                service_type, f"/m4e/{name}",
                lambda request, response, command=command: self.control(command, request, response),
                callback_group=self.io_group,
            )
        node.create_service(SetParametersAtomically, "/m4e/camera/zoom", self.zoom, callback_group=self.io_group)

    def control(self, command, request, response):
        if isinstance(command, tuple):
            command = command[0] if request.data else command[1]
        try:
            reply, _ = self.data.request(command, timeout=8)
        except BridgeError as error:
            response.message = str(error)
            return response
        response.success = reply["ok"]
        response.message = json.dumps(reply, ensure_ascii=False)
        if response.success and command in ("STEREO_ON", "STEREO_OFF"):
            enabled = command == "STEREO_ON"
            if enabled != self.stereo_enabled:
                self.stereo_sequence = 0
                self.baseline = None
            self.stereo_enabled = enabled
        return response

    def zoom(self, request, response):
        for parameter in request.parameters:
            factor = parameter.value.double_value
            if (len(request.parameters) == 1 and parameter.name == "zoom"
                    and parameter.value.type == ParameterType.PARAMETER_DOUBLE
                    and math.isfinite(factor) and factor >= 1):
                try:
                    reply, _ = self.data.request(f"CAMERA_ZOOM {factor:.9g}", timeout=8)
                except BridgeError as error:
                    response.result.reason = str(error)
                    return response
                response.result.successful = reply["ok"]
                response.result.reason = json.dumps(reply, ensure_ascii=False)
                return response
        response.result.reason = "需要一个名为 zoom 的 double 参数，取值为大于等于 1 的有限数值。"
        return response

    def fresh(self, name, primary, companions, max_skew, min_interval=1):
        if primary is None or any(item is None or abs(item[0] - primary[0]) > max_skew for item in companions):
            return False
        previous = self.received.get(name)
        if previous is not None and 0 <= primary[0] - previous < min_interval:
            return False
        self.received[name] = primary[0]
        return True

    def telemetry(self):
        try:
            data, _ = self.data.request("TELEMETRY")
        except BridgeError:
            return
        stamp = self.node.get_clock().now().to_msg()
        accel = sample(data, "accel_frd", 3)
        gyro = sample(data, "gyro_frd", 3)
        attitude = sample(data, "quaternion_ned_frd", 4)
        vel = sample(data, "velocity_neu", 4)
        fused = sample(data, "fused", 4)
        gps = sample(data, "gps", 3)
        detail = sample(data, "gps_detail", 3)
        if self.fresh("imu", accel, (gyro,), 40000):
            msg = Imu()
            msg.header.stamp, msg.header.frame_id = stamp, BODY
            msg.orientation_covariance[0] = -1.
            set_xyz(msg.linear_acceleration, (accel[1][0], -accel[1][1], -accel[1][2]))
            set_xyz(msg.angular_velocity, (gyro[1][0], -gyro[1][1], -gyro[1][2]))
            self.imu.publish(msg)
        if self.fresh("gps", gps, (detail,), 600000, min_interval=180000):
            msg = NavSatFix()
            msg.header.stamp, msg.header.frame_id = stamp, BODY
            msg.status.service = NavSatStatus.SERVICE_GPS
            lat, lon, _ = gps[1]
            valid = detail[1][0] in (2., 3., 4.) and abs(lat) <= 90 and abs(lon) <= 180
            msg.status.status = NavSatStatus.STATUS_FIX if valid else NavSatStatus.STATUS_NO_FIX
            msg.latitude, msg.longitude = (lat, lon) if valid else (math.nan, math.nan)
            msg.altitude = math.nan
            self.fix.publish(msg)
        if self.fresh("pose", fused, (attitude, vel, detail), 600000, min_interval=90000):
            lat, lon, altitude, sats = fused[1]
            if (sats >= 4 and detail[1][0] in (3., 4.) and vel[1][3] == 1.
                    and abs(lat) <= math.pi / 2 and abs(lon) <= math.pi
                    and abs(attitude[0] - fused[0]) <= 150000 and abs(vel[0] - fused[0]) <= 200000):
                self.pose(stamp, (lat, lon, altitude), attitude[1], vel[1], gyro, fused[0])

    def pose(self, stamp, point, attitude, velocity, gyro, position_time):
        orientation = enu_orientation(attitude)
        if orientation is None:
            return
        if self.origin is None:
            self.origin = point
        position = enu(self.origin, point)
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, MAP, BODY
        set_xyz(msg.pose.pose.position, position)
        set_xyzw(msg.pose.pose.orientation, orientation)
        x, y, z, w = orientation
        inverse = (-x, -y, -z, w)
        n, e, u, _ = velocity
        body_velocity = quaternion_product(quaternion_product(inverse, (e, n, u, 0.)), orientation)
        set_xyz(msg.twist.twist.linear, body_velocity[:3])
        angular = (math.nan,) * 3
        if gyro is not None and abs(gyro[0] - position_time) <= 150000:
            r, p, y = gyro[1]
            angular = (r, -p, -y)
        set_xyz(msg.twist.twist.angular, angular)
        self.odom.publish(msg)
        self.tf.publish(TFMessage(transforms=[transform(stamp, MAP, BODY, position, orientation)]))

    def stereo(self):
        if not self.stereo_enabled:
            return
        try:
            reply, pixels = self.data.request(f"STEREO_PAIR {self.stereo_sequence}")
        except BridgeError:
            return
        if not pixels:
            return
        self.stereo_sequence = reply["sequence"]
        stamp = self.node.get_clock().now().to_msg()
        calibration = self.stereo_calibration(reply)
        for index, frame_id in enumerate(STEREO_FRAMES):
            frame = reply["frames"][index]
            image = Image()
            image.header.stamp, image.header.frame_id = stamp, frame_id
            image.width, image.height = frame["width"], frame["height"]
            image.encoding = "mono8" if frame["bpp"] == 8 else "mono16"
            image.step = image.width * (frame["bpp"] // 8)
            image.data = pixels[index]
            self.images[index].publish(image)
            info = CameraInfo()
            info.header = image.header
            info.width, info.height = image.width, image.height
            if calibration is not None:
                translation, k_left, k_right = calibration
                k = (k_left, k_right)[index]
                tx, ty, tz = translation if index else (0., 0., 0.)
                offset = [row[0]*tx + row[1]*ty + row[2]*tz for row in (k[:3], k[3:6], k[6:])]
                info.distortion_model, info.d = "plumb_bob", [0.] * 5
                info.k, info.r = k, IDENTITY
                info.p = k[:3] + [offset[0]] + k[3:6] + [offset[1]] + k[6:] + [offset[2]]
            self.infos[index].publish(info)
        if calibration is not None and calibration[0] != self.baseline:
            self.baseline = calibration[0]
            offset = tuple(-value for value in self.baseline)
            self.tf_static.publish(TFMessage(transforms=[
                transform(stamp, *STEREO_FRAMES, offset, (0., 0., 0., 1.)),
            ]))

    def stereo_calibration(self, reply):
        left, right, rotation, translation = (
            reply.get(key, []) for key in ("left_k", "right_k", "right_r_left", "right_t_left")
        )
        for values, count in ((left, 9), (right, 9), (rotation, 9), (translation, 3)):
            if len(values) != count or any(v is None or not math.isfinite(v) for v in values):
                return None
        if max(abs(a - b) for a, b in zip(rotation, IDENTITY)) > 0.01:
            return None
        translation = tuple(float(v * self.translation_scale) for v in translation)
        if not 0.01 <= math.hypot(*translation) <= 1.0 or translation[0] >= 0:
            return None
        if any(k[0] <= 0 or k[4] <= 0 or abs(k[8] - 1.) > 0.001 for k in (left, right)):
            return None
        return translation, [float(v) for v in left], [float(v) for v in right]


def transform(stamp, parent, child, position, orientation):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, parent, child
    set_xyz(msg.transform.translation, position)
    set_xyzw(msg.transform.rotation, orientation)
    return msg
