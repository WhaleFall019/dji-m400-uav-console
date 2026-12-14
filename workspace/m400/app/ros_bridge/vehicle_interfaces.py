"""Typed M4E actions, vehicle telemetry and safety events."""

import math
from threading import Lock
from time import monotonic, sleep

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile

from m4e_interfaces.action import Hover, RelativeMove, Rotate
from m4e_interfaces.msg import SafetyEvent, UavState, VehicleStatus
from m4e_interfaces.srv import GetCapabilities

from .psdk_client import BridgeError
from .ros2_psdk_interfaces import DataSocket, MAP, sample
from diagnostics.trace import event


def _motion_args(kind, request):
    if kind == "hover":
        return request.duration_seconds, 0.0, 0.0
    if kind == "rotate":
        return request.yaw_radians, 0.0, 0.0
    return request.forward_m, request.left_m, request.up_m


class VehicleInterfaces:
    def __init__(self, node, controller):
        self.node = node
        self.controller = controller
        self.data = DataSocket(controller.path + ".data")
        self.actions_group = ReentrantCallbackGroup()
        self.telemetry_group = MutuallyExclusiveCallbackGroup()
        self.action_lock = Lock()
        self.goal_reserved = False
        self.actions = {}
        self.health_events = set()
        self.hms_events = {}
        self.state = node.create_publisher(UavState, "/m4e/uav_state", 10)
        self.health = node.create_publisher(VehicleStatus, "/m4e/vehicle_status", 10)
        self.safety = node.create_publisher(
            SafetyEvent, "/m4e/safety_event",
            QoSProfile(depth=32, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        node.create_service(GetCapabilities, "/m4e/get_capabilities", self.capabilities,
                            callback_group=self.telemetry_group)
        node.create_timer(0.5, self.publish_state, callback_group=self.telemetry_group)
        for kind, name, action in (
            ("hover", "/m4e/hover", Hover),
            ("rotate", "/m4e/rotate", Rotate),
            ("move", "/m4e/relative_move", RelativeMove),
        ):
            self.actions[name] = ActionServer(
                node, action, name,
                lambda goal, kind=kind, action=action: self.execute(goal, kind, action),
                goal_callback=lambda request, kind=kind: self.accept(request, kind),
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=self.actions_group,
            )

    def close(self):
        for server in self.actions.values():
            server.destroy()

    def read_state(self):
        try:
            state = self.controller.vehicle_state()
        except BridgeError:
            return {"motion_reason": "bridge_unavailable"}
        if "motion_available" not in state:
            return {"motion_reason": "native_interface_unavailable"}
        state["bridge_connected"] = True
        return state

    def accept(self, request, kind):
        values = _motion_args(kind, request)
        if not all(math.isfinite(value) for value in values):
            return GoalResponse.REJECT
        if not self.read_state().get("motion_available"):
            return GoalResponse.REJECT
        with self.action_lock:
            if self.goal_reserved:
                return GoalResponse.REJECT
            self.goal_reserved = True
        return GoalResponse.ACCEPT

    def execute(self, goal, kind, action):
        goal_id = bytes(goal.goal_id.uuid).hex()
        event('ros.server.execute', trace_id=goal_id, native_goal_id=goal_id, kind=kind)
        try:
            if goal.is_cancel_requested:
                goal.canceled()
                return action.Result(success=False, reason="client_cancel")
            event('native.submit', trace_id=goal_id, native_goal_id=goal_id)
            reply = self.controller.start_motion(goal_id, kind, _motion_args(kind, goal.request))
            event('native.ack', trace_id=goal_id, native_goal_id=goal_id, accepted=reply.get('accepted'))
            if not reply.get("accepted"):
                goal.abort()
                return action.Result(success=False, reason=reply.get("reason", "native_rejected"))
            cancel_sent = False
            deadline = monotonic() + (167 if reply.get('waypoint_count')==4 else 47)
            seen_running = False
            seen_timing=set()
            while rclpy.ok() and monotonic() < deadline:
                if goal.is_cancel_requested and not cancel_sent:
                    self.controller.cancel_motion(goal_id)
                    cancel_sent = True
                reply = self.controller.motion_status(goal_id)
                for field,stage in [('queued_mono_ns','native.queued'),('worker_mono_ns','native.worker'),
                                    ('authority_mono_ns','native.authority'),('first_command_mono_ns','native.first_command'),
                                    ('first_motion_mono_ns','native.first_motion')]:
                    stamp=reply.get(field)
                    if type(stamp) is int and stamp>0 and field not in seen_timing:
                        seen_timing.add(field)
                        event(stage,trace_id=goal_id,native_goal_id=goal_id,at_ns=stamp,
                              observation_criterion='yaw_rate_3dps_or_axis_speed_0.2mps',confirmation_ms=150,
                              motion_observation_available=reply.get('motion_observation_available'))
                phase = reply.get("phase")
                if phase == 'running' and not seen_running:
                    seen_running = True
                    event('native.running', trace_id=goal_id, native_goal_id=goal_id)
                reason = reply.get("reason", "invalid_native_reply")
                if phase not in ("queued", "running"):
                    event('native.result', trace_id=goal_id, native_goal_id=goal_id, phase=phase, reason=reason)
                    if phase == "succeeded":
                        goal.succeed()
                    elif phase == "canceled" and goal.is_cancel_requested:
                        goal.canceled()
                    else:
                        goal.abort()
                    return action.Result(success=phase == "succeeded", reason=reason)
                feedback=reason
                if reply.get('waypoint_count'):
                    feedback='waypoint:'+str(reply.get('waypoint_index',0))
                goal.publish_feedback(action.Feedback(phase=feedback))
                sleep(0.12)
            reason = "action_timeout"
        except BridgeError:
            reason = "motion_status_unavailable"
        finally:
            if goal.is_active:
                try:
                    self.controller.cancel_motion(goal_id)
                except BridgeError:
                    pass
            with self.action_lock:
                self.goal_reserved = False
        goal.abort()
        return action.Result(success=False, reason=reason)

    def capabilities(self, _, response):
        native = self.read_state()
        response.sdk_ready = native.get("sdk_ready", False)
        response.motion_available = native.get("motion_available", False)
        response.motion_reason = native["motion_reason"]
        own_services = self.node.get_service_names_and_types_by_node(
            self.node.get_name(), self.node.get_namespace(),
        )
        response.services = sorted(name for name, _ in own_services if name.startswith("/m4e/"))
        response.actions = sorted(self.actions)
        own_topics = self.node.get_publisher_names_and_types_by_node(
            self.node.get_name(), self.node.get_namespace(),
        )
        response.topics = sorted(name for name, _ in own_topics if name.startswith("/m4e/") or name in ("/tf", "/tf_static"))
        return response

    def publish_state(self):
        native = self.read_state()
        telemetry, hms = {}, {}
        if native.get("bridge_connected"):
            try:
                telemetry, _ = self.data.request("TELEMETRY")
                hms, _ = self.data.request("HMS")
            except BridgeError:
                pass
        stamp = self.node.get_clock().now().to_msg()
        fused = sample(telemetry, "fused", 4)
        gps = sample(telemetry, "gps_detail", 3)
        battery = sample(telemetry, "battery", 1)
        fix = int(gps[1][0]) if gps and 0 <= gps[1][0] <= 5 else -1
        sats = int(fused[1][3]) if fused and 0 <= fused[1][3] <= 32767 else -1
        charge = int(battery[1][0]) if battery and 0 <= battery[1][0] <= 100 else -1
        nan = math.nan
        state = UavState()
        state.header.stamp, state.header.frame_id = stamp, MAP
        state.flight_state = native.get("flight_state", "unknown")
        state.display_mode = native.get("display_mode", -1)
        state.position_valid = (native.get("telemetry_ready", False) and fix in (3, 4)
                                and fused is not None and sats >= 4)
        state.latitude_deg = math.degrees(fused[1][0]) if state.position_valid else nan
        state.longitude_deg = math.degrees(fused[1][1]) if state.position_valid else nan
        state.ellipsoid_altitude_m = fused[1][2] if state.position_valid else nan
        state.yaw_radians = math.remainder(math.radians(90 - native["yaw_deg"]), math.tau) if "yaw_deg" in native else nan
        self.state.publish(state)
        health = VehicleStatus(
            bridge_connected=native.get("bridge_connected", False), sdk_ready=native.get("sdk_ready", False),
            telemetry_ready=native.get("telemetry_ready", False), read_only=native.get("read_only", False),
            motion_available=native.get("motion_available", False), motion_reason=native["motion_reason"],
            hms_current=hms.get("current", False), gnss_fix_type=fix, satellites=sats, battery_percent=charge,
            control_loss_count=native.get("control_loss_count", 0), bench_state=native.get("bench_state", "unknown"),
        )
        health.header.stamp = stamp
        self.health.publish(health)
        self.publish_safety(stamp, health, state.display_mode, hms)

    def emit(self, stamp, source, code, component, level, active):
        event = SafetyEvent(source=source, code=code, component_index=component, level=level, active=active)
        event.header.stamp = stamp
        self.safety.publish(event)

    def publish_safety(self, stamp, health, mode, hms):
        current = {
            code for condition, code in (
                (not health.bridge_connected, "bridge_unavailable"),
                (health.bridge_connected and not health.sdk_ready, "sdk_unavailable"),
                (health.sdk_ready and not health.telemetry_ready, "telemetry_unavailable"),
                (health.telemetry_ready and mode == 1, "attitude_mode"),
            ) if condition
        }
        for code in sorted(self.health_events ^ current):
            self.emit(stamp, "bridge", code, 0, 1, code in current)
        self.health_events = current
        if health.hms_current:
            active = {(code, component): level for code, component, level in hms.get("events", [])}
            for (code, component), level in active.items():
                if self.hms_events.get((code, component)) != level:
                    self.emit(stamp, "dji_hms", f"0x{code:08x}", component, level, True)
            for (code, component), level in self.hms_events.items():
                if (code, component) not in active:
                    self.emit(stamp, "dji_hms", f"0x{code:08x}", component, level, False)
            self.hms_events = active
