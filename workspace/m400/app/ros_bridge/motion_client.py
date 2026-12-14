"""Submit typed, confirmed single-motion goals through ROS 2."""
import argparse
import json
from math import radians
import sys

from math import isfinite
from planner.command_params import (
    DIRECTION_VECTORS, GROUND_DIRECTION_VECTORS, MOTION_STATES,
    ground_move_to_body, heading_delta_deg, valid_params,
)


SERVERS = {
    "takeoff": "/m400/takeoff_to_height",
    "relative_move": "/m4e/relative_move",
    "hover": "/m4e/hover",
    "rotate": "/m4e/rotate",
}


class MotionError(ValueError):
    pass


def goal_fields(step, yaw_deg=None):
    if not isinstance(step, dict) or step.keys() != {"action", "params"}:
        raise MotionError("请提交有明确参数的单步动作。")
    action, params = step["action"], step["params"]
    if not isinstance(action, str) or action not in MOTION_STATES or not valid_params(action, params):
        raise MotionError("动作参数不完整或超出接口类型范围。")
    if action == "relative_move":
        direction = params["direction"]
        distance = params["distance_m"]
        if direction in GROUND_DIRECTION_VECTORS:
            if type(yaw_deg) not in (int, float) or not isfinite(yaw_deg):
                raise MotionError("绝对方向移动需要有效机头航向遥测。")
            fx, fy, fz = ground_move_to_body(direction, distance, yaw_deg)
            return {"forward_m": fx, "left_m": fy, "up_m": fz}
        x, y, z = DIRECTION_VECTORS[direction]
        return {"forward_m": float(x * distance), "left_m": float(y * distance), "up_m": float(z * distance)}
    if action == "rotate":
        if "heading_deg" in params:
            if type(yaw_deg) not in (int, float) or not isfinite(yaw_deg):
                raise MotionError("绝对航向转向需要有效机头航向遥测。")
            delta = heading_delta_deg(params["heading_deg"], yaw_deg)
            return {"yaw_radians": -radians(delta)}
        sign = 1 if params["direction"] == "left" else -1
        return {"yaw_radians": sign * radians(params["angle_deg"])}
    if action == "hover":
        return {"duration_seconds": float(params["duration_s"])}
    return {"target_height_m": float(params["target_height_m"])}


def action_type(action):
    if action == "takeoff":
        from m400_control_interfaces.action import TakeoffToHeight
        return TakeoffToHeight
    from m4e_interfaces.action import Hover, RelativeMove, Rotate
    return {"relative_move": RelativeMove, "hover": Hover, "rotate": Rotate}[action]


def call(step, probe=False):
    fields = goal_fields(step)
    action = step["action"]
    server = SERVERS[action]
    try:
        import rclpy
        from action_msgs.msg import GoalStatus
        from rclpy.action import ActionClient
        service = action_type(action)
    except ImportError as error:
        raise MotionError(f"{server} 的动作接口未加载。") from error

    rclpy.init(args=[])
    node = rclpy.create_node("m400_motion_client")
    client = ActionClient(node, service, server)
    try:
        if not client.wait_for_server(timeout_sec=1.0):
            raise MotionError(f"{server} 尚未接入执行端。")
        if probe:
            return {"server": server, "available": True}
        goal = service.Goal(**fields)
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=4)
        if not sent.done():
            raise MotionError("未取得 ROS 2 接收回执，动作状态待核对。")
        handle = sent.result()
        if handle is None or not handle.accepted:
            raise MotionError("ROS 2 执行端拒绝了该动作。")
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, future, timeout_sec=52)
        if not future.done():
            canceled = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, canceled, timeout_sec=2)
            raise MotionError("执行结果超时，已发出取消请求。")
        reply = future.result()
        if reply is None:
            raise MotionError("ROS 2 执行端未返回动作结果。")
        return {"action": action, "params": step["params"], "server": server,
                "succeeded": reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.success,
                "reason": reply.result.reason}
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", action="store_true", help="只检查动作服务可用性。")
    args = parser.parse_args()
    try:
        result = call(json.load(sys.stdin), args.probe)
    except (ValueError, RuntimeError, OSError) as error:
        parser.exit(2, f"{error}\n")
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
