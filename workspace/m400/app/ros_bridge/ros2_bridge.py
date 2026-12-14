#!/usr/bin/env python3
"""Expose ROS2 flight and bench services backed by the local Manifold PSDK process."""

import argparse
import json
import os
from pathlib import Path

from .psdk_client import (
    BENCH_STOP, FLIGHT_ACTIONS, SDK_IMMEDIATE, BridgeError, LocalController,
)


def run_ros(controller, ros_args):
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from std_srvs.srv import SetBool, Trigger

    def request(action, response):
        try:
            reply = controller.queue(action)
        except BridgeError as error:
            response.success = False
            response.message = str(error)
            return response
        if reply.get("queued") is True:
            response.success = True
            response.message = (reply.get("reason", "PSDK 已接受请求。") if action in SDK_IMMEDIATE
                                else "已进入飞控工作队列，动作结果以飞控遥测为准。")
        elif reply.get("queued") is False and isinstance(reply.get("reason"), str):
            response.success = False
            response.message = reply["reason"]
        else:
            response.success = False
            response.message = "PSDK 桥接回执格式无效，指令状态待核对。"
        return response

    def force_request(message, response):
        if not message.data:
            response.message = "确认强制降落需要 data=true。"
            return response
        return request("force_landing", response)

    def basic_takeoff(_, response):
        try:
            reply = controller._request(b'BASIC_TAKEOFF\n')
            response.success = reply.get('queued') is True
            response.message = json.dumps(reply)
        except BridgeError as error:
            response.success = False
            response.message = str(error)
        return response

    rclpy.init(args=ros_args)
    node = None
    executor = None
    vehicle = None
    simulator = None
    heartbeat = None
    try:
        node = rclpy.create_node("m4e_psdk_bridge")
        for action in (*FLIGHT_ACTIONS, BENCH_STOP):
            node.create_service(
                Trigger, f"/m4e/{action}",
                lambda _, response, action=action: request(action, response),
            )
        node.create_service(SetBool, "/m4e/force_landing", force_request)
        node.create_service(Trigger, '/m400/flight/takeoff', basic_takeoff)
        from .ros2_psdk_interfaces import PsdkInterfaces
        from .vehicle_interfaces import VehicleInterfaces
        interfaces = PsdkInterfaces(node, controller.path + ".data")
        vehicle = VehicleInterfaces(node, controller)
        from .simulator_interfaces import SimulatorInterfaces
        simulator = SimulatorInterfaces(node, controller.path)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        from .bridge_health import BridgeHeartbeat
        heartbeat=BridgeHeartbeat(controller.path)
        # The executor itself refreshes this marker. If it stalls or dies,
        # readers reject the marker after 1.5 s instead of assuming readiness.
        node.create_timer(0.25,heartbeat.publish)
        heartbeat.publish()
        executor.spin()
    finally:
        if heartbeat is not None:heartbeat.close()
        if executor is not None:
            executor.shutdown()
        if vehicle is not None:
            vehicle.close()
        if simulator is not None:
            simulator.close()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", type=Path, default=Path.home() / "manifold-jammy/app/control-ipc/psdk.sock")
    parser.add_argument("--status", action="store_true", help="只读检查本机 PSDK 桥接状态。")
    args, ros_args = parser.parse_known_args()
    controller = LocalController(args.socket)
    if args.status:
        try:
            print(json.dumps(controller.status(), ensure_ascii=False))
        except BridgeError as error:
            parser.exit(1, f"{error}\n")
        return
    try:
        run_ros(controller, ros_args)
    except ImportError as error:
        if error.name not in {"rclpy", "std_srvs", "std_srvs.srv"}:
            raise
        parser.exit(1, "请先载入包含 rclpy 和 std_srvs 的 ROS2 环境。\n")


if __name__ == "__main__":
    main()
