#!/usr/bin/env python3
"""Check Stage 1 ROS interfaces in the simulator domain."""
from time import monotonic
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TwistStamped
from m400_control_interfaces.action import FlightTransition
from m400_control_interfaces.msg import ControlStatus, YawSetpoint
from std_srvs.srv import Trigger


def run():
    node = rclpy.create_node("m400_stage1_sim_acceptance")
    observed = []
    node.create_subscription(ControlStatus, "/drone/control_status", observed.append, 20)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    velocity = node.create_publisher(TwistStamped, "/drone/cmd_vel", qos)
    yaw = node.create_publisher(YawSetpoint, "/drone/cmd_yaw", qos)
    takeoff = ActionClient(node, FlightTransition, "/drone/takeoff")
    land = ActionClient(node, FlightTransition, "/drone/land")

    def spin_until(check, seconds=5):
        deadline = monotonic() + seconds
        while monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.04)
            if check():
                return
        raise AssertionError(f"Timed out waiting for state. Last: {observed[-1:]}")

    def result(future):
        spin_until(future.done)
        return future.result()

    def trigger(name):
        client = node.create_client(Trigger, "/drone/" + name)
        assert client.wait_for_service(timeout_sec=4), name
        return result(client.call_async(Trigger.Request()))

    def goal(action, confirm=True):
        message = FlightTransition.Goal()
        message.confirm = confirm
        return result(action.send_goal_async(message))

    def confirm_authority():
        assert trigger("obtain_control").success
        spin_until(lambda: observed[-1].authority_held and observed[-1].reason == "authority_confirmed")

    def conditional_state(command):
        return observed[-1].command == command and observed[-1].authority_held

    try:
        spin_until(lambda: observed and observed[-1].backend == "sim")
        assert not observed[-1].aircraft_connected, "Simulation must not report a real aircraft"
        assert takeoff.wait_for_server(timeout_sec=5) and land.wait_for_server(timeout_sec=5)
        assert not goal(takeoff).accepted
        assert not trigger("hover").success
        confirm_authority()
        assert not goal(takeoff, confirm=False).accepted
        start = goal(takeoff)
        assert start.accepted
        assert not goal(takeoff).accepted
        assert not trigger("release_control").success
        takeoff_result = result(start.get_result_async()).result
        assert takeoff_result.reached and takeoff_result.reason == "airborne_confirmed", takeoff_result
        print("PASS takeoff telemetry feedback, duplicate and unauthorized rejection")

        invalid = TwistStamped()
        invalid.header.frame_id = "map"
        invalid.header.stamp = node.get_clock().now().to_msg()
        velocity.publish(invalid)
        stop = monotonic() + 0.2
        while monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=0.03)
        assert observed[-1].command == "idle"
        valid = TwistStamped()
        valid.header.frame_id = "base_link"
        valid.header.stamp = node.get_clock().now().to_msg()
        valid.twist.linear.x = 0.3
        velocity.publish(valid)
        spin_until(lambda: conditional_state("velocity"))
        competing = YawSetpoint()
        competing.header.frame_id = "map"
        competing.header.stamp = node.get_clock().now().to_msg()
        competing.yaw_rad = 0.4
        yaw.publish(competing)
        spin_until(lambda: observed[-1].reason == "command_timeout")
        assert all(state.command != "heading" for state in observed)
        assert not observed[-1].authority_held
        print("PASS FLU frame validation, mode arbitration, velocity watchdog and release")

        confirm_authority()
        competing.header.stamp = node.get_clock().now().to_msg()
        yaw.publish(competing)
        spin_until(lambda: conditional_state("heading"))
        assert trigger("hover").success
        spin_until(lambda: conditional_state("hover"))
        assert trigger("release_control").success
        confirm_authority()
        stopping = goal(land)
        assert stopping.accepted
        spin_until(lambda: observed[-1].display_mode == 12)
        cancel = result(stopping.cancel_goal_async())
        assert cancel.goals_canceling
        landing_result = result(stopping.get_result_async()).result
        assert landing_result.reason == "landing_cancel_confirmed" and not landing_result.reached
        finish = goal(land)
        assert finish.accepted
        landing_result = result(finish.get_result_async()).result
        assert landing_result.reached and landing_result.reason == "landed_confirmed", landing_result
        print("PASS heading, hover, explicit release, landing cancellation and landed feedback")
    finally:
        node.destroy_node()


if __name__ == "__main__":
    rclpy.init()
    try:
        run()
    finally:
        rclpy.shutdown()
