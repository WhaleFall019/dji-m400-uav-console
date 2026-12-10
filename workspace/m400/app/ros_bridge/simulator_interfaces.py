"""Simulator-only services and typed motion actions in the M400 ROS domain."""
from threading import Lock
import json

from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from m4e_interfaces.action import Hover, RelativeMove, Rotate
from std_srvs.srv import Trigger

from .psdk_client import BridgeError
from .simulator_guard import SimulatorController
from .vehicle_interfaces import VehicleInterfaces


class SimulatorInterfaces(VehicleInterfaces):
    def __init__(self, node, path):
        self.node = node
        self.controller = SimulatorController(path)
        self.actions_group = ReentrantCallbackGroup()
        self.action_lock = Lock()
        self.goal_reserved = False
        self.actions = {}
        self.services = []
        for action in ('takeoff', 'land', 'return_home'):
            self.services.append(node.create_service(
                Trigger, '/m400/simulator/' + action,
                lambda _, response, action=action: self.request(action, response),
                callback_group=self.actions_group,
            ))
        for kind, name, action in (
            ('hover', 'hover', Hover), ('rotate', 'rotate', Rotate), ('move', 'relative_move', RelativeMove),
        ):
            self.actions[name] = ActionServer(
                node, action, '/m400/simulator/' + name,
                lambda goal, kind=kind, action=action: self.execute(goal, kind, action),
                goal_callback=lambda request, kind=kind: self.accept(request, kind),
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=self.actions_group,
            )

    def request(self, action, response):
        try:
            reply = self.controller.queue(action)
            response.success = reply.get('queued') is True
            response.message = json.dumps(reply, ensure_ascii=False)
        except BridgeError as error:
            response.success = False
            response.message = str(error)
        return response

    def close(self):
        super().close()
        for service in self.services:
            self.node.destroy_service(service)
