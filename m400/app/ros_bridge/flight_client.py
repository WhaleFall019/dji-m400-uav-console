"""Run the supported basic flight sequence against the aircraft ROS endpoints."""
import json
import math
import signal
import sys
from secrets import token_hex
from time import monotonic, sleep

from .motion_client import SERVERS
from .psdk_client import BridgeError, LocalController
from .simulator_client import SimulationError, SimulationRunner, validate_plan


class FlightRunner(SimulationRunner):
    label = '实机'
    aircraft = 'M400'
    def __init__(self, request):
        self.steps = validate_plan(request['plan'])
        self.cancelled = False
        self.telemetry = LocalController('/workspace/m400/app/control-ipc/psdk.sock')
        self.origin = request['origin_altitude_m']
        self.guard()
        import rclpy
        self.ros = rclpy
        rclpy.init(args=[])
        self.node = rclpy.create_node('m400_flight_client_' + token_hex(4))

    def guard(self):
        if self.cancelled:
            raise SimulationError('实机计划已停止，后续动作已取消。')
        native = self.telemetry.vehicle_state()
        if not native.get('sdk_ready') or not native.get('telemetry_ready') or native.get('read_only'):
            raise SimulationError('实机飞控遥测或控制接口不可用。')
        packet = LocalController(self.telemetry.path + '.data')._request(b'TELEMETRY\n', max_reply=4096)
        fused = packet.get('fused', {}).get('v', [])
        if len(fused) != 4 or type(fused[2]) not in (int, float) or not math.isfinite(fused[2]):
            raise SimulationError('实机高度遥测不可用。')
        return {'state': {'height_m': fused[2] - self.origin,
                          'flying': native.get('flight_state') == 'air',
                          'motors_running': native.get('flight_state') in ('air', 'motors_on_ground')}}

    def trigger(self, action):
        from std_srvs.srv import Trigger
        endpoint = '/m400/flight/takeoff' if action == 'takeoff' else '/m4e/' + action
        client = self.node.create_client(Trigger, endpoint)
        try:
            if not client.wait_for_service(timeout_sec=2):
                raise SimulationError(endpoint + ' 尚未就绪。')
            self.guard()
            reply = self.spin(client.call_async(Trigger.Request()), 4)
            if reply is None or not reply.success:
                raise SimulationError(reply.message if reply else '实机服务未返回回执。')
            return json.loads(reply.message) if action == 'takeoff' else {}
        finally:
            self.node.destroy_client(client)

    def motion_endpoint(self, action):
        return SERVERS[action]

    def wait_for_state(self, desired, request_id=None):
        deadline = monotonic() + 45
        confirmed = 0
        while monotonic() < deadline:
            state = self.guard()['state']
            native = self.telemetry.vehicle_state()
            height = native.get('height_fusion_m')
            if (desired == 'ground' and native.get('flight_state') == 'air'
                    and type(height) in (int, float) and 0 <= height <= 0.7
                    and monotonic() - confirmed >= 3):
                self.telemetry.queue('confirm_landing')
                confirmed = monotonic()
            if request_id is not None:
                result = self.telemetry.simulation_takeoff_status(request_id)
                if result.get('phase') == 'failed':
                    raise SimulationError('实机起飞失败，' + result.get('reason', '') + ' ' + result.get('sdk_code', ''))
                if result.get('phase') != 'succeeded':
                    sleep(0.1)
                    continue
            if native.get('flight_state') == desired:
                if desired == 'ground' or native.get('motion_available'):
                    return state
            sleep(0.1)
        raise SimulationError('等待实机飞控完成动作超时。')


def main():
    runner = None
    try:
        runner = FlightRunner(json.load(sys.stdin))
        signal.signal(signal.SIGTERM, lambda *_: setattr(runner, 'cancelled', True))
        result = runner.run()
    except (ValueError, KeyError, BridgeError, RuntimeError, OSError) as error:
        print(str(error), file=sys.stderr)
        return 2
    finally:
        if runner is not None:
            runner.close()
    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
