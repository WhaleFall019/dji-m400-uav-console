"""Run the supported basic flight sequence against the aircraft ROS endpoints."""
import json
import math
import signal
import sys
from diagnostics.trace import event, span
event('flight.process.import_start')
from secrets import token_hex
from time import monotonic, sleep

from .motion_client import SERVERS
from .psdk_client import BridgeError, LocalController
from .simulator_client import SimulationError, SimulationRunner, validate_plan
event('flight.process.import_end')


class FlightRunner(SimulationRunner):
    label = '实机'
    aircraft = 'M400'
    def __init__(self, request):
        event('ros.client.init.start')
        self.steps = validate_plan(request['plan'])
        self.cancelled = False
        self.telemetry = LocalController('/workspace/m400/app/control-ipc/psdk.sock')
        self.origin = request['origin_altitude_m']
        self.guard()
        from .client_context import acquire
        self.ros,self.node=acquire(self.label.replace('实机','flight').replace('仿真','simulation'))
        event('ros.client.init.end')

    def guard(self):
        if self.cancelled:
            raise SimulationError('实机计划已停止，后续动作已取消。')
        native = self.telemetry.vehicle_state()
        try:
            return self.checked_state(native)
        except SimulationError as error:
            event('flight.guard.failed', error=str(error), native_state=native)
            raise

    def checked_state(self, native):
        if not native.get('sdk_ready') or not native.get('telemetry_ready') or native.get('read_only'):
            raise SimulationError('实机飞控遥测或控制接口不可用。')
        height = native.get('altitude_fused_m')
        if type(height) not in (int,float) or not math.isfinite(height):
            raise SimulationError('实机融合高度遥测不可用。')
        return {'state': {'height_m': height - self.origin,
                          'flying': native.get('flight_state') == 'air',
                          'motors_running': native.get('flight_state') in ('air', 'motors_on_ground')}}

    def trigger(self, action):
        from std_srvs.srv import Trigger
        endpoint = '/m400/flight/takeoff' if action == 'takeoff' else '/m4e/' + action
        client = self.node.create_client(Trigger, endpoint)
        try:
            with span('ros.service.discovery', action=action, endpoint=endpoint):
                ready = client.wait_for_service(timeout_sec=2)
            if not ready:
                raise SimulationError(endpoint + ' 尚未就绪。')
            self.guard()
            with span('ros.service.call', action=action, endpoint=endpoint):
                reply = self.command_reply(client.call_async(Trigger.Request()), 4)
            if reply is None or not reply.success:
                raise SimulationError(reply.message if reply else '实机服务未返回回执。')
            result=json.loads(reply.message) if action == 'takeoff' else {}
            event('ros.service.accepted',action=action,native_request_id=result.get('request_id'))
            return result
        finally:
            self.node.destroy_client(client)

    def command_reply(self, future, timeout):
        # The request is already on its way. Readiness is checked before sending;
        # do not lose an accepted request ID to a telemetry check after sending.
        deadline = monotonic() + timeout
        while not future.done() and monotonic() < deadline:
            if self.cancelled:
                raise SimulationError('实机计划已停止，后续动作已取消。')
            self.ros.spin_once(self.node, timeout_sec=0.05)
        if not future.done() or future.exception() is not None:
            event('flight.command.unconfirmed', error='service_reply_timeout_or_error')
            raise SimulationError('实机指令回执未确认，请核对飞控状态；不会重复下发指令。')
        return future.result()

    def motion_endpoint(self, action):
        return SERVERS[action]

    def wait_for_state(self, desired, request_id=None):
        if request_id is not None:
            return self.wait_for_takeoff(request_id)
        deadline = monotonic() + 45
        confirmed = 0
        motion_start=0;last_sample=0;observed=False
        while monotonic() < deadline:
            native = self.telemetry.vehicle_state()
            if self.cancelled:
                raise SimulationError('实机计划已停止，后续动作已取消。')
            state = self.checked_state(native)['state']
            self.check_home_link(native)
            self.record_state_timing(state,native,desired,request_id)
            height = native.get('height_fusion_m')
            if (desired == 'ground' and native.get('flight_state') == 'air'
                    and type(height) in (int, float) and 0 <= height <= 0.7
                    and monotonic() - confirmed >= 3):
                self.telemetry.queue('confirm_landing')
                confirmed = monotonic()
            if native.get('flight_state') == desired:
                if desired == 'ground' or native.get('motion_available'):
                    return state
            sleep(0.1)
        raise SimulationError('等待实机飞控完成动作超时。')

    def wait_for_takeoff(self, request_id):
        """An accepted autonomous command must be reconciled to its native result.

        A transient telemetry gap pauses observation, never resubmits takeoff and
        never permits height correction or the next action on a stale snapshot.
        """
        deadline = monotonic() + 90  # native engine/airborne/auto-stage limits < 75 s
        terminal_at = None
        degraded_at = None
        last_diagnostic = -1
        latest_native = {}
        latest_result = {}
        while monotonic() < deadline:
            if self.cancelled:
                raise SimulationError('实机计划已停止，后续动作已取消。')
            now = monotonic()
            error = None
            native = {}
            result = {}
            try:
                result = self.telemetry.simulation_takeoff_status(request_id)
                latest_result = result
                self.record_takeoff_timing(result, request_id)
                if result.get('phase') == 'failed':
                    event('flight.takeoff.failed', native_request_id=request_id, native_result=result)
                    if result.get('reason')=='height_limit_unconfirmed':
                        raise SimulationError('自动起飞高度上限保护未确认，后续动作已停止；不会自动下降回调。')
                    raise SimulationError('实机起飞失败，' + result.get('reason', '') + ' ' + result.get('sdk_code', ''))
                if result.get('phase') == 'succeeded' and terminal_at is None:
                    terminal_at = now
                native = self.telemetry.vehicle_state()
                latest_native = native
                try:
                    state = self.checked_state(native)['state']
                except SimulationError as failure:
                    error = str(failure)
                else:
                    self.record_state_timing(state, native, 'air', request_id)
                    if degraded_at is not None:
                        event('flight.takeoff.monitor.recovered', native_request_id=request_id,
                              gap_ms=round((now-degraded_at)*1000,3), native_state=native, native_result=result)
                        degraded_at = None
                    if result.get('phase') == 'succeeded' and native.get('flight_state') == 'air' and native.get('motion_available') is True:
                        event('flight.takeoff.reconciled', native_request_id=request_id,
                              native_state=native, native_result=result)
                        return state
            except BridgeError as failure:
                error = str(failure)
            if error:
                if not getattr(self,'_timing_motion_seen',False):self._timing_motion_start=0
                if degraded_at is None:
                    degraded_at = now
                    event('flight.takeoff.monitor.degraded', native_request_id=request_id,
                          error=error, native_state=native, native_result=result)
                if last_diagnostic < 0 or now-last_diagnostic >= 1:
                    last_diagnostic = now
                    event('flight.takeoff.monitor.waiting', native_request_id=request_id,
                          error=error, native_state=native, native_result=result,
                          gap_ms=round((now-degraded_at)*1000,3))
            if terminal_at is not None and now-terminal_at >= 5:
                event('flight.takeoff.unconfirmed', native_request_id=request_id,
                      native_state=latest_native, native_result=latest_result)
                raise SimulationError('原生起飞已结束，但空中状态、遥测或运动接口未确认；后续动作已停止。')
            sleep(0.05)
        event('flight.takeoff.monitor.timeout', native_request_id=request_id,
              native_state=latest_native, native_result=latest_result)
        raise SimulationError('原生起飞状态待确认，监控超时；后续动作已停止，请核对飞机状态。')


def main():
    runner = None
    try:
        event('flight.process.stdin_wait')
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
