"""Execute typed plans through simulator-only ROS endpoints with live feedback."""
import json
from secrets import token_hex
import signal
import sys
from time import monotonic, sleep

from planner.command_params import PARAMETER_FIELDS, PARAMETER_LABELS, valid_params
from .motion_client import action_type, goal_fields
from .psdk_client import BridgeError, LocalController
from .simulator_guard import simulator_state


class SimulationError(ValueError):
    pass


def validate_plan(plan):
    steps = plan.get('steps') if isinstance(plan, dict) else None
    if not isinstance(steps, list) or not 1 <= len(steps) <= 8 or plan.keys() != {'steps'}:
        raise SimulationError('基础执行接受 1～8 个顺序动作。')
    for step in steps:
        if not isinstance(step, dict) or not step.keys() <= {'action', 'params'}:
            raise SimulationError('基础执行暂不支持条件、循环、地点或视觉目标。')
        action, params = step.get('action'), step.get('params')
        if not isinstance(action, str):
            raise SimulationError('动作名必须是已注册的字符串。')
        if action in ('land', 'return_home') and params is None:
            continue
        if action == 'takeoff' and params is None:
            continue
        if action not in ('takeoff', 'relative_move', 'hover', 'rotate', 'wait') or not valid_params(action, params):
            fields = PARAMETER_FIELDS.get(action, {})
            missing = [PARAMETER_LABELS[k][0] for k in fields if not isinstance(params, dict) or k not in params]
            if missing:
                raise SimulationError('请补充动作的' + '、'.join(missing) + '。')
            raise SimulationError('动作需要对应的有效高度、方向、距离或时长参数。')
        if action == 'takeoff' and not 0.5 <= params['target_height_m'] <= 10:
            raise SimulationError('目标高度范围为 0.5～10 米。')
        if action == 'relative_move':
            maximum = 3 if params['direction'] in ('up', 'down') else 10
            if not 0.5 <= params['distance_m'] <= maximum:
                raise SimulationError(f'本次移动距离范围为 0.5～{maximum} 米。')
        if action in ('hover', 'wait') and not 0.5 <= params['duration_s'] <= 30:
            raise SimulationError('单次时长范围为 0.5～30 秒。')
        if action == 'rotate' and not 2 <= params['angle_deg'] <= 180:
            raise SimulationError('单次旋转范围为 2～180 度。')
    return steps


class SimulationRunner:
    label = '仿真'
    aircraft = '虚拟飞机'
    def __init__(self, request):
        self.steps = validate_plan(request['plan'])
        self.session = request['session_id']
        self.cancelled = False
        self.telemetry = LocalController('/workspace/m400/app/control-ipc/psdk.sock')
        self.guard()
        import rclpy
        self.ros = rclpy
        rclpy.init(args=[])
        self.node = rclpy.create_node('m400_simulation_client_' + token_hex(4))

    def guard(self):
        if self.cancelled:
            raise SimulationError('仿真执行已停止。')
        return simulator_state(self.session)

    def spin(self, future, timeout):
        deadline = monotonic() + timeout
        while not future.done() and monotonic() < deadline:
            self.guard()
            self.ros.spin_once(self.node, timeout_sec=0.1)
        self.guard()
        if not future.done() or future.exception() is not None:
            raise SimulationError(self.label + ' ROS 2 回执超时或异常。')
        return future.result()

    def trigger(self, action):
        from std_srvs.srv import Trigger
        client = self.node.create_client(Trigger, '/m400/simulator/' + action)
        try:
            if not client.wait_for_service(timeout_sec=2):
                raise SimulationError('仿真 ROS 2 服务尚未就绪。')
            self.guard()
            reply = self.spin(client.call_async(Trigger.Request()), 4)
            if reply is None or not reply.success:
                raise SimulationError(reply.message if reply else '仿真服务未返回回执。')
            return json.loads(reply.message)
        finally:
            self.node.destroy_client(client)

    def motion_endpoint(self, action):
        return '/m400/simulator/' + action

    def motion(self, step):
        from action_msgs.msg import GoalStatus
        from rclpy.action import ActionClient
        service = action_type(step['action'])
        client = ActionClient(self.node, service, self.motion_endpoint(step['action']))
        handle = None
        completed = False
        try:
            if not client.wait_for_server(timeout_sec=2):
                raise SimulationError(self.label + ' ROS 2 动作接口尚未就绪。')
            self.guard()
            handle = self.spin(client.send_goal_async(service.Goal(**goal_fields(step))), 4)
            if handle is None or not handle.accepted:
                raise SimulationError(self.label + '飞控拒绝该动作，请检查飞行状态。')
            reply = self.spin(handle.get_result_async(), 50)
            completed = True
            if reply.status != GoalStatus.STATUS_SUCCEEDED or not reply.result.success:
                raise SimulationError(self.label + '动作未完成。' + reply.result.reason)
        finally:
            if handle is not None and handle.accepted and not completed:
                future = handle.cancel_goal_async()
                self.ros.spin_until_future_complete(self.node, future, timeout_sec=1)
            client.destroy()

    def wait_for_state(self, desired, request_id=None):
        deadline = monotonic() + 40
        confirmed = 0
        while monotonic() < deadline:
            state = self.guard()['state']
            native = self.telemetry.vehicle_state()
            if (desired == 'ground' and native.get('flight_state') == 'air'
                    and 0 <= state['height_m'] <= 0.7 and monotonic() - confirmed >= 3):
                self.telemetry.queue('confirm_landing')
                confirmed = monotonic()
            if request_id is not None:
                result = self.telemetry.simulation_takeoff_status(request_id)
                if result.get('phase') == 'failed':
                    reason = result.get('reason', 'takeoff_rejected')
                    code = result.get('sdk_code', 'unknown')
                    if reason == 'simulator_not_ready_on_ground':
                        raise SimulationError('执行端未确认仿真模型在地面，起飞已拒绝。')
                    if code.lower() == '0x1d000000c8':
                        message = f'飞控返回阻飞状态（arrest-flying，{code}），虚拟起飞未执行。'
                        # These are accompanying live alarms, not additional
                        # application interlocks or proof of the rejection cause.
                        # Meanings: dji-sdk/Mobile-SDK-Android, hms.json.
                        alarm_messages = {0x161000F1: '右前机臂未展开或未固定',
                                          0x161000F2: '左前机臂未展开或未固定',
                                          0x161000F3: '左后机臂未展开或未固定',
                                          0x161000F4: '右后机臂未展开或未固定',
                                          0x161000FD: '当前位置不在自定义作业区内，或距边界不足 10 米'}
                        try:
                            alarms = self.telemetry.hms_events()
                            if isinstance(alarms, list):
                                for event in alarms:
                                    if event[0] in alarm_messages:
                                        message += (f' 实时 HMS 同时报告：{alarm_messages[event[0]]}'
                                                    f'（0x{event[0]:08X}）。')
                        except BridgeError:
                            pass
                        raise SimulationError(message)
                    raise SimulationError(f'虚拟起飞执行失败，PSDK 错误码 {code}，原因 {reason}。')
                if result.get('phase') != 'succeeded':
                    sleep(0.1)
                    continue
            if native.get('flight_state') == desired:
                if desired == 'ground' and not state['motors_running']:
                    return state
                if desired == 'air' and native.get('motion_available') is True:
                    return state
            sleep(0.1)
        raise SimulationError('等待虚拟飞控完成起降超时。')

    def run(self):
        completed = []
        for index, step in enumerate(self.steps):
            self.guard()
            action = step['action']
            native = self.telemetry.vehicle_state()
            if action == 'takeoff':
                if native.get('flight_state') != 'ground':
                    raise SimulationError(self.aircraft + '需要在地面才能起飞。')
                origin = self.guard()['state']['height_m']
                print('BASIC_STAGE ' + json.dumps({'index':index,'stage':'taking_off'}), file=sys.stderr, flush=True)
                reply = self.trigger(action)
                request_id = reply.get('request_id')
                if type(request_id) is not int or request_id <= 0:
                    raise SimulationError(self.label + '起飞执行端未提供结果查询编号。')
                state = self.wait_for_state('air', request_id)
                target = step.get('params', {}).get('target_height_m')
                if target is not None:
                    print('BASIC_STAGE ' + json.dumps({'index':index,'stage':'target_height'}), file=sys.stderr, flush=True)
                    for _ in range(5):
                        delta = origin + target - state['height_m']
                        if abs(delta) < 0.5:
                            break
                        self.motion({'action': 'relative_move', 'params': {
                            'direction': 'up' if delta > 0 else 'down', 'distance_m': min(abs(delta), 3),
                        }})
                        state = self.guard()['state']
                    if abs(origin + target - state['height_m']) >= 0.5:
                        raise SimulationError(self.aircraft + '尚未到达指定目标高度。')
            elif action in ('land', 'return_home'):
                if native.get('flight_state') != 'air':
                    raise SimulationError(self.aircraft + '需要在空中才能降落或返航。')
                self.trigger(action)
                self.wait_for_state('ground')
            elif action == 'wait':
                deadline = monotonic() + step['params']['duration_s']
                while monotonic() < deadline:
                    self.guard()
                    sleep(0.1)
            else:
                self.motion(step)
            completed.append(step)
            print('BASIC_STEP_DONE ' + str(index), file=sys.stderr, flush=True)
            print(self.label + '_STEP ' + json.dumps(step, ensure_ascii=False), file=sys.stderr, flush=True)
        return {'succeeded': True, 'completed': completed, 'state': self.guard()['state']}

    def close(self):
        self.node.destroy_node()
        self.ros.try_shutdown()


def main():
    runner = None
    try:
        request = json.load(sys.stdin)
        runner = SimulationRunner(request)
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
