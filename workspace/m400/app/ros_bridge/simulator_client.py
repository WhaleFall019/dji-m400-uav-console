"""Execute typed plans through simulator-only ROS endpoints with live feedback."""
import json
import math
from secrets import token_hex
import signal
import sys
from time import monotonic, sleep
from diagnostics.trace import event, span, set_step,current_id

event('flight.process.import_start')

from planner.command_params import (
    GROUND_DIRECTION_VECTORS, PARAMETER_FIELDS, PARAMETER_LABELS,
    heading_to_rotate_params, valid_params,
)
from .motion_client import action_type, goal_fields
from .continuous_path import square_at
from .psdk_client import BridgeError, LocalController
from .simulator_guard import simulator_state
event('flight.process.import_end')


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
        if action == 'rotate' and 'heading_deg' in params:
            if not 0 <= params['heading_deg'] < 360:
                raise SimulationError('目标方位角范围为 0～360 度。')
        elif action == 'rotate' and not 2 <= params['angle_deg'] <= 180:
            raise SimulationError('单次旋转范围为 2～180 度。')
    return steps


class SimulationRunner:
    waiting_for_home = False

    def check_home_link(self, native):
        if (self.waiting_for_home and native.get('flight_state') == 'air'
                and native.get('psdk_uplink_blocked') is True):
            raise SimulationError('PSDK 上行超时，返航未确认。请用遥控器核对状态，本任务不会重发。')

    label = '仿真'
    aircraft = '虚拟飞机'
    def __init__(self, request):
        event('ros.client.init.start')
        self.steps = validate_plan(request['plan'])
        self.session = request['session_id']
        self.cancelled = False
        self.telemetry = LocalController('/workspace/m400/app/control-ipc/psdk.sock')
        self.guard()
        from .client_context import acquire
        self.ros,self.node=acquire(self.label.replace('实机','flight').replace('仿真','simulation'))
        event('ros.client.init.end')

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
            with span('ros.service.discovery',action=action,endpoint='/m400/simulator/'+action):
                ready=client.wait_for_service(timeout_sec=2)
            if not ready:
                raise SimulationError('仿真 ROS 2 服务尚未就绪。')
            self.guard()
            with span('ros.service.call',action=action):
                reply = self.spin(client.call_async(Trigger.Request()), 4)
            if reply is None or not reply.success:
                raise SimulationError(reply.message if reply else '仿真服务未返回回执。')
            result=json.loads(reply.message)
            event('ros.service.accepted',action=action,native_request_id=result.get('request_id'))
            return result
        finally:
            self.node.destroy_client(client)

    def motion_endpoint(self, action):
        return '/m400/simulator/' + action

    def motion(self, step, path=None, step_index=0, target_altitude=None):
        from action_msgs.msg import GoalStatus
        from rclpy.action import ActionClient
        service = action_type(step['action'])
        client = ActionClient(self.node, service, self.motion_endpoint(step['action']))
        handle = None
        completed = False
        path_id=None;path_done=0
        def progress(count):
            nonlocal path_done
            if path is None or type(count) is not int or not path_done<=count<=len(path):return
            while path_done<count:
                current=step_index+path_done
                set_step(current)
                event('flight.step.end',index=current,action='relative_move',continuous=True,progress_source='native_waypoint_feedback')
                print('BASIC_STEP_DONE '+str(current),file=sys.stderr,flush=True)
                path_done+=1
                if path_done<len(path):
                    current=step_index+path_done;set_step(current)
                    event('flight.step.start',index=current,action='relative_move',params=path[path_done]['params'],continuous=True)
        def feedback(message):
            value=message.feedback.phase
            if value.startswith('waypoint:'):
                try:progress(int(value.split(':',1)[1]))
                except ValueError:pass
        try:
            with span('ros.action.discovery', action=step['action'], endpoint=self.motion_endpoint(step['action'])):
                ready = client.wait_for_server(timeout_sec=2)
            if not ready:
                raise SimulationError(self.label + ' ROS 2 动作接口尚未就绪。')
            self.guard()
            options={}
            if path is not None or target_altitude is not None:
                from uuid import uuid4
                from unique_identifier_msgs.msg import UUID
                path_id=uuid4().hex
                if path is not None:
                    legs=[]
                    for leg in path:
                        fields=goal_fields(leg);legs.append((fields['forward_m'],fields['left_m'],fields['up_m']))
                    prepared=self.telemetry.prepare_motion_path(path_id,legs)
                    event('ros.path.prepared',native_goal_id=path_id,waypoint_count=len(path))
                else:
                    prepared=self.telemetry.prepare_motion_altitude(path_id,target_altitude,goal_fields(step)['up_m'])
                    event('ros.altitude.prepared',native_goal_id=path_id,target_altitude_fused_m=target_altitude)
                if prepared.get('accepted') is not True:raise SimulationError('航点或定高目标准备失败：'+prepared.get('reason','native_rejected'))
                options={'goal_uuid':UUID(uuid=list(bytes.fromhex(path_id))),'feedback_callback':feedback}
                self.guard()
            yaw_deg = None
            needs_yaw = (
                (step['action'] == 'rotate' and 'heading_deg' in step.get('params', {}))
                or (step['action'] == 'relative_move' and step.get('params', {}).get('direction') in GROUND_DIRECTION_VECTORS)
            )
            if needs_yaw:
                yaw_state = self.telemetry.vehicle_state()
                yaw_deg = yaw_state.get('yaw_deg')
                if yaw_state.get('telemetry_ready') is not True or type(yaw_deg) not in (int, float) or not math.isfinite(yaw_deg):
                    raise SimulationError('绝对方向执行需要有效机头航向遥测。')
                if step['action'] == 'rotate' and 'heading_deg' in step['params']:
                    resolved = heading_to_rotate_params(step['params']['heading_deg'], yaw_deg)
                    if resolved is None:
                        event('flight.heading_aligned', target_heading_deg=step['params']['heading_deg'], current_yaw_deg=yaw_deg)
                        return
            event('ros.goal.send', action=step['action'],continuous=path is not None)
            with span('ros.goal.accept_wait', action=step['action']):
                handle = self.spin(client.send_goal_async(service.Goal(**goal_fields(step, yaw_deg=yaw_deg)),**options), 4)
            if handle is None or not handle.accepted:
                raise SimulationError(self.label + '飞控拒绝该动作，请检查飞行状态。')
            event('ros.goal.accepted', native_goal_id=bytes(handle.goal_id.uuid).hex(), action=step['action'])
            reply = self.spin(handle.get_result_async(), 180 if path is not None else 50)
            event('ros.goal.result', native_goal_id=bytes(handle.goal_id.uuid).hex(), status=reply.status,
                  success=reply.result.success, reason=reply.result.reason)
            completed = True
            if reply.status != GoalStatus.STATUS_SUCCEEDED or not reply.result.success:
                if reply.result.reason in ('joystick_send_stalled', 'control_tick_stalled',
                                           'psdk_uplink_blocked', 'release_unconfirmed', 'stop_unconfirmed'):
                    raise SimulationError(self.label + '控制链路异常，任务已中止。请用遥控器核对控制权和飞机状态。'
                                          + reply.result.reason)
                if reply.result.reason=='vertical_no_progress':
                    context={}
                    try:context['state']=self.telemetry.vehicle_state()
                    except BridgeError:pass
                    try:context['hms_events']=self.telemetry.hms_events()
                    except BridgeError:pass
                    event('flight.height.no_progress',native_goal_id=bytes(handle.goal_id.uuid).hex(),**context)
                    raise SimulationError(self.label+'目标高度调整无进展：升降指令已接受，但3秒内高度未接近目标至少0.08米。本条任务已结束。')
                raise SimulationError(self.label + '动作未完成。' + reply.result.reason)
            if path is not None:progress(len(path))
        finally:
            if handle is not None and handle.accepted and not completed:
                future = handle.cancel_goal_async()
                self.ros.spin_until_future_complete(self.node, future, timeout_sec=1)
            if path_id is not None and not completed:
                try:self.telemetry.cancel_motion(path_id)
                except BridgeError:pass
            client.destroy()

    def start_takeoff(self, target):
        if target is None:return self.trigger('takeoff')
        self.guard()
        with span('flight.takeoff.target_submit',target_height_m=target):
            reply=self.telemetry.takeoff_to_height(target,current_id() or token_hex(16),simulated=self.label=='仿真')
        if reply.get('queued') is not True:
            raise SimulationError(self.label+'定高起飞未接受：'+reply.get('reason','native_rejected'))
        if (type(reply.get('target_altitude_fused_m')) not in (int,float)
                or not math.isfinite(reply['target_altitude_fused_m']) or reply.get('target_height_m')!=target):
            raise SimulationError('起飞执行端未确认目标高度，请核对飞控状态。')
        event('ros.service.accepted',action='takeoff',native_request_id=reply.get('request_id'),
              target_height_m=target,target_altitude_fused_m=reply['target_altitude_fused_m'],
              origin_altitude_fused_m=reply.get('origin_altitude_fused_m'),transport='native_target_takeoff')
        return reply

    def record_state_timing(self,state,native,desired,request_id):
        """Observe the samples already read by the wait loop; never query/control."""
        now=monotonic()
        if now-getattr(self,'_last_timing_sample',0)>=0.1:
            self._last_timing_sample=now
            event('flight.telemetry',desired=desired,native_request_id=request_id,
                  height_m=state.get('height_m'),altitude_fused_m=native.get('altitude_fused_m'),
                  height_fusion_m=native.get('height_fusion_m'),
                  flight_state=native.get('flight_state'),display_mode=native.get('display_mode'),
                  velocity_neu_mps=native.get('velocity_neu_mps'),velocity_valid=native.get('velocity_valid'),
                  velocity_mono_ns=native.get('velocity_mono_ns'))
        stamp=native.get('velocity_mono_ns');velocity=native.get('velocity_neu_mps')
        if (native.get('velocity_valid') and type(stamp) is int and stamp>getattr(self,'_timing_velocity_stamp',0)
                and isinstance(velocity,list) and len(velocity)==3
                and all(type(v) in (float,int) and math.isfinite(v) for v in velocity)):
            self._timing_velocity_stamp=stamp
            if math.sqrt(sum(v*v for v in velocity))>=0.2:
                if not getattr(self,'_timing_motion_start',0):self._timing_motion_start=stamp
                if stamp-self._timing_motion_start>=150000000 and not getattr(self,'_timing_motion_seen',False):
                    event('flight.motion_observed',at_ns=self._timing_motion_start,criterion='speed_0.2mps',
                          confirmation_ms=150,native_request_id=request_id)
                    self._timing_motion_seen=True
            else:self._timing_motion_start=0

    def wait_for_state(self, desired, request_id=None):
        deadline = monotonic() + 40
        confirmed = 0
        while monotonic() < deadline:
            state = self.guard()['state']
            native = self.telemetry.vehicle_state()
            self.check_home_link(native)
            self.record_state_timing(state,native,desired,request_id)
            if (desired == 'ground' and native.get('flight_state') == 'air'
                    and 0 <= state['height_m'] <= 0.7 and monotonic() - confirmed >= 3):
                self.telemetry.queue('confirm_landing')
                confirmed = monotonic()
            if request_id is not None:
                result = self.telemetry.simulation_takeoff_status(request_id)
                self.record_takeoff_timing(result,request_id)
                if result.get('phase') == 'failed':
                    reason = result.get('reason', 'takeoff_rejected')
                    code = result.get('sdk_code', 'unknown')
                    if reason == 'simulator_not_ready_on_ground':
                        raise SimulationError('执行端未确认仿真模型在地面，起飞已拒绝。')
                    if reason == 'height_limit_unconfirmed':
                        raise SimulationError('自动起飞高度上限保护未确认，后续动作已停止；不会自动下降回调。')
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
                    sleep(0.05)
                    continue
            if native.get('flight_state') == desired:
                if desired == 'ground' and not state['motors_running']:
                    return state
                if desired == 'air' and native.get('motion_available') is True:
                    return state
            sleep(0.1)
        raise SimulationError('等待虚拟飞控完成起降超时。')

    def record_takeoff_timing(self,result,request_id):
        seen=getattr(self,'_takeoff_timing_seen',set())
        for field,stage in [('queued_mono_ns','native.queued'),('worker_mono_ns','native.worker'),
                            ('authority_mono_ns','native.authority'),('first_command_mono_ns','native.first_command'),
                            ('first_motion_mono_ns','native.airborne'),
                            ('auto_finished_mono_ns','native.takeoff.auto_finished'),('completed_mono_ns','native.takeoff.complete')]:
            stamp=result.get(field)
            key=(request_id,field)
            if type(stamp) is int and stamp>0 and key not in seen:
                seen.add(key)
                event(stage,at_ns=stamp,native_request_id=request_id,observation_criterion='flight_status_airborne')
        self._takeoff_timing_seen=seen

    def run(self):
        completed = []
        skip_until=0
        for index, step in enumerate(self.steps):
            if index<skip_until:continue
            set_step(index)
            event('flight.step.start', index=index, action=step['action'], params=step.get('params'))
            self.guard()
            action = step['action']
            native = self.telemetry.vehicle_state()
            if native.get('psdk_uplink_blocked') is True and action not in ('land', 'wait'):
                raise SimulationError('PSDK 上行尚未恢复，任务已停止。请用遥控器核对状态。')
            if action == 'takeoff':
                if native.get('flight_state') != 'ground':
                    raise SimulationError(self.aircraft + '需要在地面才能起飞。')
                origin = self.guard()['state']['height_m']
                event('flight.stage',index=index,phase='taking_off')
                print('BASIC_STAGE ' + json.dumps({'index':index,'stage':'taking_off'}), file=sys.stderr, flush=True)
                target = step.get('params', {}).get('target_height_m')
                reply = self.start_takeoff(target)
                request_id = reply.get('request_id')
                if type(request_id) is not int or request_id <= 0:
                    raise SimulationError(self.label + '起飞执行端未提供结果查询编号。')
                state = self.wait_for_state('air', request_id)
                if target is not None:
                    event('flight.stage',index=index,phase='target_height',height_m=state.get('height_m'),target_height_m=target)
                    print('BASIC_STAGE ' + json.dumps({'index':index,'stage':'target_height'}), file=sys.stderr, flush=True)
                    native_target=reply['target_altitude_fused_m']
                    current_native=self.telemetry.vehicle_state()
                    current_height=current_native.get('altitude_fused_m')
                    if current_native.get('telemetry_ready') is not True or type(current_height) not in (int,float) or not math.isfinite(current_height):
                        raise SimulationError('起飞定高衔接的融合高度未就绪。')
                    delta=native_target-current_height
                    if delta<-.5:
                        event('flight.takeoff.ceiling_exceeded',target_altitude_fused_m=native_target,native_state=current_native)
                        raise SimulationError('自动起飞已超过指定高度0.5米，定高保护未确认；停止后续动作，不自动下降回调。')
                    velocity=current_native.get('velocity_neu_mps')
                    vertical_settled=(current_native.get('velocity_valid') is True and isinstance(velocity,list)
                                      and len(velocity)==3 and type(velocity[2]) in (int,float) and abs(velocity[2])<.15)
                    if abs(delta)>.25 or not vertical_settled:
                        if abs(delta)>10:raise SimulationError('起飞高度遥测变化异常，停止续升。')
                        event('flight.height_continuation',delta_m=delta,distance_m=abs(delta),height_m=state.get('height_m'),continuous=True)
                        self.motion({'action':'relative_move','params':{
                            'direction':'up' if delta>=0 else 'down','distance_m':max(.01,abs(delta))}},target_altitude=native_target)
                        state=self.guard()['state']
                    final_native=self.telemetry.vehicle_state()
                    if final_native.get('telemetry_ready') is not True or abs(native_target-final_native.get('altitude_fused_m',float('inf')))>.4:
                        raise SimulationError(self.aircraft+'尚未到达指定目标高度。')
            elif action in ('land', 'return_home'):
                if native.get('flight_state') != 'air':
                    raise SimulationError(self.aircraft + '需要在空中才能降落或返航。')
                self.waiting_for_home = action == 'return_home'
                try:
                    self.trigger(action)
                    self.wait_for_state('ground')
                finally:
                    self.waiting_for_home = False
            elif action == 'wait':
                deadline = monotonic() + step['params']['duration_s']
                while monotonic() < deadline:
                    self.guard()
                    sleep(0.1)
            else:
                square=square_at(self.steps,index)
                if square is not None:
                    event('flight.path.start',index=index,waypoint_count=4,continuous=True)
                    self.motion(step,path=square,step_index=index)
                    completed.extend(square);skip_until=index+len(square)
                    event('flight.path.end',index=index,waypoint_count=4)
                    continue
                self.motion(step)
            completed.append(step)
            event('flight.step.end', index=index, action=action)
            print('BASIC_STEP_DONE ' + str(index), file=sys.stderr, flush=True)
            print(self.label + '_STEP ' + json.dumps(step, ensure_ascii=False), file=sys.stderr, flush=True)
        return {'succeeded': True, 'completed': completed, 'state': self.guard()['state']}

    def close(self):
        from .client_context import release
        release(self.ros,self.node)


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
