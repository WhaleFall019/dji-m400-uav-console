"""Confirmed continuous visual missions, with a browser-owned heartbeat lease."""
from copy import deepcopy
from math import isfinite
from secrets import token_hex
from threading import RLock
from time import monotonic

from ros_bridge.psdk_client import BridgeError
from ros_bridge.simulator_client import SimulationError

VISION_ACTIONS = {'follow','recon','stop_follow'}
REASONS = {
    'busy':'已有飞控动作正在执行。', 'notinair':'人员跟踪和定向侦察需要飞机已在空中，不会自动起飞。',
    'camera_unavailable':'没有检测到可用的相机云台。', 'follow_not_ready':'请先开启人员识别，等待画面和模型就绪。',
    'tracking_feedback_unavailable':'当前跟踪模块尚未取得所需的相机角度反馈，任务未启动。',
    'execution_mode_unavailable':'执行模式已失效或仿真会话已中断，视觉任务已停止。',
    'execution_mode_mismatch':'此请求与当前视觉任务的实机／仿真模式不一致。',
    'target_stale':'所选人员或画面已过期，请重新选择。', 'flightctrl':'飞控尚未就绪。',
    'read_only':'当前 PSDK 为只读模式。', 'follow_args':'视觉任务参数无效。',
}


def contains_vision(plan):
    if not isinstance(plan,dict):
        return False
    def visit(steps):
        return any(s.get('action') in VISION_ACTIONS or any(visit(s.get(k,[]))
                   for k in ('then','else','repeat','on_exhausted')) for s in steps)
    return visit(plan.get('steps',[]))


class VisionControl:
    def __init__(self,controller,status,blocked=lambda:False,mode='flight',simulation_state=None):
        self.controller,self.vehicle_status,self.blocked=controller,status,blocked
        self.mode,self.simulation_state=mode,simulation_state
        if mode not in ('flight','simulation') or mode=='simulation' and simulation_state is None:
            raise ValueError('视觉模式配置无效。')
        self.lock=RLock()
        self.pending={}
        self.session=None
        self.simulation_session=None

    @staticmethod
    def _accepted(reply):
        if reply.get('accepted') is not True:
            reason=reply.get('reason','unknown')
            raise SimulationError(REASONS.get(reason,'视觉执行端拒绝请求：'+str(reason)))
        return reply

    def status(self):
        try:
            state=self.controller.vision()
        except BridgeError:
            return {'supported':False,'active':False,'error':'视觉执行端未连接。','targets':[]}
        if state.get('supported') is not True:
            return {'supported':False,'active':False,'error':'当前 PSDK 尚未接入视觉功能。','targets':[]}
        with self.lock:
            if not state.get('active'):
                self.session=None
        return state

    def detect(self,request):
        enabled=request.get('enabled')
        if type(enabled) is not bool:
            raise SimulationError('请指定是否开启人员识别。')
        return self._accepted(self.controller.vision('DETECT '+('1' if enabled else '0')))

    def prepare(self,plan,request):
        steps=plan.get('steps',[])
        if len(steps)!=1 or steps[0].get('action') not in VISION_ACTIONS:
            raise SimulationError('人员跟踪和定向侦察是持续任务，请单独提交，不与起飞、移动或降落混排。')
        step=steps[0]
        params=step.get('params',{})
        settings=request.get('vision_settings',{})
        if not isinstance(settings,dict):
            raise SimulationError('视觉参数格式无效。')
        speed=params.get('speed_mps',settings.get('speed_mps',0.5))
        scale=params.get('height_fraction',settings.get('height_fraction',0.35))
        for value,lower,upper in [(speed,0.2,2),(scale,0.15,0.65)]:
            if type(value) not in (int,float) or not isfinite(value) or not lower<=value<=upper:
                raise SimulationError('跟踪速度需为 0.2–2 米/秒，画面高度比例需为 0.15–0.65。')
        args={'speed_mps':speed,'height_fraction':scale}
        if self.mode=='simulation':
            args['_simulation_session']=self.simulation_state()['session_id']
        if step['action']=='recon':
            heading=params.get('heading_deg')
            if type(heading) not in (int,float) or not isfinite(heading) or not 0<=heading<360:
                raise SimulationError('请明确侦察方位，例如北方、东南方或 120 度。')
            args['heading_deg']=heading
        elif step['action']=='follow':
            state=self.status()
            if state.get('recognition_active') is False:
                raise SimulationError('请先通过语音开始人员识别任务。')
            explicit=params.get('target_id')
            if not state.get('fresh') or request.get('vision_epoch')!=state.get('epoch'):
                raise SimulationError('当前人员画面已过期，请重新说出跟踪指令。')
            targets=state.get('targets',[])
            if explicit is None:
                if len(targets)!=1:
                    raise SimulationError('请通过语音指定画面中的人员编号，例如「跟踪3号」。')
                target=targets[0]
            else:
                target=next((t for t in targets if t.get('id')==str(explicit)),None)
                if target is None:
                    raise SimulationError('语音指定的人员编号当前无效，请重新说出画面中的编号。')
            selection={'epoch':state['epoch'],'id':target['id']}
            args.update(epoch=selection['epoch'],target_id=selection['id'])
        key='vision_'+token_hex(16)
        with self.lock:
            now=monotonic()
            self.pending={k:v for k,v in self.pending.items() if v[2]>now}
            if len(self.pending)>=32:self.pending.pop(next(iter(self.pending)))
            self.pending[key]=(deepcopy(step),args,now+90)
        return {'plan_id':key,'flight':self.mode=='flight','simulation':self.mode=='simulation','vision':True,'required_state':'air',
                'plan':deepcopy(plan),'label':{'follow':'开始人员跟踪','recon':'开始定向侦察','stop_follow':'停止跟踪'}[step['action']],
                'settings':{k:v for k,v in args.items() if not k.startswith('_')}}

    def discard(self,key):
        with self.lock:self.pending.pop(key,None)

    def execute(self,request):
        if request.get('confirmed') is not True or request.get('mode')!=self.mode:
            raise SimulationError('请确认当前实机视觉计划。')
        with self.lock:
            entry=self.pending.pop(request.get('plan_id'),None)
            if not entry or entry[2]<=monotonic():
                raise SimulationError('视觉计划已使用或过期，请重新生成。')
            if entry[0]['action']=='stop_follow':
                self.stop()
                return {'stopped':True}
            if self.blocked():raise SimulationError('已有任务或仿真正在执行，请先停止。')
            if self.mode=='simulation':
                sim=self.simulation_state(entry[1]['_simulation_session'])
                if sim.get('state',{}).get('flying') is not True:
                    raise SimulationError('仿真飞机尚未在空中，请先明确下达仿真起飞指令。')
            state=self.vehicle_status()
            if not state.get('ready') or state.get('flight_state')!='air':
                raise SimulationError('视觉任务需要飞控就绪且飞机已在空中，不会自动起飞。')
            if self.controller.vision().get('active'):
                raise SimulationError('已有视觉任务，请先停止。')
            step,args,_=entry
            if step['action']=='follow':
                command=f"START {args['epoch']} {args['target_id']} {args['speed_mps']} {args['height_fraction']}"
            else:
                command=f"RECON {args['heading_deg']} {args['speed_mps']} {args['height_fraction']}"
            if self.mode=='simulation':
                command='SIM_'+command+' '+args['_simulation_session']
            self._accepted(self.controller.vision(command))
            self.session=token_hex(16)
            self.simulation_session=args.get('_simulation_session')
            return {'started':True,'active':True,'session_id':self.session,'action':step['action'],'mode':self.mode}

    def heartbeat(self,request):
        with self.lock:
            if not self.session or request.get('session_id')!=self.session:
                raise SimulationError('视觉控制会话已失效，请核对任务状态。')
            if self.mode=='simulation':
                try:self.simulation_state(self.simulation_session)
                except BridgeError:
                    self.stop();raise
            return self._accepted(self.controller.vision('SIM_PING' if self.mode=='simulation' else 'PING'))

    def stop(self):
        with self.lock:
            self.pending.clear();self.session=None;self.simulation_session=None
            return self._accepted(self.controller.vision('SIM_STOP' if self.mode=='simulation' else 'STOP'))
