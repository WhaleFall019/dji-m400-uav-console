"""Skill dispatch over the existing visual module; no flight control loop here."""
from copy import deepcopy
from secrets import token_hex
from threading import Lock
from time import monotonic
from .catalog import SKILLS,valid_call
from ros_bridge.simulator_client import SimulationError

def contains_skill(plan):
 def scan(steps):
  return any('skill' in s or any(scan(s.get(k,[])) for k in ('then','else','repeat','on_exhausted')) for s in steps)
 return isinstance(plan,dict) and scan(plan.get('steps',[]))

class RuntimeSkills:
 def __init__(self,visual):
  self.visual=visual;self.lock=Lock();self.pending={}
  self.mode=visual.mode

 def catalog(self):
  return [{'name':name,'title':s['title']} for name,s in SKILLS.items()]

 def prepare(self,plan,context):
  steps=plan.get('steps',[])
  if len(steps)!=1 or not valid_call(steps[0]):
   raise SimulationError('当前视觉技能请单独调用，参数必须符合技能定义。')
  call=deepcopy(steps[0]);name,args=call['skill'],call['args'];nested=None
  session=None
  stopping=name=='visual_stop' or name=='person_detect' and args.get('enabled',True) is False
  if self.mode=='simulation' and not stopping:session=self.visual.simulation_state()['session_id']
  if name in ('person_follow','directional_recon'):
   action='follow' if name=='person_follow' else 'recon'
   legacy={'steps':[{'action':action,**({'params':args} if args else {})}]}
   nested=self.visual.prepare(legacy,context)
  with self.lock:
   now=monotonic();self.pending={k:v for k,v in self.pending.items() if v[2]>now}
   if len(self.pending)>=32:self.pending.pop(next(iter(self.pending)))
   key=('simskill_' if self.mode=='simulation' else 'skill_')+token_hex(16);self.pending[key]=(call,nested,now+90,session)
  return {'plan_id':key,'flight':self.mode=='flight','simulation':self.mode=='simulation','vision':True,'skill':name,'plan':deepcopy(plan),
          'label':SKILLS[name]['title'],'required_state':'air' if nested else None,
          **({'settings':nested['settings']} if nested else {})}

 def discard(self,key):
  with self.lock:entry=self.pending.pop(key,None)
  if entry and entry[1]:self.visual.discard(entry[1]['plan_id'])

 def execute(self,request):
  if request.get('confirmed') is not True or request.get('mode')!=self.mode:
   raise SimulationError('请确认当前技能计划。')
  with self.lock:entry=self.pending.pop(request.get('plan_id'),None)
  if not entry or entry[2]<=monotonic():raise SimulationError('技能计划已使用或过期，请重新生成。')
  call,nested,_,session=entry;name,args=call['skill'],call['args']
  if session is not None:self.visual.simulation_state(session)
  if nested:
   result=self.visual.execute({**request,'plan_id':nested['plan_id']})
  elif name=='person_detect':
   enabled=args.get('enabled',True)
   result={**self.visual.detect({'enabled':enabled}),'detection_requested':True,'enabled':enabled}
  elif name=='visual_stop':
   self.clear();result={**self.visual.stop(),'stopped':True}
  else:raise SimulationError('技能未注册。')
  return {**result,'skill':name,'mode':self.mode}

 def clear(self):
  with self.lock:self.pending.clear()
