import json,unittest
from .catalog import SKILLS,valid_call
from .runtime import RuntimeSkills
from console.vision_control import VisionControl
from console.test_vision_control import Controller
from planner.compact_plan import render_plan,request_plan
from ros_bridge.simulator_client import SimulationError

class SkillTests(unittest.TestCase):
 def setUp(self):
  self.native=Controller();self.state={'ready':True,'flight_state':'ground'}
  self.visual=VisionControl(self.native,lambda:self.state)
  self.runtime=RuntimeSkills(self.visual)
  self.context={'vision_epoch':'10001'}
 def prepare(self,name,args):
  return self.runtime.prepare({'steps':[{'skill':name,'args':args}]},self.context)
 def execute(self,p):
  return self.runtime.execute({'plan_id':p['plan_id'],'mode':'flight','confirmed':True})
 def test_registered_skill_nodes_reach_the_model_schema_and_renderer(self):
  self.assertEqual(len(SKILLS),4)
  schema=json.dumps(request_plan('向北侦察',basic=True)['response_format']['schema'])
  for name in SKILLS:self.assertIn(name,schema)
  p=render_plan('{"steps":[{"skill":"directional_recon","args":{"heading_deg":0}}]}','向北侦察')['plan']
  self.assertEqual(p['steps'][0]['skill'],'directional_recon')
 def test_detection_is_ground_safe_and_does_not_obtain_flight_control(self):
  r=self.execute(self.prepare('person_detect',{'enabled':True}))
  self.assertEqual(r['skill'],'person_detect');self.assertIn('DETECT 1',self.native.calls)
  self.assertFalse(any(c.startswith(('START ','RECON ')) for c in self.native.calls))
 def test_follow_calls_existing_visual_module_after_confirmation(self):
  self.state['flight_state']='air'
  p=self.prepare('person_follow',{'target_id':3})
  self.assertFalse(any(c.startswith('START ') for c in self.native.calls))
  result=self.execute(p)
  self.assertTrue(result['started']);self.assertEqual(result['skill'],'person_follow')
  self.assertIn('START 10001 3 0.5 0.35',self.native.calls)
 def test_recon_uses_compass_heading_and_does_not_add_phases(self):
  self.state['flight_state']='air'
  self.execute(self.prepare('directional_recon',{'heading_deg':135}))
  self.assertIn('RECON 135 0.5 0.35',self.native.calls)
  self.assertFalse(any(c in ('TAKEOFF','LANDING') for c in self.native.calls))
 def test_args_are_immutable_and_confirmation_is_required(self):
  args={'enabled':True};p=self.prepare('person_detect',args);args['enabled']=False
  with self.assertRaises(SimulationError):self.runtime.execute({'plan_id':p['plan_id'],'mode':'flight'})
  self.execute(p);self.assertEqual(self.native.calls[-1],'DETECT 1')
  with self.assertRaises(SimulationError):self.execute(p)
 def test_stop_clears_other_pending_skill_plans(self):
  detection=self.prepare('person_detect',{'enabled':True})
  self.assertTrue(self.execute(self.prepare('visual_stop',{}))['stopped'])
  with self.assertRaises(SimulationError):self.execute(detection)
 def test_unknown_skills_and_unregistered_arguments_never_execute(self):
  for call in [{'skill':'shell','args':{}},{'skill':'person_detect','args':{'command':'land'}},
               {'skill':'person_follow','args':{'target_id':True}},
               {'skill':'directional_recon','args':{'heading_deg':360}}]:
   self.assertFalse(valid_call(call))
   with self.assertRaises(SimulationError):self.runtime.prepare({'steps':[call]},self.context)
  self.assertFalse(self.native.calls)
 def test_continuous_skill_cannot_be_silently_mixed_with_basic_flight(self):
  with self.assertRaises(SimulationError):self.runtime.prepare({'steps':[{'action':'takeoff'},{'skill':'person_follow','args':{}}]},self.context)
 def test_phantom_takeoff_and_landing_are_discarded_before_skill_execution(self):
  raw='{"steps":[{"action":"takeoff"},{"skill":"person_follow","args":{}},{"action":"land"}]}'
  result=render_plan(raw,'跟踪这个人')
  self.assertEqual(result['plan']['steps'],[{'skill':'person_follow','args':{}}])
  self.assertEqual(len(result['discarded_steps']),2)
  self.assertNotIn('retry',result)

if __name__=='__main__':unittest.main()
