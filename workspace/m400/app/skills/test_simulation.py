import unittest
from copy import deepcopy
from .runtime import RuntimeSkills
from console.vision_control import VisionControl
from console.test_vision_control import Controller
from ros_bridge.psdk_client import BridgeError
from ros_bridge.simulator_client import SimulationError

class SimulationNative(Controller):
 def vision(self,command='STATUS'):
  if command.startswith('SIM_'):
   self.calls.append(command)
   if command.startswith(('SIM_START ','SIM_RECON ')):self.state['active']=True
   if command=='SIM_STOP':self.state['active']=False
   return {'accepted':True}
  return super().vision(command)

class SimulationSkills(unittest.TestCase):
 def setUp(self):
  self.native=SimulationNative();self.session='unit-simulator';self.ready=True;self.flying=True
  def state(expected=None):
   if not self.ready:raise BridgeError('simulator unavailable')
   if expected is not None and expected!=self.session:raise BridgeError('session changed')
   return {'ready':True,'session_id':self.session,'state':{'flying':self.flying}}
  self.visual=VisionControl(self.native,lambda:{'ready':True,'flight_state':'air'},mode='simulation',simulation_state=state)
  self.skills=RuntimeSkills(self.visual)
 def prepare(self,name,args):
  return self.skills.prepare({'steps':[{'skill':name,'args':args}]},{'vision_epoch':'10001'})
 def execute(self,p,mode='simulation'):
  return self.skills.execute({'plan_id':p['plan_id'],'mode':mode,'confirmed':True})
 def test_follow_uses_a_session_bound_simulation_command(self):
  p=self.prepare('person_follow',{'target_id':3})
  self.assertTrue(p['simulation']);self.assertFalse(p['flight'])
  result=self.execute(p)
  self.assertEqual(result['mode'],'simulation')
  self.assertIn('SIM_START 10001 3 0.5 0.35 unit-simulator',self.native.calls)
  self.assertFalse(any(c.startswith('START ') for c in self.native.calls))
 def test_recon_uses_simulation_command(self):
  self.execute(self.prepare('directional_recon',{'heading_deg':0}))
  self.assertIn('SIM_RECON 0 0.5 0.35 unit-simulator',self.native.calls)
 def test_real_mode_cannot_execute_a_simulation_proposal(self):
  p=self.prepare('person_follow',{'target_id':3})
  with self.assertRaises(SimulationError):self.execute(p,'flight')
  self.assertFalse(any(c.startswith(('START ','SIM_START ')) for c in self.native.calls))
 def test_session_change_invalidates_the_prepared_plan(self):
  p=self.prepare('person_follow',{'target_id':3});self.session='changed'
  with self.assertRaises(BridgeError):self.execute(p)
  self.assertFalse(any(c.startswith('SIM_START ') for c in self.native.calls))
 def test_simulation_loss_stops_instead_of_renewing_or_falling_back(self):
  result=self.execute(self.prepare('person_follow',{'target_id':3}))
  self.ready=False
  with self.assertRaises(BridgeError):self.visual.heartbeat({'session_id':result['session_id']})
  self.assertEqual(self.native.calls[-1],'SIM_STOP');self.assertNotIn('PING',self.native.calls)
 def test_detection_uses_real_fpv_without_any_motion(self):
  self.flying=False
  self.execute(self.prepare('person_detect',{'enabled':True}))
  self.assertEqual(self.native.calls[-1],'DETECT 1')
  self.assertFalse(any('START ' in c or 'RECON ' in c for c in self.native.calls))
 def test_stop_still_works_after_the_simulator_is_unavailable(self):
  self.ready=False
  self.assertTrue(self.execute(self.prepare('visual_stop',{}))['stopped'])
  self.assertEqual(self.native.calls[-1],'SIM_STOP')
 def test_disable_detection_still_works_without_a_simulation_session(self):
  self.ready=False
  result=self.execute(self.prepare('person_detect',{'enabled':False}))
  self.assertFalse(result['enabled'])
  self.assertEqual(self.native.calls[-1],'DETECT 0')
 def test_follow_does_not_add_a_simulated_takeoff(self):
  self.flying=False
  with self.assertRaises(SimulationError):self.execute(self.prepare('person_follow',{'target_id':3}))
  self.assertFalse(any(c.startswith('SIM_START ') or 'TAKEOFF' in c for c in self.native.calls))

if __name__=='__main__':unittest.main()
