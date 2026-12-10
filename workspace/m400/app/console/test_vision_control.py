import unittest
from copy import deepcopy
from console.vision_control import VisionControl, contains_vision
from planner.compact_plan import render_plan
from ros_bridge.simulator_client import SimulationError


class Controller:
    def __init__(self):
        self.calls=[]
        self.state={'supported':True,'active':False,'fresh':True,'epoch':'10001','targets':[{'id':'3'}]}
    def vision(self,command='STATUS'):
        self.calls.append(command)
        if command=='STATUS':return deepcopy(self.state)
        if command.startswith(('START ','RECON ')):self.state['active']=True
        if command=='STOP':self.state['active']=False
        return {'accepted':True}


class VisualMissionsTest(unittest.TestCase):
    def setUp(self):
        self.native=Controller()
        self.vehicle={'ready':True,'flight_state':'air'}
        self.blocked=False
        self.control=VisionControl(self.native,lambda:self.vehicle,lambda:self.blocked)
        self.selection={'vision_epoch':'10001'}

    def prepare(self,action,params=None,request=None):
        step={'action':action}
        if params:step['params']=params
        return self.control.prepare({'steps':[step]},request or self.selection)

    def execute(self,proposal):
        return self.control.execute({'plan_id':proposal['plan_id'],'confirmed':True,'mode':'flight'})

    def test_follow_binds_epoch_and_target_then_requires_owner_heartbeat(self):
        result=self.execute(self.prepare('follow'))
        self.assertIn('START 10001 3 0.5 0.35',self.native.calls)
        with self.assertRaises(SimulationError):self.control.heartbeat({'session_id':'another-client'})
        self.assertNotIn('PING',self.native.calls)
        self.control.heartbeat({'session_id':result['session_id']})
        self.assertEqual(self.native.calls[-1],'PING')

    def test_freshness_identity_and_selection_are_not_guessed(self):
        for request in [{'vision_epoch':None},{'vision_epoch':'old'}]:
            with self.subTest(request=request),self.assertRaises(SimulationError):self.prepare('follow',request=request)
        self.native.state['fresh']=False
        with self.assertRaises(SimulationError):self.prepare('follow')

    def test_voice_target_must_be_present_in_the_current_frame(self):
        with self.assertRaises(SimulationError):self.prepare('follow',{'target_id':4})

    def test_multiple_people_require_a_voice_id_but_no_manual_selection(self):
        self.native.state['targets'].append({'id':'4'})
        with self.assertRaises(SimulationError):self.prepare('follow')
        proposal=self.prepare('follow',{'target_id':4})
        self.execute(proposal)
        self.assertIn('START 10001 4 0.5 0.35',self.native.calls)

    def test_north_is_zero_degrees_and_recon_has_no_takeoff_or_land(self):
        plan=self.prepare('recon',{'heading_deg':0})
        result=self.execute(plan)
        self.assertEqual(result['action'],'recon')
        self.assertIn('RECON 0 0.5 0.35',self.native.calls)
        self.assertFalse(any('TAKEOFF' in c or 'LAND' in c for c in self.native.calls))
        self.assertIsNotNone(render_plan('{"steps":[{"action":"recon","params":{"heading_deg":0}}]}','向北侦察人员')['plan'])

    def test_ground_cannot_start_and_confirmation_is_required(self):
        proposal=self.prepare('recon',{'heading_deg':90})
        with self.assertRaises(SimulationError):self.control.execute({'plan_id':proposal['plan_id'],'mode':'flight'})
        self.vehicle['flight_state']='ground'
        with self.assertRaises(SimulationError):self.execute(proposal)
        self.assertFalse(any(c.startswith('RECON ') for c in self.native.calls))

    def test_stop_works_while_other_flows_are_blocked_and_invalidates_lease(self):
        session=self.execute(self.prepare('follow'))['session_id']
        self.blocked=True;self.vehicle['flight_state']='ground'
        result=self.execute(self.prepare('stop_follow'))
        self.assertTrue(result['stopped'])
        with self.assertRaises(SimulationError):self.control.heartbeat({'session_id':session})
        self.assertEqual(self.native.calls[-1],'STOP')

    def test_speed_bounds_and_mixed_continuous_tasks_are_rejected(self):
        for params in [{'heading_deg':90,'speed_mps':3},{'heading_deg':360},{'heading_deg':True},{'heading_deg':float('nan')}]:
            with self.subTest(params=params),self.assertRaises(SimulationError):self.prepare('recon',params)
        with self.assertRaises(SimulationError):self.control.prepare({'steps':[{'action':'takeoff'},{'action':'follow'}]},self.selection)
        self.assertTrue(contains_vision({'steps':[{'if':'有人','then':[{'action':'follow'}]}]}))

    def test_pending_plan_is_single_use_and_blocked_mission_never_starts(self):
        proposal=self.prepare('recon',{'heading_deg':90})
        self.blocked=True
        with self.assertRaises(SimulationError):self.execute(proposal)
        self.blocked=False
        with self.assertRaises(SimulationError):self.execute(proposal)

    def test_discards_phantom_flight_phases_without_retrying(self):
        result=render_plan('{"steps":[{"action":"takeoff"},{"action":"follow"},{"action":"land"}]}','跟踪这个人')
        self.assertEqual(result['plan']['steps'], [{'action':'follow'}])
        self.assertEqual(len(result['discarded_steps']), 2)
        self.assertNotIn('retry', result)


if __name__=='__main__':unittest.main()
