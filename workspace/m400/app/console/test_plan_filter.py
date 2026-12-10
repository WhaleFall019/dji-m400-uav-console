import json
import unittest
from unittest.mock import Mock, patch

from console.flight_plans import FlightPlans
from console.simulator import Simulator
from console.plan_filter import admit_preview, filter_basic_plan
from planner.compact_plan import render_plan, request_plan
from ros_bridge.simulator_client import SimulationError


WAIT = {'action': 'wait', 'params': {'duration_s': 1}}
MOVE = {'action': 'relative_move', 'params': {'direction': 'forward', 'distance_m': 2}}


class ActionAdmissionTests(unittest.TestCase):
    def test_invalid_model_actions_never_enter_a_plan_or_queue(self):
        raw = json.dumps({'steps': [{'action':'takeoff'}, {'action':'unknown'},
                                    {'action':'relative_move','params':{'direction':'forward','distance_m':-1}},
                                    WAIT, {'action':'land'}, {'action':'return_home'}]})
        preview = render_plan(raw, '等待一秒')
        self.assertEqual(preview['plan']['steps'], [WAIT])
        self.assertNotIn('retry', preview)
        plans = FlightPlans(Mock(return_value={'flight_state':'ground'}), Mock(), '/unused')
        admit_preview(preview, 'flight_plan', plans.prepare)
        self.assertEqual(plans.queue.snapshot()['steps'], [WAIT])
        self.assertEqual(preview['flight_plan']['plan']['steps'], [WAIT])
        self.assertEqual(len(preview['discarded_steps']), 5)

    def test_ground_actions_are_dropped_without_changing_later_state(self):
        plan = {'steps': [MOVE, {'action':'takeoff','params':{'target_height_m':30}}, MOVE, WAIT]}
        accepted, discarded = filter_basic_plan(plan, 'ground')
        self.assertEqual(accepted['steps'], [WAIT])
        self.assertEqual(len(discarded), 3)
        accepted, _ = filter_basic_plan({'steps':[{'action':'takeoff'}, MOVE, {'action':'land'}, MOVE]}, 'ground')
        self.assertEqual(accepted['steps'], [{'action':'takeoff'}, MOVE, {'action':'land'}])

    def test_all_invalid_clears_idle_queue_and_next_valid_task_can_execute(self):
        simulator = Mock()
        simulator.status.return_value = {'ready':False}
        plans = FlightPlans(Mock(return_value={'ready':True,'flight_state':'ground'}), simulator, '/unused')
        plans.prepare({'steps':[WAIT]})
        with patch('console.flight_plans.subprocess.Popen') as spawn:
            with self.assertRaises(SimulationError):
                plans.prepare({'steps':[MOVE, {'action':[]} ]})
            self.assertEqual(plans.queue.snapshot()['steps'], [])
            self.assertFalse(plans.active)
            spawn.assert_not_called()
        prepared = plans.prepare({'steps':[{'action':'unknown'}, WAIT]})
        result = {'succeeded':True,'completed':[WAIT]}
        with patch.object(plans,'altitude',return_value=0), patch('console.flight_plans.subprocess.Popen',return_value=Mock(returncode=0)):
            with patch('console.flight_plans.collect_sequence',return_value=(json.dumps(result),'')) as collect:
                plans.execute({'mode':'flight','confirmed':True,'plan_id':prepared['plan_id']})
        self.assertEqual(collect.call_args.args[1]['plan']['steps'], [WAIT])
        self.assertFalse(plans.active)

    def test_preflight_failure_does_not_leave_pending_queue_display(self):
        simulator = Mock()
        simulator.status.return_value = {'ready':True}
        plans = FlightPlans(Mock(return_value={'flight_state':'ground'}), simulator, '/unused')
        prepared = plans.prepare({'steps':[WAIT]})
        with self.assertRaises(SimulationError):
            plans.execute({'mode':'flight','confirmed':True,'plan_id':prepared['plan_id']})
        self.assertTrue(plans.queue.snapshot()['failed'])
        self.assertFalse(plans.active)

    def test_rejected_visual_preview_has_no_waiting_actions(self):
        call = {'skill':'person_follow','args':{}}
        preview = {'plan':{'steps':[call]}, 'raw':'model JSON'}
        admit_preview(preview, 'flight_plan', Mock(side_effect=SimulationError('人员画面已过期')))
        self.assertEqual(preview['plan']['steps'], [])
        self.assertNotIn('flight_plan', preview)
        self.assertEqual(preview['raw'], 'model JSON')

    def test_bad_skill_types_and_oversized_numbers_are_discarded(self):
        for invalid in ({'skill': [], 'args': {}},
                        {'skill':'directional_recon','args':{'heading_deg':10**500}},
                        {'action':'recon','params':{'heading_deg':10**500}}):
            result = render_plan(json.dumps({'steps':[invalid, WAIT]}), '等待一秒')
            self.assertEqual(result['plan']['steps'], [WAIT])
            self.assertNotIn('retry', result)

    def test_each_discard_retains_its_own_validation_reason(self):
        plans = FlightPlans(Mock(return_value={'flight_state':'ground'}), Mock(), '/unused')
        result = {'plan':{'steps':[{'action':'rotate','params':{'direction':'left'}}, MOVE]}}
        admit_preview(result, 'flight_plan', plans.prepare)
        self.assertIn('角度', result['discarded_steps'][0]['reason'])
        self.assertIn('地面', result['discarded_steps'][1]['reason'])

    def test_stop_only_request_cannot_admit_motion_or_restart_detection(self):
        invalid = [MOVE, {'skill':'person_detect','args':{'enabled':True}}]
        result = render_plan(json.dumps({'steps':invalid+[{'skill':'visual_stop','args':{}}]}), '停止识别')
        self.assertEqual(result['plan']['steps'], [{'skill':'visual_stop','args':{}}])
        self.assertEqual(len(result['discarded_steps']), 2)
        steps = request_plan('关闭人员识别',basic=True)['response_format']['schema']['properties']['steps']
        self.assertEqual(steps['minItems'], 1)
        self.assertEqual(steps['maxItems'], 1)
        choices = steps['items']['anyOf']
        self.assertTrue(all('action' not in node['properties'] for node in choices))
        self.assertEqual(choices[0]['properties']['args']['properties']['enabled'], {'const':False})

    def test_absent_measurements_cannot_be_filled_from_an_example(self):
        request = request_plan('在空中画一个正方形',basic=True)
        choices = request['response_format']['schema']['properties']['steps']['items']['anyOf']
        move = next(node for node in choices if node['properties'].get('action',{}).get('enum')==['relative_move'])
        self.assertEqual(set(move['properties']['params']['properties']), {'direction'})
        result = render_plan(json.dumps({'steps':[MOVE]}), '在空中画一个正方形')
        self.assertEqual(result['plan']['steps'], [])
        self.assertNotIn('retry', result)

    def test_simulation_uses_the_same_discard_policy(self):
        plans = Simulator('/unused')
        with patch('console.simulator.simulator_state',return_value={'session_id':'s','state':{'flying':False}}):
            proposal = plans.prepare({'steps':[MOVE, {'action':'photo'}, WAIT]})
        self.assertEqual(proposal['plan']['steps'], [WAIT])
        self.assertEqual(plans.queue.snapshot()['steps'], [WAIT])
        self.assertEqual(len(proposal['discarded_steps']), 2)

    def test_conditional_illegal_phase_is_dropped_without_flattening_branch(self):
        preview = render_plan(json.dumps({'steps':[{'if':'有人','then':[{'action':'land'}, WAIT]}]}), '如果有人就等待一秒')
        self.assertEqual(preview['plan']['steps'], [{'if':'有人','then':[WAIT]}])
        accepted, _ = filter_basic_plan(preview['plan'], 'air')
        self.assertEqual(accepted['steps'], [])


if __name__ == '__main__':
    unittest.main()
