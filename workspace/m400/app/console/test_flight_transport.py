import threading
import unittest
import json
import subprocess
import sys
from concurrent.futures import Future
from time import monotonic
from unittest.mock import Mock, patch

from console.flight_plans import FlightPlans
from console.radio_requests import RadioRequests
from ros_bridge.flight_client import FlightRunner
from ros_bridge.simulator_client import SimulationError
from console.sequence_queue import SequenceQueue, collect_sequence
from console.emergency_landing import EmergencyLanding
from planner.compact_plan import render_plan


class FlightTransportTests(unittest.TestCase):
    def test_upload_replies_survive_long_recognition_and_live_retry_polling(self):
        for operation, age in (('chunk',.1),('finish',6)):
            with self.subTest(operation=operation):
                transport = RadioRequests()
                body = {'op':operation,'upload_id':'example'}
                request = {'id':'c'*32,'path':'/api/m400/record/upload','body':body}
                finished = Future()
                finished.set_result((200,{'offset':4096}))
                now = monotonic()
                signature = json.dumps((request['path'],body),sort_keys=True)
                transport.jobs[request['id']] = [now-10,signature,finished,now-age,request['path']]
                with patch.object(transport,'forward') as dispatch:
                    self.assertEqual(transport.request(request)['body'],{'offset':4096})
                    dispatch.assert_not_called()

    def test_landing_gate_blocks_new_microphone_session(self):
        from console.radio_recording import RadioRecording
        recording = RadioRecording(Mock(), Mock(), threading.Lock(), blocked=lambda: True)
        with patch('console.radio_recording.Listener') as listener:
            with self.assertRaisesRegex(ValueError, '停止并降落'):
                recording.start()
            listener.assert_not_called()

    def test_landing_gate_is_checked_when_flight_process_starts(self):
        simulator = Mock()
        simulator.status.return_value = {'ready':False}
        state = Mock(return_value={'ready':True,'flight_state':'ground','bench_queue':{}})
        plans = FlightPlans(state, simulator, '/unused', blocked=lambda: True)
        proposal = plans.prepare({'steps':[{'action':'takeoff'}]})
        with patch.object(plans, 'altitude', return_value=0):
            with patch('console.flight_plans.subprocess.Popen') as process:
                with self.assertRaisesRegex(SimulationError, '停止并降落'):
                    plans.execute({'mode':'flight','confirmed':True,'plan_id':proposal['plan_id']})
                process.assert_not_called()

    def test_landing_gate_is_checked_when_simulator_process_starts(self):
        from console.simulator import Simulator
        plans = Simulator('/unused', blocked=lambda: True)
        with patch('console.simulator.simulator_state', return_value={'session_id':'session'}):
            proposal = plans.prepare({'steps':[{'action':'takeoff'}]})
            with patch('console.simulator.subprocess.Popen') as process:
                with self.assertRaisesRegex(SimulationError, '停止并降落'):
                    plans.execute({'mode':'simulation','confirmed':True,'plan_id':proposal['plan_id']})
                process.assert_not_called()

    def test_stopping_during_preparation_prevents_process_launch(self):
        simulator = Mock()
        simulator.status.return_value = {'ready':False}
        state = Mock(return_value={'ready':True,'flight_state':'ground','bench_queue':{}})
        plans = FlightPlans(state, simulator, '/unused')
        proposal = plans.prepare({'steps':[{'action':'takeoff'}]})
        def cancel_before_launch():
            plans.stop()
            return 0
        with patch.object(plans,'altitude',side_effect=cancel_before_launch):
            with patch('console.flight_plans.subprocess.Popen') as process:
                with self.assertRaisesRegex(SimulationError, '已停止'):
                    plans.execute({'mode':'flight','confirmed':True,'plan_id':proposal['plan_id']})
                process.assert_not_called()

    def test_old_link_timeout_cannot_cancel_new_flight(self):
        plans = FlightPlans(Mock(), Mock(), '/unused')
        plans.current_id = 'new-plan'
        plans.active = True
        self.assertEqual(plans.stop('old-plan'), {'stopped':False})
        self.assertTrue(plans.active)
        self.assertFalse(plans.cancelled)

    def test_emergency_request_bypasses_busy_normal_requests(self):
        transport = RadioRequests()
        now = monotonic()
        transport.jobs = {str(i):[now,'unused',Future(),now,'/api/plan'] for i in range(6)}
        with patch.object(transport,'forward',return_value=(200,{'queued':True})) as dispatch:
            request = {'id':'b'*32,'path':'/api/m400/emergency-land','body':{'mode':'flight'}}
            transport.request(request)
            transport.jobs[request['id']][2].result(timeout=2)
            response = transport.request(request)
            self.assertEqual(response['status'],200)
            dispatch.assert_called_once()

    def test_priority_gate_is_active_before_canceling_tasks(self):
        controller = Mock()
        controller._request.return_value = {'queued':True}
        landing = EmergencyLanding(controller)
        def check_gate():
            self.assertTrue(landing.snapshot()['active'])
        with patch('console.emergency_landing.Thread'):
            landing.start(check_gate)

    def test_priority_landing_confirms_touchdown_after_low_hover(self):
        controller = Mock()
        controller.vehicle_state.side_effect = [
            {'flight_state':'air','height_fusion_m':0.5}, {'flight_state':'ground'}]
        landing = EmergencyLanding(controller)
        with patch('console.emergency_landing.sleep'):
            landing.monitor()
        controller.queue.assert_called_once_with('confirm_landing')
        self.assertEqual(landing.snapshot()['phase'], 'landed')

    def test_missing_parameters_are_discarded_and_complete_actions_remain(self):
        plan = {'steps':[{'action':'relative_move','params':{'direction':'forward','distance_m':10}},
                         {'action':'rotate','params':{'direction':'right'}},
                         {'action':'relative_move','params':{'direction':'forward'}}]}
        result = render_plan(json.dumps(plan), '向前飞行10m然后向右转然后向前飞行')
        self.assertEqual(result['plan'], plan)
        plans = FlightPlans(Mock(return_value={'flight_state':'air'}), Mock(), '/unused')
        prepared = plans.prepare(plan)
        self.assertEqual(prepared['plan']['steps'], plan['steps'][:1])
        self.assertEqual(len(prepared['discarded_steps']), 2)
        self.assertEqual(plans.queue.snapshot()['steps'], plan['steps'][:1])

    def test_queue_progress_follows_executor_completions(self):
        queue = SequenceQueue()
        plan = {'steps':[{'action':'wait','params':{'duration_s':1}}]}
        queue.set(plan, active=True)
        script = 'import sys; sys.stdin.read(); print("BASIC_STEP_DONE 0",file=sys.stderr); print("{}")'
        process = subprocess.Popen([sys.executable,'-c',script], stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        output, errors = collect_sequence(process, plan, queue, 3)
        self.assertEqual(json.loads(output), {})
        self.assertEqual(queue.snapshot()['index'], 1)
        self.assertEqual(errors, '')

    def test_typed_takeoff_parameters_reach_real_executor(self):
        simulator = Mock()
        simulator.status.return_value = {'ready':False}
        state = Mock(return_value={'ready':True,'flight_state':'ground','bench_queue':{'current':None,'pending':[]}})
        plans = FlightPlans(state, simulator, sys.executable)
        plan = {'steps':[{'action':'takeoff','params':{'target_height_m':2}}]}
        prepared = plans.prepare(plan)
        result = {'succeeded':True,'completed':plan['steps']}
        process = Mock(returncode=0)
        with patch.object(plans,'altitude',return_value=10), patch('console.flight_plans.subprocess.Popen',return_value=process) as spawn:
            with patch('console.flight_plans.collect_sequence',return_value=(json.dumps(result),'')) as collect:
                plans.execute({'mode':'flight','confirmed':True,'plan_id':prepared['plan_id']})
        self.assertIn('ros_bridge.flight_client', spawn.call_args.args[0])
        self.assertEqual(collect.call_args.args[1], {'plan':plan,'origin_altitude_m':10})

    def test_direction_routes_to_aircraft_endpoint(self):
        runner = object.__new__(FlightRunner)
        self.assertEqual(runner.motion_endpoint('relative_move'), '/m4e/relative_move')
        self.assertEqual(runner.motion_endpoint('hover'), '/m4e/hover')

    def test_confirmed_plan_is_immutable_and_consumed_once(self):
        simulator = Mock()
        simulator.status.return_value = {'ready': True}
        plans = FlightPlans(Mock(), simulator, '/unused')
        plan = {'steps':[{'action':'takeoff', 'params':{'target_height_m':2}}]}
        prepared = plans.prepare(plan)
        plan['steps'][0]['params']['target_height_m'] = 7
        self.assertEqual(plans.pending[prepared['plan_id']][0]['steps'][0]['params']['target_height_m'], 2)
        request = {'mode':'flight','confirmed':True,'plan_id':prepared['plan_id']}
        with patch('console.flight_plans.subprocess.Popen') as process:
            with self.assertRaisesRegex(SimulationError, 'Assistant 2'):
                plans.execute(request)
            process.assert_not_called()
        with self.assertRaisesRegex(SimulationError, '已使用'):
            plans.execute(request)

    def test_repeated_radio_poll_does_not_repeat_execution(self):
        transport = RadioRequests()
        request = {'id':'a'*32, 'path':'/api/m400/flight/execute', 'body':{'plan_id':'example'}}
        finished = threading.Event()
        def execute(path, body):
            finished.wait(1)
            return 200, {'succeeded':True}
        with patch.object(transport, 'forward', side_effect=execute) as dispatch:
            self.assertFalse(transport.request(request)['done'])
            self.assertFalse(transport.request(request)['done'])
            finished.set()
            transport.jobs[request['id']][2].result(timeout=2)
            result = transport.request(request)
            self.assertEqual(result['body'], {'succeeded':True})
            self.assertEqual(dispatch.call_count, 1)
            with self.assertRaises(ValueError):
                transport.request({**request, 'body':{'plan_id':'other'}})

    def test_unsupported_command_cannot_reach_radio_gateway(self):
        transport = RadioRequests()
        with patch.object(transport, 'forward') as dispatch:
            with self.assertRaises(ValueError):
                transport.request({'id':'a'*32,'path':'/shell','body':{}})
            dispatch.assert_not_called()


if __name__ == '__main__':
    unittest.main()
