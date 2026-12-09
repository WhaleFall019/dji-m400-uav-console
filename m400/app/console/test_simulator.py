import unittest
from unittest.mock import Mock, patch
from math import radians

from console.simulator import Simulator
from planner.command_params import valid_params
from ros_bridge.motion_client import goal_fields
from ros_bridge.psdk_client import BridgeError, LocalController
from ros_bridge.simulator_client import SimulationError, SimulationRunner, validate_plan
from ros_bridge.simulator_guard import SimulatorController


class SimulatorTests(unittest.TestCase):
    def test_six_body_directions_and_two_yaw_directions_reach_goal_fields(self):
        directions = {'forward':(2,0,0), 'backward':(-2,0,0), 'left':(0,2,0),
                      'right':(0,-2,0), 'up':(0,0,2), 'down':(0,0,-2)}
        for direction, vector in directions.items():
            with self.subTest(direction=direction):
                fields = goal_fields({'action':'relative_move','params':{'direction':direction,'distance_m':2}})
                self.assertEqual(tuple(fields[k] for k in ('forward_m','left_m','up_m')), vector)
        for direction, sign in (('left',1),('right',-1)):
            fields = goal_fields({'action':'rotate','params':{'direction':direction,'angle_deg':90}})
            self.assertAlmostEqual(fields['yaw_radians'], sign*radians(90))

    def test_takeoff_height_changes_the_movement_sent_to_executor(self):
        for target, climb in ((2,1),(3,2)):
            with self.subTest(target=target):
                runner = object.__new__(SimulationRunner)
                runner.steps = [{'action':'takeoff','params':{'target_height_m':target}}]
                runner.telemetry = Mock()
                runner.telemetry.vehicle_state.return_value = {'flight_state':'ground'}
                state = {'height_m':0}
                runner.guard = lambda: {'state':dict(state)}
                runner.trigger = Mock(return_value={'request_id':1})
                def auto_takeoff(*_):
                    state['height_m'] = 1
                    return dict(state)
                runner.wait_for_state = auto_takeoff
                def move(step):
                    state['height_m'] += step['params']['distance_m']
                runner.motion = Mock(side_effect=move)
                result = runner.run()
                runner.motion.assert_called_once_with({'action':'relative_move','params':{'direction':'up','distance_m':climb}})
                self.assertEqual(result['state']['height_m'],target)

    def test_direction_and_distance_are_ros_goal_values(self):
        step = {'action': 'relative_move', 'params': {'direction': 'backward', 'distance_m': 1}}
        self.assertEqual(goal_fields(step), {'forward_m': -1., 'left_m': 0., 'up_m': 0.})
        step['params']['direction'] = 'right'
        self.assertEqual(goal_fields(step), {'forward_m': 0., 'left_m': -1., 'up_m': 0.})
        self.assertEqual(goal_fields({'action': 'hover', 'params': {'duration_s': 5}}), {'duration_seconds': 5.})

    def test_no_command_is_sent_when_simulation_state_is_missing(self):
        controller = SimulatorController('/unused')
        with patch('ros_bridge.simulator_guard.simulator_state', side_effect=BridgeError('stale')):
            with patch.object(LocalController, 'queue') as queue:
                with self.assertRaises(BridgeError):
                    controller.queue('takeoff')
                queue.assert_not_called()
            with patch.object(LocalController, 'start_motion') as motion:
                with self.assertRaises(BridgeError):
                    controller.start_motion('1' * 32, 'move', (1, 0, 0))
                motion.assert_not_called()

    def test_motion_lease_is_not_renewed_after_simulation_state_is_lost(self):
        controller = SimulatorController('/unused')
        controller.sessions['1' * 32] = 'original-session'
        with patch('ros_bridge.simulator_guard.simulator_state', side_effect=BridgeError('changed')) as guard:
            with patch.object(LocalController, 'motion_status') as status:
                with self.assertRaises(BridgeError):
                    controller.motion_status('1' * 32)
                guard.assert_called_once_with('original-session')
                status.assert_not_called()

    def test_native_takeoff_failure_is_reported_before_waiting_for_height(self):
        from unittest.mock import Mock
        runner = object.__new__(SimulationRunner)
        runner.guard = Mock(return_value={'state': {'motors_running': False}})
        runner.telemetry = Mock()
        runner.telemetry.vehicle_state.return_value = {'flight_state': 'ground'}
        runner.telemetry.simulation_takeoff_status.return_value = {
            'phase': 'failed', 'sdk_code': '0x1d000000c8', 'reason': 'takeoff_rejected',
        }
        runner.telemetry.hms_events.return_value = [[0x161000F1, 0, 3]]
        with patch('ros_bridge.simulator_client.sleep') as wait:
            with self.assertRaisesRegex(SimulationError, '0x1d000000c8.*实时 HMS.*右前机臂'):
                runner.wait_for_state('air', 1)
            wait.assert_not_called()
        runner.telemetry.hms_events.side_effect = BridgeError('unavailable')
        with self.assertRaisesRegex(SimulationError, '0x1d000000c8'):
            runner.wait_for_state('air', 1)

    def test_stale_or_invalid_hms_is_not_presented_as_current(self):
        controller = LocalController('/unused')
        with patch.object(LocalController, '_request', return_value={
            'ok': True, 'current': False, 'events': [[0x161000F1, 0, 3]],
        }):
            self.assertEqual(controller.hms_events(), [])
        with patch.object(LocalController, '_request', return_value={
            'ok': True, 'current': True,
            'events': [[0x161000F1, 0, 3], [0x16463004, 0, 243], [1], ['1', 0, 3]],
        }):
            self.assertEqual(controller.hms_events(), [[0x161000F1, 0, 3]])

    def test_plan_parameters_are_stored_immutably_and_consumed_once(self):
        plan = {'steps': [{'action': 'takeoff', 'params': {'target_height_m': 2}}]}
        simulator = Simulator('/unused')
        with patch('console.simulator.simulator_state', return_value={'session_id': 'original-session'}):
            proposal = simulator.prepare(plan)
        plan['steps'][0]['params']['target_height_m'] = 3
        self.assertEqual(simulator.pending[proposal['plan_id']][0]['steps'][0]['params']['target_height_m'], 2)
        request = {'mode': 'simulation', 'confirmed': True, 'plan_id': proposal['plan_id']}
        with patch('console.simulator.simulator_state', side_effect=BridgeError('changed')):
            with patch('console.simulator.subprocess.Popen') as process:
                with self.assertRaises(BridgeError):
                    simulator.execute(request)
                process.assert_not_called()
        with self.assertRaises(SimulationError):
            simulator.execute(request)

    def test_unsupported_steps_are_rejected_before_any_plan_can_execute(self):
        for step in [
            {'action': 'relative_move'},
            {'action': 'relative_move', 'params': {'direction': 'backward', 'distance_m': -1}},
            {'action': 'takeoff', 'params': {'target_height_m': 30}},
            {'action': 'photo'},
            {'action': 'takeoff', 'details': '三米'},
            {'if': '找到目标', 'then': [{'action': 'land'}]},
        ]:
            with self.subTest(step=step), self.assertRaises(SimulationError):
                validate_plan({'steps': [{'action': 'takeoff'}, step]})
        for value in (0, True, '1', float('inf'), float('nan')):
            self.assertFalse(valid_params('hover', {'duration_s': value}))


if __name__ == '__main__':
    unittest.main()
