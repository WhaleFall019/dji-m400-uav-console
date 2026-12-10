import json
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

from console.flight_plans import FlightPlans
from console.sequence_queue import SequenceQueue, collect_sequence
from ros_bridge.flight_client import FlightRunner
from ros_bridge.simulator_client import SimulationError


class FusedHeightTests(unittest.TestCase):
    def test_preflight_origin_uses_fresh_fused_altitude(self):
        plans = FlightPlans(Mock(), Mock(), '/unused')
        native = Mock()
        native.vehicle_state.return_value = {'telemetry_ready':True,'altitude_fused_m':128.5}
        with patch('console.flight_plans.LocalController',return_value=native):
            self.assertEqual(plans.altitude(),128.5)
        native._request.assert_not_called()

    def test_origin_does_not_fall_back_to_gps_or_stale_altitude(self):
        plans = FlightPlans(Mock(), Mock(), '/unused')
        for state in ({'telemetry_ready':False,'altitude_fused_m':100},
                      {'telemetry_ready':True},
                      {'telemetry_ready':True,'altitude_fused_m':float('nan')}):
            with patch('console.flight_plans.LocalController') as cls:
                cls.return_value.vehicle_state.return_value = state
                with self.assertRaises(SimulationError):plans.altitude()

    def test_in_flight_height_uses_the_same_origin_and_source(self):
        runner = object.__new__(FlightRunner)
        runner.cancelled=False;runner.origin=100
        runner.telemetry=Mock()
        runner.telemetry.vehicle_state.return_value = {
            'sdk_ready':True,'telemetry_ready':True,'read_only':False,
            'altitude_fused_m':102.25,'flight_state':'air'}
        with patch('ros_bridge.flight_client.LocalController') as gps:
            state=runner.guard()['state']
            gps.assert_not_called()
        self.assertEqual(state['height_m'],2.25)
        self.assertTrue(state['flying'])

    def test_bad_in_flight_altitude_aborts_instead_of_reporting_completion(self):
        runner=object.__new__(FlightRunner);runner.cancelled=False;runner.origin=100;runner.telemetry=Mock()
        for value in (None,True,'102',float('inf'),float('nan')):
            runner.telemetry.vehicle_state.return_value = {
                'sdk_ready':True,'telemetry_ready':True,'read_only':False,
                'altitude_fused_m':value,'flight_state':'air'}
            with self.assertRaises(SimulationError):runner.guard()

    def test_executor_stage_reaches_queue_before_action_completion(self):
        queue=SequenceQueue();queue.set({'steps':[{'action':'takeoff'}]},active=True)
        script='import sys; sys.stdin.read(); print(\'BASIC_STAGE {"index":0,"stage":"target_height"}\',file=sys.stderr); print("{}")'
        process=subprocess.Popen([sys.executable,'-c',script],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        output,errors=collect_sequence(process,{},queue,3)
        self.assertEqual(json.loads(output),{})
        self.assertEqual(errors,'')
        self.assertEqual(queue.snapshot()['stage'],'target_height')
        queue.advance(0)
        self.assertIsNone(queue.snapshot()['stage'])


if __name__ == '__main__':unittest.main()
