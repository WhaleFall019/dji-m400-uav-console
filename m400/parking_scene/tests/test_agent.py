import json
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from agent import QwenAgent, ModelDecisionError, DecisionResult
from world import ParkingWorld
from server import make_server, run_agent


class AgentTests(unittest.TestCase):
    def test_invalid_raw_vehicle_id_is_preserved_after_a07_observation(self):
        world = ParkingWorld()
        world.command('move', 'A07')
        world.tick(10)
        raw = '{"action":"move","vehicle_id":"A07","reason":"下一步去 A08"}'
        response=Mock()
        response.read.return_value=json.dumps({'choices':[{'message':{'content':raw}}]}).encode()
        response.__enter__=Mock(return_value=response);response.__exit__=Mock(return_value=False)
        with patch('agent.urlopen',return_value=response):
            with self.assertRaises(ModelDecisionError) as captured:
                QwenAgent().decide(world.model_view())
        self.assertEqual(captured.exception.raw,raw)
        schema=captured.exception.payload['response_format']['schema']
        candidates = schema['properties']['vehicle_id']['enum']
        self.assertEqual(candidates, world.model_view()['unvisited'])
        self.assertNotIn('A07', candidates)
        self.assertIn('A08', candidates)

    def test_model_health_checks_configured_alias(self):
        response=Mock()
        response.__enter__=Mock(return_value=response);response.__exit__=Mock(return_value=False)
        response.read.return_value=b'{"data":[{"id":"some-other-model"}]}'
        with patch('agent.urlopen',return_value=response):self.assertFalse(QwenAgent().health())
        response.read.return_value=b'{"data":[{"id":"qwen3-1.7b-v9"}]}'
        with patch('agent.urlopen',return_value=response):self.assertTrue(QwenAgent().health())

    def test_no_progress_stops_without_choosing_another_car_for_model(self):
        server=make_server(0)
        try:
            generation=server.world.start('苏B000007','qwen')
            server.agent=Mock()
            decision={'action':'move','vehicle_id':'A01','reason':'重复'}
            server.agent.decide.return_value=DecisionResult(decision,.1,{},json.dumps(decision),{})
            run_agent(server,generation)
            self.assertEqual(server.world.phase,'error')
            self.assertIn('连续 3 轮',server.world.feedback)
            self.assertEqual(server.agent.decide.call_count,3)
            self.assertEqual(list(server.world.observed),['A01'])
            self.assertTrue(all('error' in d for d in server.world.decisions))
        finally:server.server_close()

    def test_model_receives_exact_plate_match_and_unvisited_slots(self):
        world=ParkingWorld()
        world.start('苏B000001')
        response=Mock()
        decisions = [
            {'action': 'move', 'vehicle_id': 'B04', 'reason': '继续搜索未经过车辆'},
            {'action': 'hover', 'vehicle_id': 'B01', 'reason': '已确认目标车位'},
        ]
        response.read.side_effect = [
            json.dumps({'choices': [{'message': {'content': json.dumps(decision),
                                                'reasoning_content': 'test reasoning'}}]}).encode()
            for decision in decisions
        ]
        response.__enter__=Mock(return_value=response);response.__exit__=Mock(return_value=False)
        agent = QwenAgent()
        with patch('agent.urlopen',return_value=response):
            reply = agent.decide(world.model_view())
            world.command('move', 'B01')
            world.tick(10)
            matched_reply = agent.decide(world.model_view())
        result,payload=reply.decision,reply.payload
        self.assertEqual(result['vehicle_id'],'B04')
        content = payload['messages'][1]['content']
        user = json.loads(content)
        self.assertEqual(user['required_action'], 'move')
        self.assertIsNone(user['matched_vehicle_id'])
        self.assertIn('B01', user['unvisited'])
        self.assertNotIn('A01', user['unvisited'])
        self.assertNotIn('苏A000001', content)
        self.assertNotIn('苏B000001', content)
        matched = json.loads(matched_reply.payload['messages'][1]['content'])
        self.assertEqual(matched['required_action'], 'hover')
        self.assertEqual(matched['matched_vehicle_id'], 'B01')
        self.assertNotIn('B01', matched['unvisited'])
        self.assertNotIn('cars',user)
        self.assertEqual(payload['response_format']['schema']['properties']['action']['enum'], ['move'])
        self.assertEqual(matched_reply.payload['response_format']['schema']['properties']['action']['enum'], ['hover'])
        self.assertEqual(matched_reply.payload['response_format']['schema']['properties']['vehicle_id']['enum'], ['B01'])
        self.assertIs(payload['chat_template_kwargs']['enable_thinking'],True)
        self.assertEqual(payload['max_tokens'],2048)
        self.assertTrue(reply.thinking_used)
        self.assertEqual(json.loads(reply.raw),result)

    def test_model_failure_never_uses_a_scripted_search(self):
        server=make_server(0)
        try:
            generation=server.world.start('苏B000007','qwen')
            server.agent=Mock();server.agent.decide.side_effect=OSError('not connected')
            run_agent(server,generation)
            self.assertEqual(server.world.phase,'error')
            self.assertIsNone(server.world.motion)
            self.assertEqual(list(server.world.observed),['A01'])
        finally:server.server_close()

    def test_delayed_model_result_cannot_move_a_new_task(self):
        server=make_server(0)
        try:
            generation=server.world.start('苏B000007','qwen')
            def reset_during_inference(_):
                server.world.reset()
                decision={'action':'move','vehicle_id':'B07','reason':'旧任务'}
                return DecisionResult(decision,1,{},json.dumps(decision),{})
            server.agent=Mock();server.agent.decide.side_effect=reset_during_inference
            run_agent(server,generation)
            self.assertIsNone(server.world.motion)
            self.assertEqual(server.world.decisions,[])
        finally:server.server_close()


if __name__=='__main__':unittest.main()
