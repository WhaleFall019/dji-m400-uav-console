import json
import unittest

from planner.compact_plan import render_plan, request_plan


class PlanPreviewTests(unittest.TestCase):
    def render(self, text, *steps):
        return render_plan(json.dumps({"steps": steps}, ensure_ascii=False), text)

    def test_format_valid_plan_is_rendered_without_comparing_it_to_the_input(self):
        step = {"action": "relative_move", "params": {"direction": "right", "distance_m": 1}}
        result = self.render("后退一米", step)
        self.assertEqual(result["plan"], {"steps": [step]})
        self.assertIn("方向 右", result["command"])
        self.assertIn("距离 1 米", result["command"])
        self.assertIsNone(result["direct_action"])
        self.assertNotIn("retry", result)

    def test_renderer_preserves_nested_steps_and_conditions(self):
        loop = {"repeat": [{"action": "inspect", "target": "防护网"}], "if": "无损伤",
                "then": [{"action": "photo"}], "else": [{"action": "wait", "params": {"duration_s": 3}}]}
        result = self.render("反复检查防护网，如果完好就拍照，否则等待三秒再试", loop)
        self.assertEqual(result["plan"], {"steps": [loop]})
        self.assertEqual(result["mode"], "conditional_preview")
        self.assertIsNone(result["direct_action"])

    def test_format_and_registered_action_checks_remain(self):
        for raw in ('{', '{"steps":[],"steps":[]}', '{"before":[],"loop":{}}',
                    '{"steps":[{"action":"unknown"}]}', '{"steps":[{"repeat":[]}]}'):
            with self.subTest(raw=raw):
                result = render_plan(raw, "检查标牌")
                self.assertIsNone(result["plan"])
                self.assertTrue(result["retry"])
                self.assertIsNone(result["direct_action"])

    def test_format_retry_keeps_the_same_schema_and_exact_source_message(self):
        text = "去 B 五二检查支架"
        first = request_plan(text)
        retry = request_plan(text, "步骤格式不完整", attempt=1)
        self.assertEqual(first["response_format"], retry["response_format"])
        self.assertEqual(first["messages"][1], retry["messages"][1])
        self.assertIn("steps JSON 格式", retry["messages"][0]["content"])

    def test_plain_takeoff_and_landing_can_request_separate_confirmation(self):
        self.assertEqual(self.render("请让无人机现在起飞", {"action": "takeoff"})["direct_action"], "takeoff")
        self.assertEqual(self.render("降落", {"action": "land"})["direct_action"], "land")
        self.assertIsNone(self.render("不要起飞", {"action": "takeoff"})["direct_action"])
        self.assertIsNone(self.render("起飞并等待三秒", {"action": "takeoff"})["direct_action"])
        self.assertIsNone(self.render("后退一米", {"action": "takeoff"})["direct_action"])

    def test_different_takeoff_heights_are_previewed_and_never_offer_plain_takeoff(self):
        for height in (2, 3):
            with self.subTest(height=height):
                text = f"起飞{height}米"
                step = {"action": "takeoff", "params": {"target_height_m": height}}
                result = self.render(text, step)
                self.assertEqual(result["plan"], {"steps": [step]})
                self.assertIn(f"目标高度 {height} 米", result["command"])
                self.assertIsNone(result["direct_action"])
                self.assertIsNone(self.render(text, {"action": "takeoff"})["direct_action"])

    def test_free_text_details_and_invalid_numbers_are_rejected(self):
        steps = [
            {"action": "takeoff", "details": "三米"},
            {"action": "takeoff", "params": {"target_height_m": "3"}},
            {"action": "takeoff", "params": {"target_height_m": True}},
            {"action": "takeoff", "params": {"target_height_m": float('nan')}},
        ]
        for step in steps:
            with self.subTest(step=step):
                self.assertIsNone(self.render("起飞三米", step)["plan"])

    def test_square_with_unrequested_takeoff_or_landing_requests_regeneration(self):
        move = {"action": "relative_move", "params": {"direction": "forward", "distance_m": 2}}
        for extra in ("takeoff", "land"):
            with self.subTest(extra=extra):
                result = self.render("在空中画边长两米的正方形", move, {"action": extra})
                self.assertIsNone(result["plan"])
                self.assertTrue(result["retry"])
                self.assertIn("原话没有正面要求", result["analysis"])

    def test_requested_takeoff_and_landing_remain_in_order(self):
        steps = [{"action": "takeoff", "params": {"target_height_m": 3}},
                 {"action": "relative_move", "params": {"direction": "forward", "distance_m": 2}},
                 {"action": "land"}]
        result = self.render("起飞三米，向前两米，然后降落", *steps)
        self.assertEqual(result["plan"]["steps"], steps)
        self.assertNotIn("retry", result)

    def test_negated_completed_and_takeoff_point_mentions_do_not_authorize_phases(self):
        for text, action in (("已经起飞，在空中画正方形", "takeoff"),
                             ("不要自动起飞和降落，只向前两米", "takeoff"),
                             ("不要自动起飞和降落，只向前两米", "land"),
                             ("不要起飞、降落，只向前两米", "land"),
                             ("回到起飞点", "takeoff")):
            with self.subTest(text=text, action=action):
                result = self.render(text, {"action": action})
                self.assertIsNone(result["plan"])
                self.assertTrue(result["retry"])

    def test_explicit_landing_cannot_be_omitted_from_a_square_mission(self):
        steps = [{"action": "takeoff", "params": {"target_height_m": 3}},
                 {"action": "relative_move", "params": {"direction": "forward", "distance_m": 2}}]
        result = self.render("起飞三米，画正方形，然后降落", *steps)
        self.assertIsNone(result["plan"])
        self.assertTrue(result["retry"])
        self.assertIn("降落", result["analysis"])

    def test_nested_unrequested_landing_is_rejected(self):
        step = {"if": "电量低", "then": [{"action": "land"}]}
        self.assertIsNone(self.render("电量低时等待三秒", step)["plan"])
        self.assertEqual(self.render("如果电量低就降落", step)["plan"], {"steps": [step]})

    def test_airborne_square_keeps_missing_length_for_clarification(self):
        steps = [{"action": "relative_move", "params": {"direction": direction}}
                 for direction in ("forward", "right", "backward", "left")]
        result = self.render("在空中画一个正方形", *steps)
        self.assertEqual(result["plan"], {"steps": steps})
        self.assertNotIn("retry", result)


if __name__ == "__main__":
    unittest.main()
