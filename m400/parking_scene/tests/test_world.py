import json
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from world import ParkingWorld, LOTS, normalize_plate


def settle(world, limit=2000):
    for _ in range(limit):
        world.tick(.1)
        if not world.motion and not world.hold:return
    raise AssertionError('motion did not finish')


class WorldTests(unittest.TestCase):
    def test_each_lot_has_three_four_three_and_empty_corners(self):
        world=ParkingWorld()
        self.assertEqual(len(world.cars),20)
        for lot in LOTS:
            cars=[c for c in world.cars if c['lot']==lot['id']]
            self.assertEqual([sum(c['side']==s for c in cars) for s in ('top','left','bottom')],[3,4,3])
            for x,z in ((0,-12),(0,12),(26,-12),(26,12)):
                self.assertFalse(any(c['x']==lot['x']+x and c['z']==z for c in cars))
            self.assertEqual({c['plate'] for c in cars},{f"苏{lot['id']}{n:06d}" for n in range(1,11)})

    def test_start_observes_only_a01_and_model_does_not_receive_hidden_plates(self):
        world=ParkingWorld(seed=41)
        self.assertEqual(list(world.observed),['A01'])
        self.assertEqual(world.observed['A01']['plate'],'苏A000001')
        model=world.model_view()
        self.assertEqual(len(model['map']),20)
        serialized=json.dumps(model,ensure_ascii=False)
        for car in world.cars:
            if car['id']!='A01' and car['plate']!=world.goal:self.assertNotIn(car['plate'],serialized)

    def test_pass_over_records_intermediate_cars_without_scan_action(self):
        world=ParkingWorld()
        world.command('move','A03');world.tick(10)
        self.assertEqual(set(world.observed),{'A01','A02','A03'})
        before=len(world.events)
        for _ in range(20):world.tick(.1)
        self.assertEqual(len(world.events),before)

    def test_hover_needs_observed_vehicle_and_correct_plate(self):
        world=ParkingWorld()
        world.start('苏B000007')
        with self.assertRaises(ValueError):world.command('hover','B07')
        world.command('hover','A01');settle(world)
        self.assertFalse(world.verdict['success'])
        self.assertEqual(world.phase,'running')
        world.command('move','B07');settle(world)
        self.assertNotEqual(world.phase,'succeeded')
        world.command('hover','B07')
        for _ in range(1000):
            world.tick(.1)
            if not world.motion:break
        self.assertNotEqual(world.phase,'succeeded')
        settle(world)
        self.assertEqual(world.phase,'succeeded')
        self.assertEqual(world.verdict['plate'],'苏B000007')
        self.assertGreaterEqual(world.verdict['stable_seconds'],3)

    def test_stop_and_reset_invalidate_late_agent_actions(self):
        world=ParkingWorld()
        generation=world.start('苏A000002','qwen')
        world.command('move','B09',generation);world.tick(.2);world.stop()
        with self.assertRaises(ValueError):world.command('move','B09',generation)
        pose=dict(world.pose);world.tick(3)
        self.assertEqual(world.pose,pose)

    def test_shuffle_preserves_lot_ranges_and_start_but_breaks_slot_mapping(self):
        world=ParkingWorld(seed=2026)
        self.assertEqual(world.car('A01')['plate'],'苏A000001')
        self.assertTrue(any(c['plate']!=f"苏B{int(c['id'][1:]):06d}" for c in world.cars if c['lot']=='B'))
        other=ParkingWorld(seed=2026)
        self.assertEqual(world.cars,other.cars)

    def test_cannot_report_absence_before_search_or_when_target_observed(self):
        world=ParkingWorld();world.start('苏C000001')
        with self.assertRaises(ValueError):world.command('not_found')
        for car in world.cars:
            world.command('move',car['id']);settle(world)
        world.command('not_found')
        self.assertEqual(world.phase,'not_found')
        self.assertTrue(world.verdict['correct_absence'])

    def test_all_twenty_valid_targets_reach_correct_independent_verdict(self):
        # Explicit test driver, not the production decision policy.
        for car_id in [f'{lot}{n:02d}' for lot in 'AB' for n in range(1,11)]:
            with self.subTest(car=car_id):
                world=ParkingWorld(seed=88)
                world.start(world.car(car_id)['plate'])
                world.command('move',car_id);settle(world)
                world.command('hover',car_id);settle(world)
                self.assertTrue(world.verdict['success'])
                self.assertEqual(world.verdict['vehicle_id'],car_id)

    def test_plate_keeps_all_leading_zeroes(self):
        self.assertEqual(normalize_plate(' 苏b000007 '),'苏B000007')
        with self.assertRaises(ValueError):normalize_plate('苏B7')

    def test_completed_task_clock_stops_and_distance_is_per_task(self):
        world=ParkingWorld();world.start('苏A000001')
        world.command('hover','A01');settle(world)
        elapsed=world.snapshot()['metrics']['elapsed_s']
        world.tick(5)
        self.assertEqual(world.snapshot()['metrics']['elapsed_s'],elapsed)
        world.start('苏A000002')
        self.assertEqual(world.snapshot()['metrics']['task_distance_m'],0)


if __name__=='__main__':unittest.main()
