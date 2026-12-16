import json
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


def engine(width=5, height=3, **options):
    config = SimulationConfig(drone_count=1, arrival_rate=0, planning_horizon=24,
                              queue_limit=4, max_wait=None)
    starts = options.pop('starts', [(0, 0, 0)])
    altitude = options.pop('max_altitude_m', 1)
    return UrbanSimulationEngine(UrbanScene(width, height), config, starts=starts,
                                 max_altitude_m=altitude, **options)


class EngineObstacleScheduleTests(unittest.TestCase):
    def test_future_obstacle_on_path_is_avoided_before_it_applies(self):
        e = engine(5, 3)
        e.add_order((0, 0, 0), (4, 0, 0))
        e.schedule_obstacles([{'effective_tick': 2, 'add': [(2, 0, 0)]}])
        for _ in range(2):
            e.step()
        self.assertEqual(e.tick, 2)
        self.assertNotEqual(e.drones[0].position, (2, 0, 0))
        self.assertNotIn((2, 0, 0), e._blocked)
        # The event becomes active at the start of the step beginning at tick 2.
        e.step()
        self.assertEqual(e.tick, 3)
        self.assertIn((2, 0, 0), e._blocked)
        self.assertTrue(any(r['type'] == 'obstacles_updated' and
                            r.get('effective_tick') == 2 for r in e.event_log))
        self.assertFalse(any(r['type'] == 'obstacles_rejected' for r in e.event_log))
        for _ in range(30):
            if e.result()['completed_tasks'] == 1:
                break
            e.step()
        self.assertEqual(e.result()['completed_tasks'], 1)
        self.assertNotEqual(e.drones[0].trail[2], (2, 0, 0))
        result = e.result()
        for key in ('collisions', 'vertex_conflicts', 'edge_conflicts',
                    'separation_conflicts', 'safety_holds'):
            self.assertEqual(result[key], 0, key)

    def test_scheduled_removal_allows_later_passage(self):
        e = engine(5, 1)
        e.add_order((0, 0, 0), (4, 0, 0))
        e.schedule_obstacles([
            {'effective_tick': 1, 'add': [(2, 0, 0)]},
            {'effective_tick': 5, 'remove': [(2, 0, 0)]},
        ])
        e.step()
        self.assertEqual(e.tick, 1)
        self.assertNotIn((2, 0, 0), e._blocked)
        e.step()
        self.assertEqual(e.tick, 2)
        self.assertIn((2, 0, 0), e._blocked)
        for _ in range(5):
            e.step()
        self.assertEqual(e.tick, 7)
        self.assertNotIn((2, 0, 0), e._blocked)
        self.assertEqual(e.drones[0].trail[5], (2, 0, 0))
        self.assertEqual(e.result()['completed_tasks'], 1)
        self.assertFalse(any(r['type'] == 'obstacles_rejected' for r in e.event_log))
        self.assertEqual([r['effective_tick'] for r in e.event_log
                          if r['type'] == 'obstacles_updated'], [1, 5])

    def test_schedule_input_validation_is_atomic(self):
        e = engine(5, 3)
        invalid = [
            [],
            'not-a-list',
            5,
            [{}],
            [{'effective_tick': 0}],
            [{'effective_tick': -1, 'add': [(1, 0, 0)]}],
            [{'effective_tick': 1.0}],
            [{'effective_tick': True}],
            [{'effective_tick': 1, 'add': [(9, 0, 0)]}],
            [{'effective_tick': 1, 'remove': [(9, 0, 0)]}],
            [{'effective_tick': 1, 'add': [(0, 0)]}],
            [{'effective_tick': 1, 'add': [(0, 0, 0.0)]}],
            [{'effective_tick': 1, 'add': 'bad'}],
            [{'effective_tick': 1, 'add': 5}],
        ]
        for events in invalid:
            with self.subTest(events=events):
                with self.assertRaises(ValueError):
                    e.schedule_obstacles(events)
        self.assertEqual(e.session_log['inputs'], [])
        e.step()
        with self.assertRaises(ValueError):
            e.schedule_obstacles([{'effective_tick': e.tick, 'add': [(1, 0, 0)]}])

    def test_schedule_replay_reproduces_events_and_final_state(self):
        e = engine(5, 1)
        e.add_order((0, 0, 0), (4, 0, 0))
        e.schedule_obstacles([
            {'effective_tick': 2, 'add': [(2, 0, 0)]},
            {'effective_tick': 6, 'remove': [(2, 0, 0)]},
        ])
        for _ in range(3):
            e.step()
        self.assertEqual(e.tick, 3)
        self.assertIn((2, 0, 0), e._blocked)
        self.assertEqual(e.snapshot()['scheduled_obstacles'],
                         [dict(effective_tick=6, add=[], remove=[[2, 0, 0]])])
        log = json.loads(json.dumps(e.session_log))
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(e.snapshot(include_trails=True), clone.snapshot(include_trails=True))
        self.assertEqual(e.event_log, clone.event_log)
        for _ in range(10):
            e.step()
            clone.step()
        self.assertEqual(e.result()['completed_tasks'], 1)
        self.assertEqual(e.snapshot(include_trails=True), clone.snapshot(include_trails=True))
        self.assertEqual(e.event_log, clone.event_log)

    def test_occupied_scheduled_addition_is_rejected(self):
        e = engine(5, 3)
        e.schedule_obstacles([{'effective_tick': 2, 'add': [(0, 0, 0)]}])
        e.step()
        e.step()
        self.assertEqual(e.drones[0].position, (0, 0, 0))
        e.step()
        self.assertNotIn((0, 0, 0), e._blocked)
        rejected = [r for r in e.event_log if r['type'] == 'obstacles_rejected']
        self.assertEqual(rejected[-1]['reason'], 'occupied_by_drone')
        self.assertEqual(rejected[-1]['effective_tick'], 2)


class ServiceObstacleScheduleTests(unittest.TestCase):
    def setUp(self):
        self.server = create_server(SimulationConfig(drone_count=1, queue_limit=4),
                                    mode='3d', urban_scene=UrbanScene(7, 6),
                                    starts=[(0, 0, 0)], clock_hz=30, max_altitude_m=5)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f'http://127.0.0.1:{self.server.server_port}'

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(2)
        self.assertFalse(self.server.clock_thread.is_alive())

    def request(self, path, body=None, headers=None):
        request = Request(self.base + path,
                          data=None if body is None else json.dumps(body).encode(),
                          headers=headers or {'Content-Type': 'application/json'})
        with urlopen(request, timeout=5) as response:
            return response.status, json.loads(response.read())

    def test_effective_tick_schedules_obstacle_at_future_step(self):
        status, body = self.request('/api/obstacles',
                                    {'add': [[6, 5, 1]], 'effective_tick': 2})
        self.assertEqual(status, 202)
        self.assertEqual(body['status'], 'obstacle_schedule_queued')
        self.assertEqual(body['effective_tick'], 2)
        self.assertEqual(body['tick_received'], 0)
        _, state = self.request('/api/state')
        self.assertEqual(state['tick'], 0)
        self.assertNotIn([6, 5, 1], state['obstacles'])
        self.assertEqual(state['scheduled_obstacles'], [])
        self.request('/api/control', {'action': 'step'})
        _, state = self.request('/api/state')
        self.assertEqual(state['tick'], 1)
        self.assertEqual(state['scheduled_obstacles'],
                         [dict(effective_tick=2, add=[[6, 5, 1]], remove=[])])
        self.request('/api/control', {'action': 'step'})
        _, state = self.request('/api/state')
        self.assertEqual(state['tick'], 2)
        self.assertNotIn([6, 5, 1], state['obstacles'])
        self.request('/api/control', {'action': 'step'})
        _, state = self.request('/api/state')
        self.assertEqual(state['tick'], 3)
        self.assertIn([6, 5, 1], state['obstacles'])
        self.assertEqual(state['scheduled_obstacles'], [])
        _, events = self.request('/api/events?after=0')
        self.assertTrue(any(e['type'] == 'obstacles_scheduled' for e in events['events']))
        self.assertTrue(any(e['type'] == 'obstacles_updated' and
                            e.get('effective_tick') == 2 for e in events['events']))

    def test_invalid_effective_tick_and_legacy_payload(self):
        for value in ('2', 0, -1, True, 1.5):
            with self.subTest(value=value):
                with self.assertRaises(HTTPError) as error:
                    self.request('/api/obstacles', {'add': [[6, 5, 1]], 'effective_tick': value})
                self.assertEqual(error.exception.code, 400)
        _, session = self.request('/api/session')
        self.assertEqual(session['inputs'], [])
        status, body = self.request('/api/obstacles', {'add': [[6, 5, 1]]})
        self.assertEqual(status, 202)
        self.assertEqual(body['status'], 'obstacles_queued')
        self.assertEqual(body['effective_tick'], 0)
        self.request('/api/control', {'action': 'step'})
        _, state = self.request('/api/state')
        self.assertIn([6, 5, 1], state['obstacles'])


if __name__ == '__main__':
    unittest.main()
