"""HTTP integration checks for the opt-in continuous-map service mode."""
import json
import math
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


START = (0.37, 0.41, 1.13)
DESTINATION = (2.37, 0.41, 1.13)


class ServiceContinuousTests(unittest.TestCase):
    def setUp(self):
        self.servers = []
        self.server = None
        self.base = None

    def tearDown(self):
        for server, thread in self.servers:
            server.shutdown()
            server.server_close()
            thread.join(2)
            self.assertFalse(server.clock_thread.is_alive())
        self.servers.clear()

    def start_server(self, *, drone_count=1, queue_limit=8, solver='python', **options):
        options.setdefault('mode', '3d')
        map_mode = options.setdefault('map_mode', 'continuous')
        options.setdefault('urban_scene', UrbanScene(10, 6))
        options.setdefault('clock_hz', 30)
        if map_mode == 'continuous':
            options.setdefault('starts', [START])
            options.setdefault('max_altitude_m', 5)
            options.setdefault('planner_sample_count', 32)
        config = SimulationConfig(drone_count=drone_count, queue_limit=queue_limit,
                                  solver=solver)
        server = create_server(config, **options)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.servers.append((server, thread))
        self.server = server
        self.base = f'http://127.0.0.1:{server.server_port}'
        return server, self.base

    def request(self, path, body=None, headers=None, base=None):
        request = Request((base or self.base) + path,
                          data=None if body is None else json.dumps(body).encode(),
                          headers=headers or {'Content-Type': 'application/json'})
        with urlopen(request, timeout=10) as response:
            return json.loads(response.read())

    def test_state_mode_scene_and_continuous_world_positions(self):
        self.start_server()
        state = self.request('/api/state')
        self.assertEqual(state['mode'], '3d')
        self.assertEqual(state['map_mode'], 'continuous')
        self.assertEqual(state['urban_scene']['width'], 10)
        self.assertNotIn('grid', state)
        self.assertEqual(state['obstacles'], [])
        self.assertEqual(state['scheduled_obstacles'], [])
        drone = state['drones'][0]
        self.assertEqual(drone['position'], list(START))
        self.assertEqual(drone['world_position'], list(START))
        self.assertTrue(all(isinstance(value, float)
                            for value in drone['world_position']))
        self.assertIsInstance(drone['world_path'], list)
        self.assertEqual(state['planner']['coordinate_space'], 'world_m')
        self.assertNotIn('voxel_size_m', state['planner'])
        self.assertIsInstance(self.server.engine, ContinuousUrbanSimulationEngine)
        self.assertNotIn('urban_scene', self.request('/api/state?include_scene=0'))

    def test_order_lifecycle_uses_continuous_coordinates(self):
        self.start_server()
        accepted = self.request('/api/orders', {
            'origin': list(START), 'destination': list(DESTINATION), 'reward': 4.5})
        self.assertEqual(accepted['status'], 'queued')
        self.assertEqual(accepted['task_id'], 0)
        state = None
        for _ in range(20):
            state = self.request('/api/control', {'action': 'step', 'ticks': 1})['state']
            if state['orders'] and state['orders'][0]['status'] == 'completed':
                break
        self.assertEqual(state['orders'][0]['status'], 'completed')
        self.assertEqual(state['orders'][0]['origin'], list(START))
        self.assertEqual(state['orders'][0]['destination'], list(DESTINATION))
        drone = state['drones'][0]
        self.assertEqual(drone['position'], drone['world_position'])
        self.assertEqual(drone['world_position'], list(DESTINATION))
        self.assertTrue(any(not float(value).is_integer()
                            for value in drone['world_position']))
        self.assertNotIn('grid', state)

    def test_quote_endpoint_manual_and_automatic(self):
        self.start_server()
        with self.assertRaises(HTTPError) as error:
            self.request('/api/quote', {'origin': list(START),
                                        'destination': list(DESTINATION)})
        self.assertEqual(error.exception.code, 409)
        payload = json.loads(error.exception.read())
        self.assertTrue(payload['manual'])
        self.assertEqual(payload['code'], 'pricing_manual')
        self.assertAlmostEqual(payload['delivery_distance_m'], 2.0, places=9)
        self.start_server(pricing_model='ride_hailing', pricing_base_fare=2.0,
                          pricing_per_meter=0.5, pricing_weight_fee_per_kg=1.0,
                          pricing_priority_surcharge=0.1)
        quote = self.request('/api/quote', {
            'origin': list(START), 'destination': list(DESTINATION),
            'weight_kg': 2.0, 'priority': 3})
        expected = (2.0 + 0.5 * 2.0 + 1.0 * 2.0) * (1 + 0.1 * 3)
        self.assertEqual(quote['pricing_model'], 'ride_hailing')
        self.assertFalse(quote['manual'])
        self.assertAlmostEqual(quote['delivery_distance_m'], 2.0, places=9)
        self.assertAlmostEqual(quote['reward'], expected, places=9)

    def test_invalid_continuous_coordinates_are_rejected(self):
        self.start_server()
        for body in (
                {'origin': [0, 0], 'destination': list(DESTINATION)},
                {'origin': [0, 0, 0, 0], 'destination': list(DESTINATION)},
                {'origin': [0, 0, '1'], 'destination': list(DESTINATION)},
                {'origin': [True, 0, 0], 'destination': list(DESTINATION)},
                {'origin': list(START), 'destination': [50.0, 0.0, 0.0]},
                {'origin': list(START), 'destination': [-1.0, 0.0, 0.0]}):
            with self.subTest(body=body):
                with self.assertRaises(HTTPError) as error:
                    self.request('/api/orders', body)
                self.assertEqual(error.exception.code, 400)
        with self.assertRaises(HTTPError) as error:
            self.request('/api/quote', {'origin': [0, 0],
                                        'destination': list(DESTINATION)})
        self.assertEqual(error.exception.code, 400)
        self.assertEqual(self.request('/api/state')['summary']['generated_tasks'], 0)

    def test_cancel_step_reset_and_session_log(self):
        server, _ = self.start_server()
        self.request('/api/orders', {'origin': list(START),
                                     'destination': list(DESTINATION), 'task_id': 7})
        session = self.request('/api/session')
        self.assertEqual(session['mode'], 'continuous_3d')
        self.assertEqual(session['schema_version'], 1)
        self.assertEqual(session['options']['tick_seconds'], 1.0)
        self.assertEqual(session['inputs'][0]['origin'], list(START))
        cancelled = self.request('/api/orders/7/cancel', {'reason': 'test'})
        self.assertEqual(cancelled['status'], 'cancellation_queued')
        self.assertEqual(cancelled['task_id'], 7)
        state = self.request('/api/control', {'action': 'step'})['state']
        self.assertEqual(state['orders'][0]['status'], 'cancelled')
        self.assertEqual(state['tick'], 1)
        self.assertEqual(state['map_mode'], 'continuous')
        old_engine = server.engine
        reset = self.request('/api/control', {'action': 'reset'})
        self.assertTrue(reset['paused'])
        self.assertEqual(reset['state']['tick'], 0)
        self.assertEqual(reset['state']['map_mode'], 'continuous')
        self.assertEqual(reset['state']['motion_frames'], [])
        self.assertIsNot(server.engine, old_engine)
        self.assertIsInstance(server.engine, ContinuousUrbanSimulationEngine)

    def test_events_and_sse_include_continuous_state(self):
        self.start_server()
        self.request('/api/orders', {'origin': list(START),
                                     'destination': list(DESTINATION)})
        self.request('/api/control', {'action': 'step'})
        events = self.request('/api/events?after=0')
        self.assertTrue(events['events'])
        self.assertIn('tick_completed',
                      [event['type'] for event in events['events']])
        with urlopen(self.base + '/api/stream') as response:
            self.assertEqual(response.headers.get_content_type(), 'text/event-stream')
            stream = response.read().decode()
        self.assertIn('event: simulation', stream)
        batches = [json.loads(line[6:]) for line in stream.splitlines()
                   if line.startswith('data: ') and '"next_after"' in line]
        self.assertEqual(len(batches), 1)
        self.assertEqual(batches[0]['state']['map_mode'], 'continuous')
        self.request('/api/control', {'action': 'reset'})
        self.assertTrue(self.request('/api/events?epoch=1&after=999')['reset'])

    def test_continuous_rejects_voxel_only_endpoints_and_obstacle_shapes(self):
        self.start_server()
        for path, body in (
                ('/api/obstacles', {'add': [[0, 0, 1]]}),
                ('/api/obstacles', {'add': [{'min': [1, 0, 0],
                                              'max': [2, 1, 1]}]}),
                ('/api/urban/plan', {'start': [0, 0, 0], 'goal': [1, 0, 0]}),
                ('/api/urban/fleet-plan',
                 {'requests': [{'start': [0, 0, 0], 'goal': [1, 0, 0]}]})):
            with self.subTest(path=path):
                with self.assertRaises(HTTPError) as error:
                    self.request(path, body)
                self.assertEqual(error.exception.code, 400)
                message = json.loads(error.exception.read())['error']
                if path == '/api/obstacles':
                    self.assertIn('obstacle', message.lower())
                else:
                    self.assertIn('continuous', message)
        # An empty continuous obstacle update is a valid queued no-op.
        noop = self.request('/api/obstacles', {'add': [], 'remove': []})
        self.assertEqual(noop['status'], 'obstacles_queued')
        state = self.request('/api/state')
        self.assertEqual(state['obstacles'], [])
        self.assertEqual(state['scheduled_obstacles'], [])

    def test_creation_rejects_unsupported_combinations(self):
        config = SimulationConfig(drone_count=1)
        with self.assertRaises(ValueError) as error:
            create_server(config, grid=Grid(5, 5), mode='2d', map_mode='continuous')
        self.assertIn('continuous', str(error.exception))
        with self.assertRaises(ValueError):
            create_server(config, grid=Grid(5, 5), mode='2d', map_mode='bogus')
        for options in (
                {'fleet_planner': 'prioritized_astar'},
                {'admission_policy': 'none'},
                {'voxel_size_m': 2},
                {'collision_model': 'bogus'}):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    create_server(config, mode='3d', map_mode='continuous',
                                  urban_scene=UrbanScene(10, 6),
                                  planner_sample_count=8, **options)
        for options in (
                {'tick_seconds': 2.0},
                {'max_speed_m_s': 3.0},
                {'planner_sample_count': 32},
                {'planner_seed': 1},
                {'planning_horizon': 10}):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    create_server(config, mode='3d', map_mode='voxel',
                                  urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)],
                                  max_altitude_m=5, **options)
        for options in (
                {'trajectory': 'does_not_exist'},
                {'dynamics': 'does_not_exist'},
                {'trajectory': 'catmull_rom', 'dynamics_max_speed_m_s': 0},
                {'dynamics': 'limits', 'dynamics_max_acceleration_m_s2': -1}):
            with self.subTest(invalid_options=options):
                with self.assertRaises(ValueError):
                    create_server(config, mode='3d', map_mode='continuous',
                                  urban_scene=UrbanScene(10, 6), starts=[START],
                                  planner_sample_count=8, **options)

    def test_continuous_accepts_trajectory_and_dynamics_options(self):
        server, _ = self.start_server(
            trajectory='catmull_rom', dynamics='limits',
            dynamics_max_speed_m_s=3.0, dynamics_max_acceleration_m_s2=5.0)
        self.assertEqual(server.engine.trajectory_name, 'catmull_rom')
        self.assertEqual(server.engine.dynamics_name, 'limits')
        self.assertEqual(server.engine.dynamics_max_speed_m_s, 3.0)
        self.assertEqual(server.engine.dynamics_max_acceleration_m_s2, 5.0)
        state = self.request('/api/state')
        self.assertEqual(state['planner']['trajectory'], 'catmull_rom')
        self.assertEqual(state['planner']['dynamics'], 'limits')
        self.assertEqual(state['planner']['dynamics_max_speed_m_s'], 3.0)
        self.assertEqual(state['planner']['dynamics_max_acceleration_m_s2'], 5.0)

    def test_motion_frames_include_curves_for_continuous_catmull_rom(self):
        self.start_server(trajectory='catmull_rom')
        self.request('/api/orders', {'origin': list(START),
                                     'destination': [4.37, 0.41, 1.13]})
        state = self.request('/api/control', {'action': 'step', 'ticks': 6})['state']
        entries = [entry for frame in state['motion_frames']
                   for entry in frame['drones'] if 'curve' in entry]
        self.assertTrue(entries)
        for entry in entries:
            curve = entry['curve']
            self.assertEqual(len(curve), 16)
            self.assertEqual(curve[0], entry['from'])
            self.assertEqual(curve[-1], entry['to'])
            for point in curve:
                self.assertEqual(len(point), 3)
                self.assertTrue(all(isinstance(value, float)
                                    and math.isfinite(value) for value in point))
            self.assertTrue(all(
                0 <= point[0] <= 10 and 0 <= point[1] <= 6
                and 0 <= point[2] <= 5 for point in curve))

    def test_motion_frames_use_continuous_world_positions(self):
        self.start_server()
        initial = self.request('/api/state')
        start_position = initial['drones'][0]['world_position']
        self.request('/api/orders', {'origin': list(START),
                                     'destination': [4.37, 0.41, 1.13]})
        state = self.request('/api/control', {'action': 'step', 'ticks': 6})['state']
        frames = state['motion_frames']
        self.assertEqual([frame['tick'] for frame in frames], list(range(1, 7)))
        self.assertEqual(frames[0]['drones'][0]['from'], start_position)
        for earlier, later in zip(frames, frames[1:]):
            self.assertEqual(earlier['drones'][0]['to'], later['drones'][0]['from'])
        self.assertEqual(frames[-1]['drones'][0]['to'],
                         state['drones'][0]['world_position'])
        self.assertTrue(any(frame['drones'][0]['from'] != frame['drones'][0]['to']
                            for frame in frames))
        self.assertNotIn('grid', state)

    def test_legacy_voxel_service_behavior_is_unchanged(self):
        self.start_server(map_mode='voxel', starts=[(0, 0, 0)], max_altitude_m=5)
        state = self.request('/api/state')
        self.assertEqual(state['mode'], '3d')
        self.assertEqual(state['map_mode'], 'voxel')
        self.assertIn('grid', state)
        self.assertIn('obstacles', state)
        self.assertIsInstance(self.server.engine, UrbanSimulationEngine)
        self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [3, 0, 0]})
        with self.assertRaises(HTTPError) as error:
            self.request('/api/orders', {'origin': [0.5, 0, 0],
                                         'destination': [3, 0, 0]})
        self.assertEqual(error.exception.code, 400)


if __name__ == '__main__':
    unittest.main()
