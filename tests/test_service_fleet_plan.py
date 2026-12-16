"""HTTP integration checks for the standalone fleet planning preview."""
import json
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene


class ServiceFleetPlanTests(unittest.TestCase):
    def setUp(self):
        self.server = create_server(SimulationConfig(drone_count=1, queue_limit=4),
            mode='3d', urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)], clock_hz=30,
            max_altitude_m=5)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f'http://127.0.0.1:{self.server.server_port}'

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(2)
        self.assertFalse(self.server.clock_thread.is_alive())

    def request(self, path, body=None, headers=None):
        request = Request(self.base + path, data=None if body is None else json.dumps(body).encode(),
                          headers=headers or {'Content-Type': 'application/json'})
        with urlopen(request, timeout=5) as response:
            return json.loads(response.read())

    def test_valid_fleet_plan_is_deterministic(self):
        body = {'requests': [
                    {'start': [0, 0, 0], 'goal': [3, 0, 0]},
                    {'start': [0, 2, 0], 'goal': [3, 2, 0]}],
                'horizon': 10}
        result = self.request('/api/urban/fleet-plan', body)
        self.assertEqual(len(result['routes']), 2)
        self.assertEqual(len(result['world_paths']), 2)
        self.assertEqual(result['accepted'], sum(r is not None for r in result['routes']))
        self.assertEqual(result['accepted'], 2)
        for route, world_path in zip(result['routes'], result['world_paths']):
            self.assertIsInstance(route, list)
            self.assertEqual(len(route), 11)
            self.assertEqual(len(world_path), len(route))
            self.assertEqual(world_path,
                [[v[0] + .5, v[1] + .5, v[2] + .5] for v in route])
        self.assertEqual(result['stats']['requests'], 2)
        self.assertEqual(self.request('/api/urban/fleet-plan', body), result)

    def test_blocked_goal_is_rejected_without_server_error(self):
        result = self.request('/api/urban/fleet-plan', {
            'requests': [{'start': [0, 0, 0], 'goal': [3, 0, 0]}],
            'blocked': [[3, 0, 0]]})
        self.assertEqual(result['routes'], [None])
        self.assertEqual(result['world_paths'], [[]])
        self.assertEqual(result['accepted'], 0)

    def test_invalid_fleet_plan_inputs_return_400(self):
        valid = {'start': [0, 0, 0], 'goal': [1, 0, 0]}
        bodies = (
            {'requests': []},
            {'requests': [valid] * 17},
            {'requests': [valid], 'horizon': 0},
            {'requests': [valid], 'horizon': 257},
            {'requests': [{'start': [0, 0], 'goal': [1, 0, 0]}]},
        )
        for body in bodies:
            with self.subTest(body=body):
                with self.assertRaises(HTTPError) as error:
                    self.request('/api/urban/fleet-plan', body)
                self.assertEqual(error.exception.code, 400)


if __name__ == '__main__':
    unittest.main()
