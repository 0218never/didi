import json
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import demo_urban_scene


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.server = create_server(SimulationConfig(width=6, height=5, drone_count=1),
                                    grid=Grid(6, 5), starts=[(0, 0)], urban_scene=demo_urban_scene())
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://{self.server.server_address[0]}:{self.server.server_address[1]}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

    def request(self, path, data=None):
        req = Request(self.base + path, data=None if data is None else json.dumps(data).encode(),
                      headers={"Content-Type": "application/json"}, method="GET" if data is None else "POST")
        with urlopen(req) as response:
            return response.status, json.loads(response.read())

    def test_order_state_events_cancel_and_step(self):
        status, created = self.request("/api/orders", {"origin": [4, 4], "destination": [3, 4]})
        self.assertEqual(status, 202)
        task_id = created["task_id"]
        _, state = self.request("/api/state")
        self.assertEqual(state["tick"], 0)
        _, events = self.request("/api/events?after=0")
        self.assertEqual(events["next_after"], 0)
        self.request(f"/api/orders/{task_id}/cancel", {})
        self.request("/api/control", {"action": "step"})
        _, events = self.request("/api/events?after=0")
        self.assertTrue(events["events"])
        self.assertEqual(events["next_after"], events["events"][-1]["seq"])
        _, state = self.request("/api/state")
        self.assertEqual(state["orders"][0]["status"], "cancelled")

    def test_invalid_input_and_unknown_route(self):
        req = Request(self.base + "/api/orders", data=b"{", headers={"Content-Type": "application/json"}, method="POST")
        with self.assertRaises(HTTPError) as caught:
            urlopen(req)
        self.assertEqual(caught.exception.code, 400)
        with self.assertRaises(HTTPError) as caught:
            urlopen(self.base + "/nope")
        self.assertEqual(caught.exception.code, 404)

    def test_optional_urban_snapshot_contains_display_route(self):
        status, state = self.request("/api/state")
        self.assertEqual(status, 200)
        self.assertIn("urban_scene", state)
        self.assertEqual(len(state["drones"][0]["world_path"]), 1)
        self.request("/api/orders", {"origin": [1, 0], "destination": [2, 0]})
        self.request("/api/control", {"action": "step"})
        _, state = self.request("/api/state")
        self.assertIn("world_preview", state["drones"][0])

    def test_urban_plan_endpoint_supports_dynamic_replan(self):
        status, plan = self.request("/api/urban/plan", {"start": [0, 0, 15], "goal": [7, 0, 15]})
        self.assertEqual(status, 200)
        self.assertEqual(plan["route"][0], [0, 0, 15])
        self.assertEqual(plan["route"][-1], [7, 0, 15])
        blocked = [list(v) for v in plan["route"][1:-1]]
        _, replanned = self.request("/api/urban/plan", {
            "start": [0, 0, 15], "goal": [7, 0, 15], "blocked": blocked
        })
        self.assertTrue(replanned["replanned"])
        self.assertTrue(set(map(tuple, blocked)).isdisjoint(map(tuple, replanned["route"])))


if __name__ == "__main__":
    unittest.main()
