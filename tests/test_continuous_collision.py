"""Fast checks for the optional continuous scene-collision layer."""
import json
import subprocess
import sys
import threading
import unittest
from pathlib import Path
from urllib.request import Request, urlopen

from drone_swarm_sim.collision import (ContinuousSceneMap,
                                       collision_model_names)
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


def make_engine(collision_model=None, trajectory="linear", count=1, starts=None, **options):
    config = SimulationConfig(drone_count=count, arrival_rate=0, planning_horizon=24,
                              queue_limit=4, max_wait=40)
    kwargs = {}
    if collision_model is not None:
        kwargs["collision_model"] = collision_model
    kwargs.update(options)
    return UrbanSimulationEngine(
        UrbanScene(8, 4), config,
        starts=[(0, i * 2, 0) for i in range(count)] if starts is None else starts,
        max_altitude_m=2, trajectory=trajectory, **kwargs)


class ContinuousSceneMapTests(unittest.TestCase):
    def setUp(self):
        self.scene = UrbanScene(10, 8, buildings=[
            {"x": 2, "y": 2, "width": 2, "depth": 2, "height": 3}])
        self.map = ContinuousSceneMap(self.scene, 5, voxel_size_m=1.0,
                                      clearance_m=0.5)

    def test_names_are_available(self):
        names = collision_model_names()
        self.assertIn("voxel", names)
        self.assertIn("continuous", names)

    def test_point_checks_building_clearance_and_bounds(self):
        occupied = [(3, 3, 1), (1.6, 2.5, 1), (3, 3, 3.4),
                    (-0.01, 0, 0), (10.01, 0, 0), (0, 8.01, 0),
                    (0, 0, 5.01), (0, 0, -0.01)]
        free = [(1.4, 2.5, 1), (3, 3, 3.6), (0, 0, 0), (10, 8, 5)]
        for point in occupied:
            with self.subTest(point=point):
                self.assertFalse(self.map.is_point_free(point))
        for point in free:
            with self.subTest(point=point):
                self.assertTrue(self.map.is_point_free(point))

    def test_segment_checks_building_and_touching(self):
        self.assertFalse(self.map.is_segment_free((1, 2.5, 1), (5, 2.5, 1)))
        self.assertTrue(self.map.is_segment_free((1, 1.4, 1), (5, 1.4, 1)))
        # Touching the expanded obstacle box counts as occupied.
        self.assertFalse(self.map.is_segment_free((1, 1.5, 1), (5, 1.5, 1)))
        self.assertTrue(self.map.is_segment_free((1, 2.5, 3.6), (5, 2.5, 3.6)))
        self.assertFalse(self.map.is_segment_free((-1, 0, 0), (1, 0, 0)))
        self.assertTrue(self.map.is_segment_free((0, 0, 0), (0, 0, 0)))

    def test_polyline_checks_and_malformed_input(self):
        around = [(0, 1, 1), (6, 1, 1), (6, 5, 1)]
        crossing = [(0, 3, 1), (6, 3, 1)]
        self.assertTrue(self.map.is_polyline_free(around))
        self.assertFalse(self.map.is_polyline_free(crossing))
        self.assertTrue(self.map.is_polyline_free([(0, 0, 0)]))
        self.assertFalse(self.map.is_polyline_free([(3, 3, 1)]))
        for bad in ([], None, "abc", 5,
                    [(0, 0, 0), (1, 2)],
                    [(0, 0, 0), (0, float("nan"), 0)],
                    [(True, 0, 0)]):
            with self.subTest(points=bad):
                with self.assertRaises(ValueError):
                    self.map.is_polyline_free(bad)
        for bad in (None, "abc", 5, (1, 2), (1, 2, float("inf")),
                    ("a", 0, 0), (True, 0, 0)):
            with self.subTest(point=bad):
                with self.assertRaises(ValueError):
                    self.map.is_point_free(bad)
        with self.assertRaises(ValueError):
            self.map.is_segment_free((0, 0, 0), (0, 0))
        with self.assertRaises(ValueError):
            self.map.is_segment_free((0, 0, float("nan")), (0, 0, 0))

    def test_dynamic_blocked_cells_are_world_aabbs(self):
        plain = ContinuousSceneMap(UrbanScene(10, 8), 5, voxel_size_m=1.0,
                                   clearance_m=0.5)
        blocked = [(4, 1, 0)]
        self.assertFalse(plain.is_point_free((4.5, 1.5, 0.5), blocked))
        self.assertFalse(plain.is_point_free((4.5, 0.5, 0.5), blocked))
        self.assertTrue(plain.is_point_free((3.4, 1.5, 0.5), blocked))
        self.assertTrue(plain.is_point_free((4.5, 0.4, 0.5), blocked))
        self.assertFalse(plain.is_segment_free((3.4, 1.5, 0.5), (5.6, 1.5, 0.5),
                                               blocked))
        self.assertTrue(plain.is_segment_free((3.4, 0.4, 0.5), (5.6, 0.4, 0.5),
                                              blocked))
        self.assertFalse(plain.is_polyline_free(
            [(3.4, 1.5, 0.5), (5.6, 1.5, 0.5)], blocked))
        sized = ContinuousSceneMap(self.scene, 5, voxel_size_m=2.0, clearance_m=0.0)
        self.assertFalse(sized.is_point_free((3.0, 1.0, 1.0), [(1, 0, 0)]))
        self.assertTrue(sized.is_point_free((1.9, 1.0, 1.0), [(1, 0, 0)]))
        for bad in (None, "abc", 5, [(1, 2)], [(True, 0, 0)], [("1", 0, 0)]):
            with self.subTest(blocked=bad):
                with self.assertRaises(ValueError):
                    self.map.is_point_free((0, 0, 0), bad)

    def test_constructor_validation(self):
        for kwargs in ({"max_altitude_m": 0}, {"max_altitude_m": float("nan")},
                       {"voxel_size_m": 0}, {"clearance_m": -0.1},
                       {"clearance_m": float("inf")}):
            with self.subTest(kwargs=kwargs):
                arguments = {"max_altitude_m": 5, **kwargs}
                with self.assertRaises(ValueError):
                    ContinuousSceneMap(self.scene, **arguments)


class ContinuousEngineTests(unittest.TestCase):
    def test_default_voxel_behavior_is_unchanged(self):
        default = make_engine()
        explicit = make_engine(collision_model="voxel")
        for engine in (default, explicit):
            engine.add_order((0, 0, 0), (5, 0, 0))
        for _ in range(7):
            default.step(return_snapshot=False)
            explicit.step(return_snapshot=False)
            self.assertEqual([d.position for d in default.drones],
                             [d.position for d in explicit.drones])
        self.assertEqual(default.snapshot(include_trails=True),
                         explicit.snapshot(include_trails=True))
        self.assertEqual(default.event_log, explicit.event_log)
        self.assertEqual(default.collision_model_name, "voxel")
        self.assertEqual(default.snapshot()["planner"]["collision_model"], "voxel")
        self.assertEqual(default.session_log["options"]["collision_model"], "voxel")
        self.assertEqual(default.result()["continuous_collision_holds"], 0)
        self.assertEqual(default.result()["continuous_collision_fallbacks"], 0)

    def test_continuous_accepts_normal_straight_and_smooth_routes(self):
        for trajectory in ("linear", "catmull_rom"):
            with self.subTest(trajectory=trajectory):
                engine = make_engine("continuous", trajectory=trajectory)
                engine.add_order((0, 0, 0), (4, 2, 0))
                saw_curve = False
                for _ in range(10):
                    engine.step(return_snapshot=False)
                    saw_curve = saw_curve or bool(engine.last_trajectories)
                self.assertEqual(engine.result()["completed_tasks"], 1)
                self.assertEqual(engine.result()["continuous_collision_holds"], 0)
                self.assertEqual(engine.result()["continuous_collision_fallbacks"], 0)
                if trajectory == "catmull_rom":
                    self.assertTrue(saw_curve)
                self.assertEqual(engine.collision_model_name, "continuous")
                self.assertEqual(engine.snapshot()["planner"]["collision_model"],
                                 "continuous")
                log = json.loads(json.dumps(engine.session_log))
                self.assertEqual(log["options"]["collision_model"], "continuous")
                clone = UrbanSimulationEngine.from_session_log(log)
                self.assertEqual(clone.collision_model_name, "continuous")
                self.assertEqual(clone.snapshot(include_trails=True),
                                 engine.snapshot(include_trails=True))
                self.assertEqual(clone.event_log, engine.event_log)

    def test_old_log_without_collision_model_replays_as_voxel(self):
        engine = make_engine()
        engine.add_order((0, 0, 0), (4, 0, 0))
        for _ in range(4):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        del log["options"]["collision_model"]
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.collision_model_name, "voxel")
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)

    def test_smooth_curve_can_fail_only_in_continuous_mode(self):
        class Bulge:
            def sample(self, previous, start, end, following, *, samples=16):
                result = [tuple(float(v) for v in start)]
                for index in range(1, samples - 1):
                    u = index / (samples - 1)
                    result.append((start[0] + (end[0] - start[0]) * u,
                                   start[1] + 0.4,
                                   start[2] + (end[2] - start[2]) * u))
                result.append(tuple(float(v) for v in end))
                return result

        from drone_swarm_sim import trajectory as trajectory_module
        trajectory_module.register_trajectory_smoother(
            "test_continuous_bulge", Bulge())
        try:
            engine = make_engine("continuous", trajectory="test_continuous_bulge",
                                 starts=[(3, 0, 0)])
            engine.add_order((3, 0, 0), (5, 0, 0))
            engine.update_obstacles(add=[(3, 1, 0)])
            engine.step(return_snapshot=False)  # the bulge fails continuously
            self.assertEqual(engine.drones[0].position, (4, 0, 0))
            self.assertEqual(engine.last_trajectories, {})
            result = engine.result()
            self.assertGreater(result["trajectory_fallbacks"], 0)
            self.assertGreater(result["continuous_collision_fallbacks"], 0)
            self.assertEqual(result["trajectory_curves"], 0)
            self.assertEqual(result["continuous_collision_holds"], 0)
            self.assertEqual(result["collisions"], 0)
        finally:
            trajectory_module.unregister_trajectory_smoother(
                "test_continuous_bulge")

    def test_continuous_only_straight_collision_holds_fleet(self):
        # radius 0.5 makes the clearance-expanded blocked cell touch the
        # centerline of the adjacent row; the voxel planner alone allows it.
        config = SimulationConfig(drone_count=2, arrival_rate=0, planning_horizon=24,
                                  queue_limit=4, max_wait=40)
        engine = UrbanSimulationEngine(
            UrbanScene(8, 4), config, starts=[(0, 0, 0), (0, 2, 0)],
            max_altitude_m=2, radius_m=0.5, collision_model="continuous")
        engine.add_order((0, 0, 0), (5, 0, 0))
        engine.update_obstacles(add=[(2, 1, 0)])
        starts = [d.position for d in engine.drones]
        for _ in range(3):
            engine.step(return_snapshot=False)
            self.assertEqual([d.position for d in engine.drones], starts)
            self.assertEqual(engine.last_trajectories, {})
        result = engine.result()
        self.assertGreater(result["continuous_collision_holds"], 0)
        self.assertEqual(result["safety_holds"], 0)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["vertex_conflicts"], 0)
        self.assertEqual(result["edge_conflicts"], 0)
        self.assertEqual(result["separation_conflicts"], 0)
        self.assertAlmostEqual(result["minimum_separation_m"], 2.0)
        self.assertEqual(result["generated_tasks"], 1)
        self.assertEqual(result["completed_tasks"], 0)
        orders = engine.snapshot()["orders"]
        self.assertEqual(len(orders), 1)
        self.assertEqual(orders[0]["status"], "delivering")
        self.assertGreater(result["route_failures"], 0)
        guard = [event for event in engine.event_log
                 if event["type"] == "fleet_held"
                 and event.get("reason") == "continuous_occupancy_guard"]
        self.assertTrue(guard)
        log = json.loads(json.dumps(engine.session_log))
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)

    def test_unknown_collision_model_is_rejected(self):
        for bad in ("does_not_exist", "", 3):
            with self.subTest(model=bad):
                with self.assertRaises(ValueError):
                    make_engine(bad)
        config = SimulationConfig(drone_count=1, arrival_rate=0,
                                  planning_horizon=24, queue_limit=4, max_wait=40)
        with self.assertRaises(ValueError):
            UrbanSimulationEngine(UrbanScene(8, 4), config, starts=[(0, 0, 0)],
                                  max_altitude_m=2, collision_model=None)


class ContinuousServiceTests(unittest.TestCase):
    def test_service_passes_collision_model_through(self):
        server = create_server(
            SimulationConfig(drone_count=1, queue_limit=4),
            mode="3d", urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)],
            clock_hz=30, max_altitude_m=5, collision_model="continuous")
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f"http://127.0.0.1:{server.server_port}"

        def request(path, body=None):
            req = Request(base + path, data=None if body is None else json.dumps(body).encode(),
                          headers={"Content-Type": "application/json"})
            with urlopen(req, timeout=5) as response:
                return json.loads(response.read())

        try:
            request("/api/orders", {"origin": [0, 0, 0], "destination": [3, 0, 0]})
            state = request("/api/control", {"action": "step", "ticks": 3})["state"]
            self.assertEqual(state["planner"]["collision_model"], "continuous")
            self.assertEqual(state["stats"]["continuous_collision_holds"], 0)
            self.assertEqual(request("/api/session")["options"]["collision_model"],
                             "continuous")
        finally:
            server.shutdown()
            server.server_close()
            thread.join(2)

    def test_invalid_cli_collision_model_is_rejected(self):
        script = Path(__file__).resolve().parent.parent / "run_session_server.py"
        completed = subprocess.run(
            [sys.executable, str(script), "--collision-model", "not_a_model"],
            capture_output=True, text=True, errors="replace", timeout=20)
        self.assertNotEqual(completed.returncode, 0)
        self.assertIn("invalid choice", completed.stderr)


if __name__ == "__main__":
    unittest.main()
