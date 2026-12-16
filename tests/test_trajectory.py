"""Fast checks for the optional smooth-trajectory layer."""
import json
import threading
import unittest
from urllib.request import Request, urlopen

from drone_swarm_sim import trajectory as trajectory_module
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


def make_engine(trajectory="linear", count=1):
    config = SimulationConfig(drone_count=count, arrival_rate=0, planning_horizon=24,
                              queue_limit=4, max_wait=40)
    return UrbanSimulationEngine(UrbanScene(8, 6), config,
                                 starts=[(0, i * 2, 0) for i in range(count)],
                                 max_altitude_m=3, trajectory=trajectory)


class TrajectoryRegistryTests(unittest.TestCase):
    def test_names_lookup_and_unknown_name(self):
        names = trajectory_module.trajectory_smoother_names()
        self.assertIn("linear", names)
        self.assertIn("catmull_rom", names)
        for name in ("linear", "catmull_rom"):
            smoother = trajectory_module.get_trajectory_smoother(name)
            self.assertIsInstance(smoother, trajectory_module.TrajectorySmoother)
        with self.assertRaisesRegex(ValueError, "Unknown trajectory smoother"):
            trajectory_module.get_trajectory_smoother("does_not_exist")
        for bad in ("", None, 3):
            with self.assertRaises(ValueError):
                trajectory_module.register_trajectory_smoother(bad, object())
        with self.assertRaises(TypeError):
            trajectory_module.register_trajectory_smoother("broken", object())

        class Dummy:
            def sample(self, previous, start, end, following, *, samples=16):
                return [tuple(float(v) for v in start)] * samples

        keep = Dummy()
        trajectory_module.register_trajectory_smoother("dummy_test", keep)
        try:
            self.assertIs(trajectory_module.get_trajectory_smoother("dummy_test"), keep)
        finally:
            trajectory_module.unregister_trajectory_smoother("dummy_test")
        self.assertNotIn("dummy_test", trajectory_module.trajectory_smoother_names())
        with self.assertRaisesRegex(ValueError, "Unknown trajectory smoother"):
            trajectory_module.unregister_trajectory_smoother("dummy_test")
        with self.assertRaises(ValueError):
            trajectory_module.unregister_trajectory_smoother(None)


class TrajectorySmootherTests(unittest.TestCase):
    def test_linear_endpoints_waits_and_determinism(self):
        smoother = trajectory_module.get_trajectory_smoother("linear")
        start, end = (1, 0, 0), (3, 0, 0)
        points = smoother.sample((0, 0, 0), start, end, (4, 0, 0), samples=5)
        self.assertEqual(len(points), 5)
        self.assertEqual(points[0], (1., 0., 0.))
        self.assertEqual(points[-1], (3., 0., 0.))
        self.assertEqual(points[2], (2., 0., 0.))
        self.assertEqual(points, smoother.sample((0, 0, 0), start, end, (4, 0, 0), samples=5))
        wait = smoother.sample((0, 0, 0), (2, 2, 2), (2, 2, 2), (3, 3, 3), samples=7)
        self.assertEqual(wait, [(2., 2., 2.)] * 7)
        with self.assertRaises(ValueError):
            smoother.sample((0, 0, 0), start, end, (4, 0, 0), samples=1)

    def test_catmull_rom_endpoints_waits_and_determinism(self):
        smoother = trajectory_module.get_trajectory_smoother("catmull_rom")
        start, end = (2, 0, 0), (3, 0, 0)
        points = smoother.sample((1, 0, 0), start, end, (4, 0, 0), samples=17)
        self.assertEqual(len(points), 17)
        self.assertEqual(points[0], (2., 0., 0.))
        self.assertEqual(points[-1], (3., 0., 0.))
        # A straight route stays collinear and monotone, not looping back.
        xs = [p[0] for p in points]
        self.assertEqual(xs, sorted(xs))
        self.assertTrue(all(abs(p[1]) < 1e-12 and abs(p[2]) < 1e-12 for p in points))
        self.assertEqual(points, smoother.sample((1, 0, 0), start, end, (4, 0, 0), samples=17))
        wait = smoother.sample((1, 2, 3), (2, 2, 2), (2, 2, 2), (3, 2, 2), samples=9)
        self.assertTrue(all(p == (2., 2., 2.) for p in wait))
        # Missing or repeated neighbours still produce exact endpoints.
        for previous, following in ((None, None), (start, end), ((1, 0, 0), None)):
            curve = smoother.sample(previous, start, end, following, samples=9)
            self.assertEqual(curve[0], (2., 0., 0.))
            self.assertEqual(curve[-1], (3., 0., 0.))
            self.assertEqual(len(curve), 9)

    def test_catmull_rom_rounds_a_corner_without_loops(self):
        smoother = trajectory_module.get_trajectory_smoother("catmull_rom")
        corner = smoother.sample((0, 0, 0), (1, 0, 0), (1, 1, 0), (2, 1, 0), samples=33)
        self.assertEqual(corner[0], (1., 0., 0.))
        self.assertEqual(corner[-1], (1., 1., 0.))
        for point in corner:
            self.assertTrue(-0.5 <= point[0] <= 2.5)
            self.assertTrue(-0.5 <= point[1] <= 1.5)
            self.assertAlmostEqual(point[2], 0.)
        # The turn is smooth: consecutive sample steps are short and similar.
        steps = [sum((b[k] - a[k]) ** 2 for k in range(3)) ** .5
                 for a, b in zip(corner, corner[1:])]
        self.assertLess(max(steps), .2)


class TrajectoryEngineTests(unittest.TestCase):
    def test_catmull_rom_positions_match_linear_and_replay(self):
        linear, smooth = make_engine("linear"), make_engine("catmull_rom")
        for engine in (linear, smooth):
            engine.add_order((0, 0, 0), (6, 0, 0))
        saw_curve = False
        for _ in range(10):
            linear.step(return_snapshot=False)
            smooth.step(return_snapshot=False)
            self.assertEqual([d.position for d in linear.drones],
                             [d.position for d in smooth.drones])
            if smooth.last_trajectories:
                saw_curve = True
                self.assertEqual(len(smooth.last_trajectories[0]), 16)
            else:
                self.assertEqual(smooth.last_trajectories, {})
        self.assertTrue(saw_curve)
        metrics = smooth.result()
        for key in ("collisions", "vertex_conflicts", "edge_conflicts", "separation_conflicts"):
            self.assertEqual(metrics[key], 0)
        self.assertEqual(linear.result()["trajectory_curves"], 0)
        self.assertGreater(smooth.result()["trajectory_curves"], 0)
        log = smooth.session_log
        self.assertEqual(log["options"]["trajectory"], "catmull_rom")
        self.assertEqual(smooth.snapshot()["planner"]["trajectory"], "catmull_rom")
        clone = UrbanSimulationEngine.from_session_log(json.loads(json.dumps(log)))
        self.assertEqual(clone.trajectory_name, "catmull_rom")
        self.assertEqual(clone.snapshot(include_trails=True),
                         smooth.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, smooth.event_log)

    def test_bad_curve_falls_back_for_the_whole_tick(self):
        class Bulge:
            def sample(self, previous, start, end, following, *, samples=16):
                result = [tuple(float(v) for v in start)]
                result.extend([(2., 1., 0.)] * (samples - 2))
                result.append(tuple(float(v) for v in end))
                return result

        trajectory_module.register_trajectory_smoother("test_bulge", Bulge())
        try:
            linear = make_engine("linear")
            smooth = make_engine("test_bulge")
            for engine in (linear, smooth):
                engine.add_order((0, 0, 0), (6, 0, 0))
                engine.update_obstacles(add=[(2, 1, 0)])
            for _ in range(3):
                linear.step(return_snapshot=False)
                smooth.step(return_snapshot=False)
                self.assertEqual([d.position for d in linear.drones],
                                 [d.position for d in smooth.drones])
                self.assertEqual(smooth.last_trajectories, {})
            self.assertGreater(smooth.result()["trajectory_fallbacks"], 0)
            self.assertEqual(smooth.result()["trajectory_curves"], 0)
            self.assertEqual(smooth.result()["safety_holds"],
                             linear.result()["safety_holds"])
            self.assertEqual(smooth.result()["collisions"], 0)
        finally:
            trajectory_module.unregister_trajectory_smoother("test_bulge")

    def test_curves_that_violate_separation_are_rejected(self):
        class Converge:
            def sample(self, previous, start, end, following, *, samples=16):
                result = [tuple(float(v) for v in start)]
                for index in range(1, samples - 1):
                    u = index / (samples - 1)
                    result.append((u, .5, 0.))
                result.append(tuple(float(v) for v in end))
                return result

        trajectory_module.register_trajectory_smoother("test_converge", Converge())
        try:
            engine = make_engine("test_converge", count=2)
            old = [(0, 0, 0), (0, 2, 0)]
            nxt = [(1, 0, 0), (1, 2, 0)]
            plans = [[(0, 0, 0), (1, 0, 0)], [(0, 2, 0), (1, 2, 0)]]
            self.assertIsNone(engine._trajectory_curves(old, nxt, plans, None))
        finally:
            trajectory_module.unregister_trajectory_smoother("test_converge")

    def test_default_linear_has_no_curves_and_old_log_replays(self):
        engine = make_engine()
        engine.add_order((0, 0, 0), (6, 0, 0))
        for _ in range(3):
            engine.step(return_snapshot=False)
            self.assertEqual(engine.last_trajectories, {})
        self.assertEqual(engine.result()["trajectory_curves"], 0)
        self.assertEqual(engine.result()["trajectory_fallbacks"], 0)
        self.assertEqual(engine.snapshot()["planner"]["trajectory"], "linear")
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["options"]["trajectory"], "linear")
        del log["options"]["trajectory"]
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.trajectory_name, "linear")
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))


class TrajectoryServiceTests(unittest.TestCase):
    def run_mode(self, trajectory):
        server = create_server(SimulationConfig(drone_count=1, queue_limit=4),
            mode="3d", urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)],
            clock_hz=30, max_altitude_m=5, trajectory=trajectory)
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
            state = request("/api/control", {"action": "step", "ticks": 4})["state"]
            return [entry for frame in state["motion_frames"]
                    for entry in frame["drones"]]
        finally:
            server.shutdown()
            server.server_close()
            thread.join(2)

    def test_motion_frames_include_curves_for_smooth_mode(self):
        smooth = self.run_mode("catmull_rom")
        curves = [entry for entry in smooth if "curve" in entry]
        self.assertTrue(curves)
        for entry in curves:
            self.assertEqual(len(entry["curve"]), 16)
            self.assertEqual(entry["curve"][0], entry["from"])
            self.assertEqual(entry["curve"][-1], entry["to"])
        linear = self.run_mode("linear")
        self.assertTrue(linear)
        self.assertTrue(all("curve" not in entry for entry in linear))


if __name__ == "__main__":
    unittest.main()
