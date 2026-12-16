"""Fast checks for the optional modular dynamics-limits layer."""
import json
import math
import threading
import unittest
from urllib.request import Request, urlopen

from drone_swarm_sim import dynamics as dynamics_module
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


def make_engine(dynamics="none", max_speed=2.0, max_acceleration=4.0, trajectory="linear", count=1):
    config = SimulationConfig(drone_count=count, arrival_rate=0, planning_horizon=24,
                              queue_limit=4, max_wait=40)
    return UrbanSimulationEngine(
        UrbanScene(8, 6), config,
        starts=[(0, i * 2, 0) for i in range(count)],
        max_altitude_m=3, trajectory=trajectory,
        dynamics=dynamics, dynamics_max_speed_m_s=max_speed,
        dynamics_max_acceleration_m_s2=max_acceleration)


class DynamicsRegistryTests(unittest.TestCase):
    def test_names_lookup_and_unknown_name(self):
        names = dynamics_module.dynamics_model_names()
        self.assertIn("none", names)
        self.assertIn("limits", names)
        for name in ("none", "limits"):
            self.assertIsInstance(dynamics_module.get_dynamics_model(name),
                                  dynamics_module.DynamicsModel)
        with self.assertRaisesRegex(ValueError, "Unknown dynamics model"):
            dynamics_module.get_dynamics_model("does_not_exist")
        for bad in ("", None, 3):
            with self.assertRaises(ValueError):
                dynamics_module.register_dynamics_model(bad, object())
        with self.assertRaises(TypeError):
            dynamics_module.register_dynamics_model("broken", object())

        class Dummy:
            def check(self, path, *, duration_s, max_speed_m_s, max_acceleration_m_s2):
                return True

        keep = Dummy()
        dynamics_module.register_dynamics_model("dummy_test", keep)
        try:
            self.assertIs(dynamics_module.get_dynamics_model("dummy_test"), keep)
        finally:
            dynamics_module.unregister_dynamics_model("dummy_test")
        self.assertNotIn("dummy_test", dynamics_module.dynamics_model_names())
        with self.assertRaisesRegex(ValueError, "Unknown dynamics model"):
            dynamics_module.unregister_dynamics_model("dummy_test")
        with self.assertRaises(ValueError):
            dynamics_module.unregister_dynamics_model(None)


class LimitsModelTests(unittest.TestCase):
    def setUp(self):
        self.none = dynamics_module.get_dynamics_model("none")
        self.limits = dynamics_module.get_dynamics_model("limits")

    def test_none_accepts_anything(self):
        self.assertTrue(self.none.check([], duration_s=0, max_speed_m_s=2,
                                        max_acceleration_m_s2=4))

    def test_path_length_and_reasonable_straight_path(self):
        path = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
        self.assertAlmostEqual(dynamics_module.path_length(path), 1.0)
        self.assertAlmostEqual(dynamics_module.path_length(path[:1]), 0.0)
        self.assertTrue(self.limits.check(path, duration_s=1.3, max_speed_m_s=2.0,
                                         max_acceleration_m_s2=4.0))
        # Zero-length stationary paths are always feasible for positive limits.
        self.assertTrue(self.limits.check([(3.0, 2.0, 1.0)], duration_s=1.0,
                                         max_speed_m_s=0.5, max_acceleration_m_s2=0.5))

    def test_rejects_over_speed_and_over_acceleration(self):
        path = [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]
        # Length 2 in 1 s needs > 1 s at 2 m/s (peak factor 1.875).
        self.assertFalse(self.limits.check(path, duration_s=1.0, max_speed_m_s=2.0,
                                          max_acceleration_m_s2=100.0))
        # Acceleration-limited: plenty of speed, but not enough time.
        self.assertFalse(self.limits.check(path, duration_s=1.0, max_speed_m_s=100.0,
                                          max_acceleration_m_s2=1.0))
        self.assertTrue(self.limits.check(path, duration_s=2.5, max_speed_m_s=2.0,
                                         max_acceleration_m_s2=2.0))

    def test_malformed_paths_raise(self):
        for path in ([], None, "", 5, [(0.0, 0.0)], [(0.0, 0.0, 0.0), (float("nan"), 0.0, 0.0)],
                     [("a", 0.0, 0.0)], [(0.0, 0.0, 0.0), (0.0, 0.0, float("inf"))]):
            with self.subTest(path=path):
                with self.assertRaises(ValueError):
                    self.limits.check(path, duration_s=1.0, max_speed_m_s=2.0,
                                      max_acceleration_m_s2=4.0)


class DynamicsEngineTests(unittest.TestCase):
    def test_none_is_unchanged_and_limits_matching_nominal_matches_baseline(self):
        default = make_engine()
        explicit_none = make_engine(dynamics="none")
        limits = make_engine(dynamics="limits")
        for engine in (default, explicit_none, limits):
            engine.add_order((0, 0, 0), (6, 0, 0))
        for _ in range(8):
            for engine in (default, explicit_none, limits):
                engine.step(return_snapshot=False)
            self.assertEqual([d.position for d in default.drones],
                             [d.position for d in explicit_none.drones])
            self.assertEqual([d.position for d in default.drones],
                             [d.position for d in limits.drones])
        self.assertEqual(default.snapshot(include_trails=True),
                         explicit_none.snapshot(include_trails=True))
        self.assertEqual(default.result(), limits.result())
        self.assertEqual(default.event_log, limits.event_log)
        self.assertEqual(limits.result()["dynamics_holds"], 0)
        self.assertEqual(limits.result()["dynamics_fallbacks"], 0)
        self.assertEqual(default.snapshot()["planner"]["dynamics"], "none")
        self.assertEqual(limits.snapshot()["planner"]["dynamics"], "limits")

    def test_strict_limits_hold_fleet_and_record_stats(self):
        engine = make_engine(dynamics="limits", max_speed=0.01, max_acceleration=0.01, count=2)
        engine.add_order((0, 0, 0), (6, 0, 0))
        starts = [d.position for d in engine.drones]
        for _ in range(3):
            engine.step(return_snapshot=False)
            self.assertEqual([d.position for d in engine.drones], starts)
        for start, drone in zip(starts, engine.drones):
            self.assertEqual(len(set(drone.trail)), 1)
            self.assertTrue(all(position == start for position in drone.trail))
            self.assertGreater(len(drone.trail), 1)
        self.assertEqual(engine.last_trajectories, {})
        result = engine.result()
        self.assertGreater(result["dynamics_holds"], 0)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["vertex_conflicts"], 0)
        self.assertEqual(result["edge_conflicts"], 0)
        self.assertEqual(result["separation_conflicts"], 0)
        self.assertAlmostEqual(result["minimum_separation_m"], 2.0)
        guard_events = [event for event in engine.event_log
                        if event["type"] == "fleet_held" and event.get("reason") == "dynamics_guard"]
        self.assertTrue(guard_events)

    def test_smooth_curve_falls_back_to_straight_when_over_limits(self):
        class Detour:
            def sample(self, previous, start, end, following, *, samples=16):
                result = [tuple(float(v) for v in start)]
                for i in range(1, samples - 1):
                    u = i / (samples - 1)
                    result.append((start[0] + (end[0] - start[0]) * u,
                                   start[1] + (end[1] - start[1]) * u + math.sin(math.pi * u),
                                   start[2] + (end[2] - start[2]) * u))
                result.append(tuple(float(v) for v in end))
                return result

        from drone_swarm_sim import trajectory as trajectory_module
        trajectory_module.register_trajectory_smoother("test_detour", Detour())
        try:
            linear = make_engine(dynamics="limits", max_speed=1.9, max_acceleration=4.0)
            smooth = make_engine(dynamics="limits", max_speed=1.9, max_acceleration=4.0,
                                 trajectory="test_detour")
            for engine in (linear, smooth):
                engine.add_order((0, 0, 0), (6, 0, 0))
            for _ in range(4):
                linear.step(return_snapshot=False)
                smooth.step(return_snapshot=False)
                self.assertEqual([d.position for d in linear.drones],
                                 [d.position for d in smooth.drones])
                self.assertEqual(smooth.last_trajectories, {})
            self.assertGreater(smooth.result()["dynamics_fallbacks"], 0)
            self.assertEqual(smooth.result()["trajectory_curves"], 0)
            self.assertEqual(smooth.result()["dynamics_holds"], 0)
            self.assertEqual(smooth.result()["collisions"], 0)
            # The straight baseline passes the same limits.
            self.assertEqual(linear.result()["dynamics_holds"], 0)
        finally:
            trajectory_module.unregister_trajectory_smoother("test_detour")

    def test_session_log_snapshot_and_replay(self):
        engine = make_engine(dynamics="limits", max_speed=1.9, max_acceleration=3.5)
        engine.add_order((0, 0, 0), (6, 0, 0))
        for _ in range(4):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["options"]["dynamics"], "limits")
        self.assertEqual(log["options"]["dynamics_max_speed_m_s"], 1.9)
        self.assertEqual(log["options"]["dynamics_max_acceleration_m_s2"], 3.5)
        planner = engine.snapshot()["planner"]
        self.assertEqual(planner["dynamics"], "limits")
        self.assertEqual(planner["dynamics_max_speed_m_s"], 1.9)
        self.assertEqual(planner["dynamics_max_acceleration_m_s2"], 3.5)
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.dynamics_name, "limits")
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)

    def test_old_log_without_dynamics_keys_defaults_to_none(self):
        engine = make_engine()
        engine.add_order((0, 0, 0), (6, 0, 0))
        for _ in range(4):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        for key in ("dynamics", "dynamics_max_speed_m_s", "dynamics_max_acceleration_m_s2"):
            del log["options"][key]
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.dynamics_name, "none")
        self.assertEqual(clone.dynamics_max_speed_m_s, 2.0)
        self.assertEqual(clone.dynamics_max_acceleration_m_s2, 4.0)
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))

    def test_invalid_limits_and_unknown_model_are_rejected(self):
        for kwargs in (
            {"dynamics": "does_not_exist"},
            {"dynamics": "limits", "max_speed": 0.0},
            {"dynamics": "limits", "max_speed": -1.0},
            {"dynamics": "limits", "max_speed": float("nan")},
            {"dynamics": "limits", "max_acceleration": 0.0},
            {"dynamics": "limits", "max_acceleration": float("inf")},
        ):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    make_engine(**kwargs)


class DynamicsServiceTests(unittest.TestCase):
    def test_motion_frames_remain_consistent_during_dynamics_hold(self):
        server = create_server(
            SimulationConfig(drone_count=1, queue_limit=4),
            mode="3d", urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)],
            clock_hz=30, max_altitude_m=5, dynamics="limits",
            dynamics_max_speed_m_s=0.01, dynamics_max_acceleration_m_s2=0.01)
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
            state = request("/api/control", {"action": "step", "ticks": 2})["state"]
            self.assertGreater(state["summary"]["dynamics_holds"], 0)
            self.assertEqual(state["planner"]["dynamics"], "limits")
            entries = [entry for frame in state["motion_frames"]
                       for entry in frame["drones"]]
            self.assertTrue(entries)
            for entry in entries:
                self.assertEqual(entry["from"], entry["to"])
                self.assertNotIn("curve", entry)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(2)


if __name__ == "__main__":
    unittest.main()
