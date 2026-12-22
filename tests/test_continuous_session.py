"""Fast checks for the continuous-coordinate 3D session engine."""
import json
import math
import unittest
from unittest.mock import patch

from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.motion import minimum_segment_separation
from drone_swarm_sim.policies import assignment_policy_names
from drone_swarm_sim.urban import UrbanScene, demo_urban_scene


def _distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])


class ContinuousSessionTests(unittest.TestCase):
    def engine(self, *, count=1, scene=None, starts=None, solver="python",
               **options):
        if scene is None:
            scene = UrbanScene(10, 6)
        config = SimulationConfig(
            drone_count=count, arrival_rate=0,
            queue_limit=options.pop("queue_limit", 8),
            max_wait=options.pop("max_wait", None),
            planning_horizon=options.pop("config_horizon", None),
            solver=solver)
        defaults = dict(max_altitude_m=4.0, radius_m=0.15, tick_seconds=1.0,
                        max_speed_m_s=2.0, planner_sample_count=32)
        defaults.update(options)
        return ContinuousUrbanSimulationEngine(
            scene, config, starts=starts, **defaults)

    def test_demo_scene_construction_uses_continuous_starts(self):
        scene = demo_urban_scene()
        engine = ContinuousUrbanSimulationEngine(
            scene, SimulationConfig(drone_count=3, arrival_rate=0,
                                    queue_limit=8, max_wait=None),
            planner_sample_count=64, planner_seed=0)
        self.assertEqual(len(engine.drones), 3)
        self.assertEqual(len(engine.starts), 3)
        self.assertEqual(engine.starts[0], (0.5, 0.5, 2.0))
        self.assertEqual(engine.starts[1], (19.5, 0.5, 2.0))
        for drone in engine.drones:
            self.assertEqual(len(drone.position), 3)
            self.assertTrue(all(isinstance(value, float)
                                for value in drone.position))
        self.assertTrue(any(not value.is_integer()
                            for drone in engine.drones
                            for value in drone.position))
        for index, position in enumerate(engine.starts):
            for other in engine.starts[:index]:
                self.assertGreaterEqual(_distance(position, other),
                                        2 * engine.radius_m - 1e-10)
        snapshot = engine.snapshot()
        self.assertEqual(snapshot["mode"], "continuous_3d")
        self.assertNotIn("grid", snapshot)
        self.assertNotIn("voxel_size_m", snapshot["planner"])
        self.assertEqual(snapshot["planner"]["coordinate_space"], "world_m")
        self.assertNotIn("voxel_size_m", vars(engine))

    def test_start_selection_failure_and_validation(self):
        with self.assertRaises(ValueError):
            ContinuousUrbanSimulationEngine(
                UrbanScene(4, 4),
                SimulationConfig(drone_count=1, arrival_rate=0),
                planner_sample_count=0)
        scene = UrbanScene(8, 6)
        config = SimulationConfig(drone_count=2, arrival_rate=0, queue_limit=8,
                                  max_wait=None)
        options = dict(max_altitude_m=3.0, planner_sample_count=16)
        for starts in (
                [(1.0, 1.0, 1.0)],
                [(1.0, 1.0, 1.0), (1.0, 1.0, 1.0)],
                [(1.0, 1.0, 1.0), (1.1, 1.0, 1.0)],
                [(1.0, 1.0, 1.0), (-1.0, 1.0, 1.0)],
                [(1.0, 1.0, 1.0), (True, 1.0, 1.0)],
                [float("nan")]):
            with self.subTest(starts=starts):
                with self.assertRaises(ValueError):
                    ContinuousUrbanSimulationEngine(
                        scene, config, starts=starts, **options)
        occupied_scene = UrbanScene(8, 6, buildings=[
            {"x": 3.0, "y": 2.0, "width": 2.0, "depth": 2.0, "height": 2.0}])
        with self.assertRaises(ValueError):
            ContinuousUrbanSimulationEngine(
                occupied_scene, config,
                starts=[(3.5, 2.5, 1.0), (5.0, 1.0, 1.0)], **options)
        with self.assertRaises(ValueError):
            ContinuousUrbanSimulationEngine(
                scene, SimulationConfig(drone_count=1, arrival_rate=0,
                                        solver="unknown_solver"),
                starts=[(1.0, 1.0, 1.0)], **options)

    def test_invalid_constructor_parameters(self):
        scene = UrbanScene(8, 6)
        config = SimulationConfig(drone_count=1, arrival_rate=0)
        for overrides in (
                {"radius_m": 0.0}, {"radius_m": -0.1},
                {"radius_m": float("nan")}, {"max_altitude_m": 0.0},
                {"max_speed_m_s": 0.0}, {"max_speed_m_s": float("inf")},
                {"tick_seconds": 0.0}, {"tick_seconds": True},
                {"commitment_ticks": 0}, {"commitment_ticks": True},
                {"cooldown_ticks": -1}, {"planning_horizon": 0},
                {"planning_horizon": 1.5}, {"commitment_ticks": 1,
                                            "cooldown_ticks": 0}):
            options = dict(max_altitude_m=3.0, planner_sample_count=8,
                           starts=[(1.0, 1.0, 1.0)])
            options.update(overrides)
            if overrides == {"commitment_ticks": 1, "cooldown_ticks": 0}:
                # Valid boundary case must construct successfully.
                with self.subTest(valid=overrides):
                    engine = ContinuousUrbanSimulationEngine(
                        scene, config, **options)
                    self.assertEqual(engine.commitment_ticks, 1)
                    self.assertEqual(engine.cooldown_ticks, 0)
                continue
            with self.subTest(overrides=overrides):
                with self.assertRaises(ValueError):
                    ContinuousUrbanSimulationEngine(scene, config, **options)

    def test_order_lifecycle_through_continuous_paths(self):
        scene = UrbanScene(12, 10, buildings=[
            {"x": 5.0, "y": 2.0, "width": 1.5, "depth": 6.0, "height": 4.0}])
        engine = self.engine(scene=scene, starts=[(0.37, 4.41, 1.13)],
                             max_altitude_m=6.0, planner_sample_count=96)
        task_id = engine.add_order(
            (0.37, 4.41, 1.13), (10.37, 4.41, 2.13), priority=0,
            reward=5.0, deadline_ticks=60)
        self.assertEqual(task_id, 0)
        pending = engine.snapshot()
        self.assertEqual(pending["orders"], [])
        self.assertEqual(pending["pending_orders"][0]["status"], "pending")
        engine.step()
        snapshot = engine.snapshot()
        self.assertEqual(snapshot["orders"][0]["status"], "delivering")
        self.assertEqual(snapshot["orders"][0]["drone_id"], 0)
        for _ in range(60):
            if engine.result()["completed_tasks"]:
                break
            engine.step()
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 1)
        self.assertEqual(result["admissions"], 1)
        self.assertEqual(result["rejected_tasks"], 0)
        self.assertEqual(result["revenue"], 5.0)
        self.assertEqual(result["penalties"], 0.0)
        self.assertEqual(result["net_profit"], 5.0)
        self.assertEqual(result["response_time_avg"], 0)
        events = [row["type"] for row in engine.event_log]
        expected = ("order_created", "order_admitted", "order_assigned",
                    "order_picked_up", "order_completed")
        self.assertEqual([events.index(kind) for kind in expected],
                         sorted(events.index(kind) for kind in expected))
        for kind in expected + ("tick_completed",):
            self.assertIn(kind, events)
        drone = engine.drones[0]
        self.assertEqual(drone.position, (10.37, 4.41, 2.13))
        self.assertTrue(any(not float(value).is_integer()
                            for point in drone.trail for value in point))
        self.assertEqual(engine._tasks[0].origin, (0.37, 4.41, 1.13))
        self.assertEqual(engine._tasks[0].destination, (10.37, 4.41, 2.13))
        scene_map = engine.planner.scene_map
        self.assertTrue(all(scene_map.is_segment_free(a, b)
                            for a, b in zip(drone.trail, drone.trail[1:])))
        self.assertNotIn("grid", engine.snapshot())
        self.assertNotIn("voxel_size_m", vars(engine))

    def test_deadline_penalty_metrics(self):
        engine = self.engine(starts=[(0.31, 0.41, 1.13)],
                             planner_sample_count=32)
        engine.add_order((0.31, 0.41, 1.13), (4.31, 0.41, 1.13), reward=5.0,
                         deadline_ticks=1, late_penalty=3.0)
        for _ in range(6):
            engine.step()
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 1)
        self.assertEqual(result["revenue"], 5.0)
        self.assertEqual(result["penalties"], 3.0)
        self.assertEqual(result["net_profit"], 2.0)
        self.assertEqual(result["late_completed_tasks"], 1)
        self.assertEqual(result["penalized_tasks"], 1)
        penalized = [row for row in engine.event_log
                     if row["type"] == "order_penalized"]
        self.assertEqual(len(penalized), 1)
        self.assertEqual(penalized[0]["amount"], 3.0)
        self.assertEqual(penalized[0]["reason"], "late_completion")
        self.assertEqual(engine._tasks[0].penalty_reason, "late_completion")
        # An on-time order with the same penalty configuration is not charged.
        on_time = self.engine(starts=[(0.31, 0.41, 1.13)],
                              planner_sample_count=32)
        on_time.add_order((0.31, 0.41, 1.13), (4.31, 0.41, 1.13), reward=5.0,
                          deadline_ticks=20, late_penalty=3.0)
        for _ in range(6):
            on_time.step()
        self.assertEqual(on_time.result()["penalties"], 0.0)
        self.assertEqual(on_time.result()["net_profit"], 5.0)
        self.assertEqual(on_time.result()["late_completed_tasks"], 0)

    def test_cancellation_and_invalid_order_inputs(self):
        engine = self.engine(starts=[(0.31, 0.41, 1.13)],
                             planner_sample_count=32)
        task_id = engine.add_order((0.31, 0.41, 1.13), (4.31, 0.41, 1.13))
        engine.cancel_order(task_id)
        engine.step()
        self.assertEqual(engine.result()["cancelled_tasks"], 1)
        self.assertIn("order_cancelled",
                      [row["type"] for row in engine.event_log])
        with self.assertRaises(ValueError):
            engine.cancel_order(999)
        # A picked-up/delivering order can no longer be cancelled.
        delivering = engine.add_order((0.31, 0.41, 1.13), (4.31, 0.41, 1.13))
        engine.step()
        self.assertEqual(
            {row["task_id"]: row["status"] for row in engine.snapshot()["orders"]}
            [delivering], "delivering")
        with self.assertRaises(ValueError):
            engine.cancel_order(delivering)
        for bad_order in (
                dict(origin=(float("nan"), 0, 0), destination=(1, 1, 1)),
                dict(origin=(0, 0), destination=(1, 1, 1)),
                dict(origin=(-1.0, 0.0, 0.0), destination=(1, 1, 1)),
                dict(origin=(0.31, 0.41, 1.13), destination=(4.31, 0.41, 1.13),
                     task_id=0),
                dict(origin=(0.31, 0.41, 1.13), destination=(4.31, 0.41, 1.13),
                     task_id=-1),
                dict(origin=(0.31, 0.41, 1.13), destination=(4.31, 0.41, 1.13),
                     priority=1.5),
                dict(origin=(0.31, 0.41, 1.13), destination=(4.31, 0.41, 1.13),
                     reward=-1.0),
                dict(origin=(0.31, 0.41, 1.13), destination=(4.31, 0.41, 1.13),
                     late_penalty=1.0),
                dict(origin=(0.31, 0.41, 1.13), destination=(4.31, 0.41, 1.13),
                     weight_kg=-0.5)):
            with self.subTest(order=bad_order):
                with self.assertRaises(ValueError):
                    engine.add_order(bad_order.pop("origin"),
                                     bad_order.pop("destination"), **bad_order)
        limited = self.engine(starts=[(0.31, 0.41, 1.13)],
                              planner_sample_count=32, pending_limit=1)
        limited.add_order((0.31, 0.41, 1.13), (4.31, 0.41, 1.13))
        with self.assertRaises(OverflowError):
            limited.add_order((0.31, 0.41, 1.13), (4.31, 0.41, 1.13))
        self.assertEqual(len(limited.session_log["inputs"]), 1)

    def test_waiting_order_expires_with_penalty(self):
        buildings = [
            {"x": 4.5, "y": 4.5, "width": 3.0, "depth": 0.5, "height": 3.0},
            {"x": 4.5, "y": 7.0, "width": 3.0, "depth": 0.5, "height": 3.0},
            {"x": 4.5, "y": 5.0, "width": 0.5, "depth": 2.0, "height": 3.0},
            {"x": 7.0, "y": 5.0, "width": 0.5, "depth": 2.0, "height": 3.0}]
        engine = self.engine(scene=UrbanScene(12, 12, buildings=buildings),
                             starts=[(1.0, 1.0, 1.0)], max_altitude_m=3.0,
                             max_wait=1, planner_sample_count=128)
        engine.add_order((6.0, 6.0, 1.0), (1.0, 2.0, 1.0), reward=5.0,
                         deadline_ticks=0, late_penalty=2.0)
        for _ in range(4):
            engine.step()
        result = engine.result()
        self.assertEqual(result["expired_tasks"], 1)
        self.assertEqual(result["waiting_tasks"], 0)
        self.assertEqual(result["completed_tasks"], 0)
        self.assertEqual(result["revenue"], 0.0)
        self.assertEqual(result["penalties"], 2.0)
        self.assertEqual(result["net_profit"], -2.0)
        self.assertEqual(engine._tasks[0].penalty_reason, "expired")
        events = [row for row in engine.event_log]
        self.assertNotIn("order_assigned", [row["type"] for row in events])
        self.assertIn("order_expired", [row["type"] for row in events])
        self.assertTrue(any(row["type"] == "order_penalized"
                            and row["reason"] == "expired" for row in events))

    def test_admission_hysteresis_and_queue_limit(self):
        engine = self.engine(starts=[(0.37, 0.41, 1.13)], queue_limit=2,
                             max_wait=None, planner_sample_count=32)
        for index in range(4):
            engine.add_order((0.37, 0.41, 1.13),
                             (4.0 + 0.5 * index, 0.41, 1.13))
        engine.step()
        result = engine.result()
        self.assertEqual(result["admissions"], 2)
        self.assertEqual(result["rejected_tasks"], 2)
        self.assertLessEqual(result["waiting_tasks"], 2)
        rejected = [row for row in engine.event_log
                    if row["type"] == "order_rejected"]
        self.assertEqual(len(rejected), 2)
        self.assertTrue(all(row["reason"] == "queue_capacity"
                            for row in rejected))

    def test_idle_hold_and_route_failure_are_safe(self):
        engine = self.engine(
            count=2, scene=UrbanScene(8, 6),
            starts=[(0.37, 0.41, 1.13), (3.63, 2.17, 1.6)],
            planner_sample_count=24)
        for _ in range(3):
            engine.step()
        self.assertEqual([drone.position for drone in engine.drones],
                         engine.starts)
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 0)
        self.assertEqual(result["route_failures"], 0)
        self.assertEqual(result["safety_holds"], 0)
        self.assertEqual(
            len([row for row in engine.event_log
                 if row["type"] == "tick_completed"]), 3)
        failing = self.engine(starts=[(0.37, 0.41, 1.13)],
                              planner_sample_count=24)
        failing.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13))
        with patch.object(failing.planner, "plan_fleet",
                          return_value=[None]) as mocked:
            failing.step()
        self.assertTrue(mocked.called)
        self.assertEqual(failing.drones[0].position, (0.37, 0.41, 1.13))
        self.assertEqual(failing.result()["route_failures"], 1)
        self.assertEqual(failing.result()["safety_holds"], 0)
        self.assertIn("route_blocked",
                      [row["type"] for row in failing.event_log])
        self.assertEqual(failing.snapshot()["drones"][0]["blocked_reason"],
                         "no_safe_route")
        self.assertEqual(failing.snapshot()["drones"][0]["blocked_ticks"], 1)

    def test_crossing_orders_respect_continuous_separation(self):
        engine = self.engine(
            count=2, scene=UrbanScene(8, 8),
            starts=[(0.5, 3.0, 1.0), (3.0, 0.5, 1.0)],
            planner_sample_count=32)
        engine.add_order((0.5, 3.0, 1.0), (6.5, 3.0, 1.0))
        engine.add_order((3.0, 0.5, 1.0), (3.0, 6.5, 1.0))
        for _ in range(25):
            engine.step()
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 2)
        self.assertEqual(result["safety_holds"], 0)
        self.assertGreaterEqual(result["minimum_separation_m"],
                                2 * engine.radius_m - 1e-10)
        first, second = engine.drones
        self.assertEqual(len(first.trail), len(second.trail))
        for tick in range(len(first.trail) - 1):
            self.assertGreaterEqual(
                minimum_segment_separation(
                    first.trail[tick], first.trail[tick + 1],
                    second.trail[tick], second.trail[tick + 1]),
                2 * engine.radius_m - 1e-10)
        self.assertTrue(any(not float(value).is_integer()
                            for point in first.trail for value in point))

    def test_unsafe_fleet_route_is_held_by_continuous_guard(self):
        engine = self.engine(
            count=2, scene=UrbanScene(8, 6),
            starts=[(0.37, 0.41, 1.13), (3.63, 2.17, 1.6)],
            planner_sample_count=24)
        engine.add_order((0.37, 0.41, 1.13), (5.37, 0.41, 1.13))
        engine.add_order((3.63, 2.17, 1.6), (5.37, 4.17, 1.6))
        first_start = engine.starts[0]

        def unsafe(requests, **kwargs):
            return [[requests[0][0], requests[0][0]],
                    [requests[1][0], requests[0][0]]]

        with patch.object(engine.planner, "plan_fleet", side_effect=unsafe):
            engine.step()
        self.assertEqual([drone.position for drone in engine.drones],
                         engine.starts)
        self.assertEqual(engine.result()["safety_holds"], 1)
        held = [row for row in engine.event_log if row["type"] == "fleet_held"]
        self.assertEqual(held[-1]["reason"], "continuous_separation_guard")
        self.assertNotEqual(first_start, engine.starts[1])

    def test_result_snapshot_shape_and_growth_options(self):
        engine = self.engine(starts=[(0.37, 0.41, 1.13)],
                             planner_sample_count=32)
        engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13))
        engine.step()
        snapshot = engine.snapshot()
        for key in ("mode", "tick", "orders", "drones", "planner", "capacity",
                    "pending_orders", "waiting", "summary", "stats",
                    "recent_events", "urban_scene"):
            self.assertIn(key, snapshot)
        self.assertNotIn("grid", snapshot)
        # Continuous mode exposes world-coordinate obstacle state (empty here);
        # it is not the legacy voxel obstacle list.
        self.assertEqual(snapshot["obstacles"], [])
        self.assertEqual(snapshot["scheduled_obstacles"], [])
        self.assertNotIn("trail", snapshot["drones"][0])
        self.assertIn("trail", engine.snapshot(include_trails=True)["drones"][0])
        self.assertLessEqual(
            len(engine.snapshot(trail_limit=2)["drones"][0]["trail"]), 2)
        drone = snapshot["drones"][0]
        for key in ("position", "previous_position", "path", "task_id",
                    "status", "blocked_reason", "blocked_ticks"):
            self.assertIn(key, drone)
        self.assertTrue(all(isinstance(value, float)
                            for value in drone["position"]))
        planner = snapshot["planner"]
        for key in ("coordinate_space", "max_step_m", "tick_seconds",
                    "planning_horizon", "node_count", "edge_count",
                    "fleet_planner", "solver", "admission_policy"):
            self.assertIn(key, planner)
        self.assertNotIn("voxel_size_m", planner)
        result = engine.result()
        for key in ("completed_tasks", "rejected_tasks", "expired_tasks",
                    "cancelled_tasks", "waiting_tasks", "revenue", "penalties",
                    "net_profit", "late_completed_tasks", "penalized_tasks",
                    "minimum_separation_m", "busy_utilization",
                    "path_efficiency", "completion_rate", "admission_rate"):
            self.assertIn(key, result)
        self.assertIsNone(engine.step(return_snapshot=False))
        with self.assertRaises(ValueError):
            engine.snapshot(history_limit=-1)
        with self.assertRaises(ValueError):
            engine.snapshot(trail_limit=513)

    def test_session_log_replay_roundtrip_and_determinism(self):
        engine = self.engine(scene=UrbanScene(10, 6),
                             starts=[(0.37, 0.41, 1.13)],
                             planner_sample_count=32)
        first = engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13),
                                 reward=5.0, deadline_ticks=10,
                                 late_penalty=1.0)
        second = engine.add_order((4.37, 1.41, 1.13), (7.37, 1.41, 1.13),
                                  priority=1)
        engine.cancel_order(second)
        for _ in range(3):
            engine.step()
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["schema_version"], 1)
        self.assertEqual(log["mode"], "continuous_3d")
        for key in ("radius_m", "tick_seconds", "max_speed_m_s",
                    "planner_sample_count", "planner_seed", "planning_horizon"):
            self.assertIn(key, log["options"])
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(ContinuousUrbanSimulationEngine.from_session_log(
            log).snapshot(), clone.snapshot())
        partial = ContinuousUrbanSimulationEngine.from_session_log(
            log, ticks=1)
        self.assertEqual(partial.tick, 1)
        self.assertEqual(partial.snapshot()["mode"], "continuous_3d")
        self.assertEqual(engine._tasks[first].task_id, first)
        with self.assertRaises(ValueError):
            ContinuousUrbanSimulationEngine.from_session_log(
                {**log, "mode": "3d"})
        with self.assertRaises(ValueError):
            ContinuousUrbanSimulationEngine.from_session_log(
                {**log, "schema_version": 2})

    def test_all_registered_assignment_policies_handle_continuous_context(self):
        for solver in assignment_policy_names():
            with self.subTest(solver=solver):
                engine = self.engine(starts=[(0.37, 0.41, 1.13)],
                                     solver=solver, planner_sample_count=24)
                engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13),
                                 reward=5.0, deadline_ticks=20,
                                 late_penalty=1.0)
                try:
                    for _ in range(8):
                        engine.step()
                except RuntimeError as exc:
                    # ``scipy`` is registered even when SciPy is not installed;
                    # its policy raises at solve time.  Treat that optional
                    # dependency as skipped, matching the registry's intent.
                    if "Install SciPy" in str(exc):
                        self.skipTest(f"{solver} dependency not installed")
                    raise
                self.assertEqual(engine.result()["completed_tasks"], 1)


if __name__ == "__main__":
    unittest.main()
