"""Fast checks for continuous-engine trajectory smoothing and dynamics limits."""
import json
import math
import unittest

from drone_swarm_sim import trajectory as trajectory_module
from drone_swarm_sim.continuous_session import (
    TRAJECTORY_SAMPLES,
    ContinuousUrbanSimulationEngine,
)
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.motion import (
    MAX_EASING_ACCELERATION,
    MAX_EASING_SPEED,
    minimum_segment_separation,
)
from drone_swarm_sim.urban import UrbanScene


def make_engine(*, count=1, scene=None, starts=None, **options):
    if scene is None:
        scene = UrbanScene(12, 8)
    config = SimulationConfig(
        drone_count=count, arrival_rate=0,
        queue_limit=options.pop("queue_limit", 8),
        max_wait=options.pop("max_wait", None),
        planning_horizon=options.pop("config_horizon", None),
        solver=options.pop("solver", "python"))
    defaults = dict(max_altitude_m=4.0, radius_m=0.15, tick_seconds=1.0,
                    max_speed_m_s=2.0, planner_sample_count=32)
    defaults.update(options)
    return ContinuousUrbanSimulationEngine(
        scene, config, starts=starts, **defaults)


class ContinuousTrajectoryTests(unittest.TestCase):
    def test_default_linear_none_behavior_unchanged(self):
        starts = [(0.37, 0.41, 1.13)]
        default = make_engine(starts=starts)
        explicit = make_engine(
            starts=starts, trajectory="linear", dynamics="none",
            dynamics_max_speed_m_s=2.0,
            dynamics_max_acceleration_m_s2=4.0)
        for engine in (default, explicit):
            engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13),
                             reward=5.0)
        for _ in range(4):
            default.step(return_snapshot=False)
            explicit.step(return_snapshot=False)
            self.assertEqual([d.position for d in default.drones],
                             [d.position for d in explicit.drones])
        self.assertEqual(default.snapshot(include_trails=True),
                         explicit.snapshot(include_trails=True))
        self.assertEqual(default.event_log, explicit.event_log)
        self.assertEqual(default.result(), explicit.result())
        self.assertEqual(default.last_trajectories, {})
        self.assertEqual(default.trajectory_name, "linear")
        self.assertEqual(default.dynamics_name, "none")
        self.assertEqual(default.max_step_m, 2.0)
        result = default.result()
        for key in ("trajectory_curves", "trajectory_fallbacks",
                    "dynamics_holds", "dynamics_fallbacks"):
            self.assertEqual(result[key], 0)
        planner = default.snapshot()["planner"]
        self.assertEqual(planner["trajectory"], "linear")
        self.assertEqual(planner["dynamics"], "none")
        self.assertEqual(planner["dynamics_max_speed_m_s"], 2.0)
        self.assertEqual(planner["dynamics_max_acceleration_m_s2"], 4.0)
        log = default.session_log
        self.assertEqual(log["options"]["trajectory"], "linear")
        self.assertEqual(log["options"]["dynamics"], "none")
        self.assertEqual(log["options"]["dynamics_max_speed_m_s"], 2.0)
        self.assertEqual(log["options"]["dynamics_max_acceleration_m_s2"], 4.0)

    def test_old_log_without_trajectory_or_dynamics_options_defaults(self):
        engine = make_engine(starts=[(0.37, 0.41, 1.13)])
        engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13))
        for _ in range(3):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        for key in ("trajectory", "dynamics", "dynamics_max_speed_m_s",
                    "dynamics_max_acceleration_m_s2"):
            del log["options"][key]
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.trajectory_name, "linear")
        self.assertEqual(clone.dynamics_name, "none")
        self.assertEqual(clone.dynamics_max_speed_m_s, 2.0)
        self.assertEqual(clone.dynamics_max_acceleration_m_s2, 4.0)
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)

    def test_catmull_rom_curves_have_exact_endpoints_and_are_map_free(self):
        smoother = trajectory_module.get_trajectory_smoother("catmull_rom")
        start, end = (0.37, 0.41, 1.13), (2.37, 1.41, 1.13)
        curve = smoother.sample((0.0, 0.0, 1.13), start, end,
                                (3.37, 2.41, 1.13), samples=17)
        self.assertEqual(curve[0], start)
        self.assertEqual(curve[-1], end)
        self.assertEqual(len(curve), 17)

        engine = make_engine(
            scene=UrbanScene(12, 8), starts=[start],
            trajectory="catmull_rom")
        engine.add_order(start, (7.37, 4.41, 1.13))
        saw_curve = False
        curve_ticks = 0
        for _ in range(30):
            old = engine.drones[0].position
            engine.step(return_snapshot=False)
            new = engine.drones[0].position
            curves = engine.last_trajectories
            if curves:
                saw_curve = True
                curve_ticks += 1
                self.assertEqual(set(curves), {0})
                points = curves[0]
                self.assertEqual(len(points), TRAJECTORY_SAMPLES)
                self.assertEqual(points[0], old)
                self.assertEqual(points[-1], new)
                self.assertTrue(all(len(p) == 3
                                    and all(math.isfinite(v) for v in p)
                                    for p in points))
                self.assertTrue(engine.planner.scene_map.is_polyline_free(points))
                snapshot = engine.snapshot()
                self.assertIn("last_trajectories", snapshot)
                self.assertEqual(snapshot["last_trajectories"][0],
                                 [list(p) for p in points])
            else:
                self.assertEqual(curves, {})
            if engine.result()["completed_tasks"]:
                break
        self.assertTrue(saw_curve)
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 1)
        self.assertGreater(result["trajectory_curves"], 0)
        self.assertEqual(result["trajectory_curves"], curve_ticks)
        self.assertEqual(result["trajectory_fallbacks"], 0)
        self.assertEqual(result["trajectory_conflicts"], 0)

    def test_curve_into_building_falls_back_for_whole_tick(self):
        class BuildingBulge:
            def sample(self, previous, start, end, following, *,
                       samples=TRAJECTORY_SAMPLES):
                result = [tuple(float(v) for v in start)]
                result.extend([(5.0, 5.0, 1.0)] * (samples - 2))
                result.append(tuple(float(v) for v in end))
                return result

        trajectory_module.register_trajectory_smoother(
            "test_continuous_building_bulge", BuildingBulge())
        try:
            scene = UrbanScene(10, 8, buildings=[
                {"x": 4.0, "y": 4.0, "width": 2.0, "depth": 2.0,
                 "height": 3.0}])
            linear = make_engine(scene=scene, starts=[(1.0, 1.0, 1.0)])
            smooth = make_engine(
                scene=scene, starts=[(1.0, 1.0, 1.0)],
                trajectory="test_continuous_building_bulge")
            for engine in (linear, smooth):
                engine.add_order((1.0, 1.0, 1.0), (8.0, 1.0, 1.0))
            for _ in range(4):
                linear.step(return_snapshot=False)
                smooth.step(return_snapshot=False)
                self.assertEqual([d.position for d in linear.drones],
                                 [d.position for d in smooth.drones])
                self.assertEqual(smooth.last_trajectories, {})
                self.assertEqual(linear.last_trajectories, {})
            result = smooth.result()
            self.assertGreater(result["trajectory_fallbacks"], 0)
            self.assertEqual(result["trajectory_curves"], 0)
            self.assertEqual(result["dynamics_holds"], 0)
            self.assertEqual(result["collisions"], 0)
            self.assertEqual(smooth.snapshot().get("last_trajectories"), None)
        finally:
            trajectory_module.unregister_trajectory_smoother(
                "test_continuous_building_bulge")

    def test_curve_failing_pairwise_separation_is_rejected(self):
        class Converge:
            def sample(self, previous, start, end, following, *,
                       samples=TRAJECTORY_SAMPLES):
                result = [tuple(float(v) for v in start)]
                for index in range(1, samples - 1):
                    u = index / (samples - 1)
                    result.append((u, 0.5, 1.0))
                result.append(tuple(float(v) for v in end))
                return result

        trajectory_module.register_trajectory_smoother(
            "test_continuous_converge", Converge())
        try:
            engine = make_engine(
                count=2, scene=UrbanScene(8, 8),
                starts=[(0.0, 0.0, 1.0), (0.0, 2.0, 1.0)],
                trajectory="test_continuous_converge")
            old = [(0.0, 0.0, 1.0), (0.0, 2.0, 1.0)]
            nxt = [(1.0, 0.0, 1.0), (1.0, 2.0, 1.0)]
            plans = [[old[0], nxt[0]], [old[1], nxt[1]]]
            self.assertIsNone(engine._trajectory_curves(old, nxt, plans))
        finally:
            trajectory_module.unregister_trajectory_smoother(
                "test_continuous_converge")

    def test_trajectory_and_dynamics_option_validation(self):
        scene = UrbanScene(8, 6)
        config = SimulationConfig(drone_count=1, arrival_rate=0)
        base = dict(starts=[(1.0, 1.0, 1.0)], max_altitude_m=3.0,
                    planner_sample_count=8)
        for overrides in (
                {"trajectory": "does_not_exist"},
                {"trajectory": None}, {"trajectory": 3},
                {"trajectory": ""},
                {"dynamics": "does_not_exist"},
                {"dynamics": None}, {"dynamics": 3}, {"dynamics": ""},
                {"dynamics": "limits", "dynamics_max_speed_m_s": 0.0},
                {"dynamics": "limits", "dynamics_max_speed_m_s": -1.0},
                {"dynamics": "limits", "dynamics_max_speed_m_s": True},
                {"dynamics": "limits", "dynamics_max_speed_m_s": float("nan")},
                {"dynamics": "limits", "dynamics_max_speed_m_s": float("inf")},
                {"dynamics": "limits", "dynamics_max_acceleration_m_s2": 0.0},
                {"dynamics": "limits",
                 "dynamics_max_acceleration_m_s2": float("inf")}):
            with self.subTest(overrides=overrides):
                with self.assertRaises(ValueError):
                    ContinuousUrbanSimulationEngine(
                        scene, config, **base, **overrides)

    def test_curve_fallback_is_not_published_or_counted_with_dynamics(self):
        class Detour:
            def sample(self, previous, start, end, following, *,
                       samples=TRAJECTORY_SAMPLES):
                result = [tuple(float(v) for v in start)]
                for index in range(1, samples - 1):
                    u = index / (samples - 1)
                    result.append((
                        start[0] + (end[0] - start[0]) * u,
                        start[1] + (end[1] - start[1]) * u
                        + 0.15 * math.sin(math.pi * u),
                        start[2] + (end[2] - start[2]) * u))
                result.append(tuple(float(v) for v in end))
                return result

        trajectory_module.register_trajectory_smoother(
            "test_continuous_detour", Detour())
        try:
            linear = make_engine(
                starts=[(0.37, 0.41, 1.13)],
                dynamics="limits", dynamics_max_speed_m_s=2.0,
                dynamics_max_acceleration_m_s2=4.0)
            smooth = make_engine(
                starts=[(0.37, 0.41, 1.13)],
                trajectory="test_continuous_detour",
                dynamics="limits", dynamics_max_speed_m_s=2.0,
                dynamics_max_acceleration_m_s2=4.0)
            for engine in (linear, smooth):
                engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13))
            for _ in range(3):
                linear.step(return_snapshot=False)
                smooth.step(return_snapshot=False)
                self.assertEqual([d.position for d in linear.drones],
                                 [d.position for d in smooth.drones])
                self.assertEqual(smooth.last_trajectories, {})
            result = smooth.result()
            self.assertGreater(result["dynamics_fallbacks"], 0)
            self.assertEqual(result["trajectory_curves"], 0)
            self.assertEqual(result["dynamics_holds"], 0)
            self.assertEqual(result["collisions"], 0)
            self.assertEqual(linear.result()["dynamics_holds"], 0)
        finally:
            trajectory_module.unregister_trajectory_smoother(
                "test_continuous_detour")


class ContinuousDynamicsTests(unittest.TestCase):
    def test_max_step_contract_with_and_without_dynamics(self):
        nominal = make_engine()
        self.assertEqual(nominal.max_step_m, 2.0)
        self.assertEqual(nominal.snapshot()["planner"]["max_step_m"], 2.0)

        # Sufficient limits leave the nominal planner step unchanged.
        permissive = make_engine(dynamics="limits",
                                 dynamics_max_speed_m_s=100.0,
                                 dynamics_max_acceleration_m_s2=1000.0)
        self.assertEqual(permissive.max_step_m, 2.0)

        # Default limits (2 m/s, 4 m/s^2) settle the planner step to the
        # rest-to-rest distance allowed in one 1 s tick.
        default_limits = make_engine(dynamics="limits")
        expected = min(
            2.0,
            2.0 * 1.0 / MAX_EASING_SPEED,
            4.0 * 1.0 * 1.0 / MAX_EASING_ACCELERATION)
        self.assertAlmostEqual(default_limits.max_step_m, expected)
        self.assertAlmostEqual(
            default_limits.snapshot()["planner"]["max_step_m"], expected)

    def test_sufficient_bounds_accept_moves_and_match_baseline(self):
        starts = [(0.37, 0.41, 1.13)]
        baseline = make_engine(starts=starts)
        limits = make_engine(
            starts=starts, dynamics="limits",
            dynamics_max_speed_m_s=100.0,
            dynamics_max_acceleration_m_s2=1000.0)
        for engine in (baseline, limits):
            engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13))
        for _ in range(4):
            baseline.step(return_snapshot=False)
            limits.step(return_snapshot=False)
            self.assertEqual([d.position for d in baseline.drones],
                             [d.position for d in limits.drones])
        self.assertEqual(limits.result()["dynamics_holds"], 0)
        self.assertEqual(limits.result()["dynamics_fallbacks"], 0)
        self.assertEqual(limits.result()["collisions"], 0)
        self.assertEqual(baseline.result()["dynamics_holds"], 0)

    def test_default_limits_accept_derived_step_and_complete(self):
        engine = make_engine(
            starts=[(0.37, 0.41, 1.13)], dynamics="limits")
        engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13))
        for _ in range(40):
            engine.step(return_snapshot=False)
            if engine.result()["completed_tasks"]:
                break
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 1)
        self.assertEqual(result["dynamics_holds"], 0)
        self.assertEqual(result["dynamics_fallbacks"], 0)
        self.assertEqual(result["safety_holds"], 0)
        self.assertEqual(result["collisions"], 0)

    def test_strict_bounds_hold_fleet_and_record_stats(self):
        engine = make_engine(
            count=2, scene=UrbanScene(8, 6),
            starts=[(0.37, 0.41, 1.13), (3.63, 2.17, 1.6)],
            dynamics="limits", dynamics_max_speed_m_s=0.01,
            dynamics_max_acceleration_m_s2=0.01)
        # The planner settles below the tiny strict limits; commit a nominal
        # straight step to exercise the rejection/hold path of the guard.
        self.assertLess(engine.max_step_m, 0.01)
        engine.max_step_m = engine.max_speed_m_s * engine.tick_seconds
        engine.add_order((0.37, 0.41, 1.13), (5.37, 0.41, 1.13))
        starts = [d.position for d in engine.drones]
        for _ in range(2):
            engine.step(return_snapshot=False)
            self.assertEqual([d.position for d in engine.drones], starts)
            self.assertEqual(engine.last_trajectories, {})
        result = engine.result()
        self.assertGreater(result["dynamics_holds"], 0)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["separation_conflicts"], 0)
        guard_events = [
            event for event in engine.event_log
            if event["type"] == "fleet_held"
            and event.get("reason") == "dynamics_guard"]
        self.assertTrue(guard_events)
        self.assertAlmostEqual(result["minimum_separation_m"],
                               minimum_segment_separation(
                                   starts[0], starts[0],
                                   starts[1], starts[1]))

    def test_session_log_snapshot_and_replay_include_options_and_curves(self):
        engine = make_engine(
            starts=[(0.37, 0.41, 1.13)],
            trajectory="catmull_rom", dynamics="limits",
            dynamics_max_speed_m_s=100.0,
            dynamics_max_acceleration_m_s2=1000.0)
        engine.add_order((0.37, 0.41, 1.13), (4.37, 2.41, 1.13))
        saw_curve = False
        for _ in range(4):
            engine.step(return_snapshot=False)
            saw_curve = saw_curve or bool(engine.last_trajectories)
        self.assertTrue(saw_curve)
        log = json.loads(json.dumps(engine.session_log))
        options = log["options"]
        self.assertEqual(options["trajectory"], "catmull_rom")
        self.assertEqual(options["dynamics"], "limits")
        self.assertEqual(options["dynamics_max_speed_m_s"], 100.0)
        self.assertEqual(options["dynamics_max_acceleration_m_s2"], 1000.0)
        planner = engine.snapshot()["planner"]
        self.assertEqual(planner["trajectory"], "catmull_rom")
        self.assertEqual(planner["dynamics"], "limits")
        self.assertEqual(planner["dynamics_max_speed_m_s"], 100.0)
        self.assertEqual(planner["dynamics_max_acceleration_m_s2"], 1000.0)
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.trajectory_name, "catmull_rom")
        self.assertEqual(clone.dynamics_name, "limits")
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone.last_trajectories, engine.last_trajectories)

    def test_curves_do_not_change_resource_battery_or_separation_guards(self):
        starts = [(0.37, 0.41, 1.13)]
        linear = make_engine(
            starts=starts, resource_model="basic")
        smooth = make_engine(
            starts=starts, resource_model="basic",
            trajectory="catmull_rom")
        for engine in (linear, smooth):
            engine.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13),
                             weight_kg=1.0)
        for _ in range(4):
            linear.step(return_snapshot=False)
            smooth.step(return_snapshot=False)
            self.assertEqual([d.position for d in linear.drones],
                             [d.position for d in smooth.drones])
            self.assertEqual([d.trail for d in linear.drones],
                             [d.trail for d in smooth.drones])
            self.assertEqual(linear._battery_wh, smooth._battery_wh)
        self.assertEqual(linear.result()["resource_holds"],
                         smooth.result()["resource_holds"])
        self.assertEqual(smooth.result()["safety_holds"], 0)
        self.assertEqual(smooth.result()["collisions"], 0)

        # Dynamics limits plus a resource model also complete with valid
        # nonnegative batteries and unchanged separation safeguards.
        limited = make_engine(
            starts=starts, resource_model="basic",
            trajectory="catmull_rom", dynamics="limits",
            dynamics_max_speed_m_s=100.0,
            dynamics_max_acceleration_m_s2=1000.0)
        limited.add_order((0.37, 0.41, 1.13), (4.37, 0.41, 1.13),
                          weight_kg=1.0)
        for _ in range(10):
            limited.step(return_snapshot=False)
            if limited.result()["completed_tasks"]:
                break
        result = limited.result()
        self.assertEqual(result["completed_tasks"], 1)
        self.assertEqual(result["resource_holds"], 0)
        self.assertEqual(result["dynamics_holds"], 0)
        self.assertEqual(result["collisions"], 0)
        for value in limited._battery_wh.values():
            self.assertGreaterEqual(value, 0.0)
            self.assertLessEqual(value,
                                 limited.resource_battery_capacity_wh)


if __name__ == "__main__":
    unittest.main()
