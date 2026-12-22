"""Fast checks for resources and pricing in the continuous 3D engine."""
import json
import math
import unittest

from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.policies import assignment_policy_names
from drone_swarm_sim.urban import UrbanScene


def expected_ride_hailing(distance_m, weight_kg, priority, *,
                          base_fare=5.0, per_meter=0.2,
                          weight_fee_per_kg=2.0, priority_surcharge=0.2):
    return max(0.0, (base_fare + per_meter * distance_m
                     + weight_fee_per_kg * weight_kg)
               * (1.0 + priority_surcharge * priority))


class ContinuousEngineHelper(unittest.TestCase):
    start = (0.37, 0.41, 1.13)

    def engine(self, *, count=1, scene=None, starts=None, solver="python",
               **options):
        if scene is None:
            scene = UrbanScene(12, 8)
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
            scene, config,
            starts=starts if starts is not None else [self.start],
            **defaults)


class ContinuousResourceTests(ContinuousEngineHelper):
    def test_defaults_have_no_resources_and_no_battery_fields(self):
        engine = self.engine()
        self.assertEqual(engine.resource_model_name, "none")
        self.assertFalse(engine._resource_enabled)
        engine.add_order(self.start, (4.37, 0.41, 1.13), reward=5.0)
        engine.step(return_snapshot=False)
        snapshot = engine.snapshot()
        planner = snapshot["planner"]
        self.assertEqual(planner["resource_model"], "none")
        self.assertEqual(planner["resource_payload_capacity_kg"], 5.0)
        self.assertEqual(planner["resource_battery_capacity_wh"], 500.0)
        for key in ("resource_energy_per_meter_wh",
                    "resource_payload_energy_factor",
                    "resource_battery_reserve_fraction",
                    "resource_idle_recharge_wh_per_tick"):
            self.assertIn(key, planner)
        self.assertNotIn("battery_wh", snapshot["drones"][0])
        self.assertNotIn("payload_weight_kg", snapshot["drones"][0])
        options = engine.session_log["options"]
        self.assertEqual(options["resource_model"], "none")
        for key in ("resource_payload_capacity_kg",
                    "resource_battery_capacity_wh",
                    "resource_energy_per_meter_wh",
                    "resource_payload_energy_factor",
                    "resource_battery_reserve_fraction",
                    "resource_idle_recharge_wh_per_tick"):
            self.assertIn(key, options)
        result = engine.result()
        self.assertEqual(result["resource_holds"], 0)
        self.assertEqual(result["resource_infeasible_pairs"], 0)

    def test_resource_settings_visible_and_overweight_order_filtered(self):
        engine = self.engine(
            resource_model="basic", resource_payload_capacity_kg=2.0,
            resource_battery_capacity_wh=1000.0,
            resource_battery_reserve_fraction=0.0)
        overweight = engine.add_order(
            self.start, (4.37, 0.41, 1.13), priority=5, weight_kg=3.0)
        normal = engine.add_order(
            self.start, (4.37, 0.41, 1.13), weight_kg=1.0)
        for _ in range(12):
            engine.step(return_snapshot=False)
            if engine._tasks[normal].status == "completed":
                break
        self.assertEqual(engine._tasks[overweight].status, "waiting")
        self.assertIsNone(engine._tasks[overweight].drone_id)
        self.assertEqual(engine._tasks[normal].status, "completed")
        self.assertGreater(engine.result()["resource_infeasible_pairs"], 0)
        snapshot = engine.snapshot()
        planner = snapshot["planner"]
        self.assertEqual(planner["resource_model"], "basic")
        self.assertEqual(planner["resource_payload_capacity_kg"], 2.0)
        self.assertEqual(planner["resource_battery_capacity_wh"], 1000.0)
        self.assertEqual(planner["resource_battery_reserve_fraction"], 0.0)
        drone = snapshot["drones"][0]
        self.assertEqual(drone["battery_capacity_wh"], 1000.0)
        self.assertEqual(drone["payload_capacity_kg"], 2.0)
        self.assertEqual(drone["payload_weight_kg"], 0.0)
        self.assertIn("battery_wh", drone)
        self.assertEqual(engine.session_log["options"]["resource_model"],
                         "basic")

    def test_insufficient_battery_pair_is_marked_infeasible(self):
        engine = self.engine(
            resource_model="basic", resource_battery_capacity_wh=10.0,
            resource_energy_per_meter_wh=1.0,
            resource_payload_energy_factor=0.0,
            resource_battery_reserve_fraction=0.0,
            resource_idle_recharge_wh_per_tick=0.0)
        # Pickup estimate ~8 m plus delivery estimate ~6 m exceeds 10 Wh.
        far = engine.add_order(
            (7.0, 0.41, 1.13), (7.0, 5.0, 1.13), priority=5)
        near = engine.add_order(self.start, (1.37, 0.41, 1.13))
        for _ in range(10):
            engine.step(return_snapshot=False)
            if engine._tasks[near].status == "completed":
                break
        self.assertEqual(engine._tasks[far].status, "waiting")
        self.assertIsNone(engine._tasks[far].drone_id)
        self.assertEqual(engine._tasks[near].status, "completed")
        self.assertGreater(engine.result()["resource_infeasible_pairs"], 0)

    def test_overweight_pair_filtered_for_all_assignment_policies(self):
        for solver in assignment_policy_names():
            with self.subTest(solver=solver):
                engine = self.engine(
                    solver=solver, resource_model="basic",
                    resource_payload_capacity_kg=2.0,
                    resource_battery_capacity_wh=1000.0,
                    resource_battery_reserve_fraction=0.0)
                overweight = engine.add_order(
                    self.start, (4.37, 0.41, 1.13), priority=5,
                    weight_kg=3.0)
                normal = engine.add_order(
                    self.start, (4.37, 0.41, 1.13), weight_kg=1.0)
                try:
                    for _ in range(12):
                        engine.step(return_snapshot=False)
                        if engine._tasks[normal].status == "completed":
                            break
                except RuntimeError as exc:
                    if "Install SciPy" in str(exc):
                        continue
                    raise
                self.assertEqual(engine._tasks[overweight].status, "waiting")
                self.assertIsNone(engine._tasks[overweight].drone_id)
                self.assertEqual(engine._tasks[normal].status, "completed")

    def test_battery_consumed_loaded_and_recharged_while_stationary(self):
        engine = self.engine(
            resource_model="basic", resource_battery_capacity_wh=100.0,
            resource_energy_per_meter_wh=2.0,
            resource_payload_energy_factor=0.5,
            resource_battery_reserve_fraction=0.0,
            resource_idle_recharge_wh_per_tick=1.0)
        engine.add_order(self.start, (4.37, 0.41, 1.13), weight_kg=2.0)
        engine.step(return_snapshot=False)
        # First step moves 2 m loaded; multiplier is 1 + 0.5 * 2 = 2.
        self.assertAlmostEqual(engine._battery_wh[0], 100.0 - 2.0 * 2.0 * 2.0,
                               places=9)
        self.assertEqual(engine.snapshot()["drones"][0]["payload_weight_kg"],
                         2.0)
        engine.step(return_snapshot=False)
        self.assertEqual(engine.result()["completed_tasks"], 1)
        self.assertAlmostEqual(engine._battery_wh[0], 84.0, places=9)
        engine.step(return_snapshot=False)
        # Completed idle drone stays stationary and recharges.
        self.assertAlmostEqual(engine._battery_wh[0], 85.0, places=9)
        self.assertEqual(engine.snapshot()["drones"][0]["payload_weight_kg"],
                         0.0)

    def test_resource_guard_holds_fleet_and_recovers_by_recharging(self):
        scene = UrbanScene(12, 12, buildings=[
            {"x": 4.0, "y": 0.0, "width": 1.5, "depth": 10.0, "height": 5.0}])
        engine = self.engine(
            scene=scene, starts=[(0.5, 5.0, 1.0)], max_altitude_m=3.0,
            planner_sample_count=128, resource_model="basic",
            resource_battery_capacity_wh=8.0,
            resource_energy_per_meter_wh=1.0,
            resource_payload_energy_factor=0.0,
            resource_battery_reserve_fraction=0.0,
            resource_idle_recharge_wh_per_tick=1.0)
        task = engine.add_order((0.5, 5.0, 1.0), (8.0, 5.0, 1.0))
        held = None
        for _ in range(120):
            before_position = engine.drones[0].position
            before_battery = engine._battery_wh[0]
            holds_before = engine.result()["resource_holds"]
            engine.step(return_snapshot=False)
            if engine.result()["resource_holds"] > holds_before:
                held = (before_position, engine.drones[0].position,
                        before_battery, engine._battery_wh[0])
                break
        self.assertIsNotNone(held)
        before_position, after_position, before_battery, after_battery = held
        self.assertEqual(before_position, after_position)
        self.assertGreaterEqual(after_battery, 0.0)
        self.assertGreater(after_battery, before_battery)
        self.assertTrue(any(
            event["type"] == "fleet_held"
            and event.get("reason") == "resource_guard"
            for event in engine.event_log))
        for _ in range(160):
            engine.step(return_snapshot=False)
            if engine._tasks[task].status == "completed":
                break
        result = engine.result()
        self.assertEqual(engine._tasks[task].status, "completed")
        self.assertGreater(result["resource_holds"], 0)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["separation_conflicts"], 0)
        if result["minimum_separation_m"] is not None:
            self.assertGreaterEqual(result["minimum_separation_m"],
                                    2 * engine.radius_m - 1e-10)
        self.assertTrue(all(value >= 0.0
                            for value in engine._battery_wh.values()))

    def test_invalid_resource_settings_and_names_are_rejected(self):
        invalid = (
            {"resource_payload_capacity_kg": -1.0},
            {"resource_payload_capacity_kg": float("nan")},
            {"resource_payload_capacity_kg": True},
            {"resource_battery_capacity_wh": -1.0},
            {"resource_energy_per_meter_wh": -0.1},
            {"resource_payload_energy_factor": -0.1},
            {"resource_battery_reserve_fraction": -0.1},
            {"resource_battery_reserve_fraction": 1.1},
            {"resource_idle_recharge_wh_per_tick": -1.0},
            {"resource_idle_recharge_wh_per_tick": float("inf")},
        )
        for fields in invalid:
            with self.subTest(fields=fields):
                with self.assertRaises(ValueError):
                    self.engine(resource_model="basic", **fields)
        for model in ("does_not_exist", "", None, 3):
            with self.subTest(model=model):
                with self.assertRaises(ValueError):
                    self.engine(resource_model=model)

    def test_none_model_matches_default_behavior(self):
        default = self.engine()
        explicit = self.engine(resource_model="none",
                               resource_battery_capacity_wh=12.0)
        for engine in (default, explicit):
            engine.add_order(self.start, (6.37, 0.41, 1.13), weight_kg=4.0)
        for _ in range(8):
            default.step(return_snapshot=False)
            explicit.step(return_snapshot=False)
            self.assertEqual([drone.position for drone in default.drones],
                             [drone.position for drone in explicit.drones])
        self.assertEqual(default.snapshot()["drones"],
                         explicit.snapshot()["drones"])
        self.assertEqual(default.event_log, explicit.event_log)
        self.assertEqual(default.result()["resource_holds"], 0)
        self.assertNotIn("battery_wh", default.snapshot()["drones"][0])


class ContinuousPricingTests(ContinuousEngineHelper):
    def test_default_manual_pricing_keeps_supplied_reward(self):
        engine = self.engine()
        self.assertEqual(engine.pricing_model_name, "manual")
        self.assertEqual(engine.pricing_base_fare, 5.0)
        self.assertEqual(engine.pricing_per_meter, 0.2)
        self.assertEqual(engine.pricing_weight_fee_per_kg, 2.0)
        self.assertEqual(engine.pricing_priority_surcharge, 0.2)
        task_id = engine.add_order(self.start, (3.37, 0.41, 1.13),
                                   reward=3.5, priority=1, weight_kg=2.0)
        pending = engine.snapshot()["pending_orders"][0]
        self.assertEqual(pending["reward"], 3.5)
        engine.step(return_snapshot=False)
        self.assertEqual(engine._tasks[task_id].reward, 3.5)
        self.assertEqual(engine._inputs[0]["reward"], 3.5)
        planner = engine.snapshot()["planner"]
        self.assertEqual(planner["pricing_model"], "manual")
        for key, value in (("pricing_base_fare", 5.0),
                           ("pricing_per_meter", 0.2),
                           ("pricing_weight_fee_per_kg", 2.0),
                           ("pricing_priority_surcharge", 0.2)):
            self.assertEqual(planner[key], value)
        options = engine.session_log["options"]
        self.assertEqual(options["pricing_model"], "manual")
        self.assertEqual(options["pricing_base_fare"], 5.0)

    def test_quote_add_order_consistency_and_reward_override(self):
        engine = self.engine(
            pricing_model="ride_hailing", pricing_base_fare=2.0,
            pricing_per_meter=0.5, pricing_weight_fee_per_kg=1.0,
            pricing_priority_surcharge=0.1)
        before = engine.snapshot()
        quote = engine.quote_order(self.start, (3.37, 0.41, 1.13),
                                   weight_kg=2.0, priority=3)
        expected = expected_ride_hailing(
            3.0, 2.0, 3, base_fare=2.0, per_meter=0.5,
            weight_fee_per_kg=1.0, priority_surcharge=0.1)
        self.assertEqual(quote["pricing_model"], "ride_hailing")
        self.assertFalse(quote["manual"])
        self.assertAlmostEqual(quote["delivery_distance_m"], 3.0, places=9)
        self.assertEqual(quote["weight_kg"], 2.0)
        self.assertEqual(quote["priority"], 3)
        self.assertAlmostEqual(quote["reward"], expected, places=9)
        self.assertEqual(engine.snapshot(), before)
        self.assertEqual(engine.session_log["inputs"], [])

        task_id = engine.add_order(
            self.start, (3.37, 0.41, 1.13), reward=999.0, priority=3,
            weight_kg=2.0)
        pending = engine.snapshot()["pending_orders"][0]
        self.assertAlmostEqual(pending["reward"], quote["reward"], places=9)
        self.assertAlmostEqual(engine._inputs[0]["reward"], quote["reward"],
                               places=9)
        engine.step(return_snapshot=False)
        task = engine._tasks[task_id]
        self.assertAlmostEqual(task.reward, quote["reward"], places=9)
        self.assertNotEqual(task.reward, 999.0)
        planner = engine.snapshot()["planner"]
        self.assertEqual(planner["pricing_model"], "ride_hailing")
        self.assertEqual(planner["pricing_base_fare"], 2.0)
        self.assertEqual(planner["pricing_per_meter"], 0.5)
        self.assertEqual(planner["pricing_weight_fee_per_kg"], 1.0)
        self.assertEqual(planner["pricing_priority_surcharge"], 0.1)

    def test_straight_line_distance_for_three_dimensional_delivery_leg(self):
        engine = self.engine(pricing_model="ride_hailing")
        origin = (0.37, 0.41, 1.13)
        destination = (3.37, 4.41, 3.13)
        expected_distance = math.sqrt(3.0 ** 2 + 4.0 ** 2 + 2.0 ** 2)
        quote = engine.quote_order(origin, destination, weight_kg=1.0,
                                   priority=2)
        self.assertAlmostEqual(quote["delivery_distance_m"], expected_distance,
                               places=9)
        self.assertAlmostEqual(
            quote["reward"],
            expected_ride_hailing(expected_distance, 1.0, 2), places=9)

    def test_manual_quote_and_order_fallback(self):
        engine = self.engine()
        quote = engine.quote_order(self.start, (3.37, 0.41, 1.13),
                                   weight_kg=2.0, priority=1)
        self.assertEqual(quote["pricing_model"], "manual")
        self.assertIsNone(quote["reward"])
        self.assertTrue(quote["manual"])
        self.assertAlmostEqual(quote["delivery_distance_m"], 3.0, places=9)
        self.assertEqual(engine.session_log["inputs"], [])
        task_id = engine.add_order(self.start, (3.37, 0.41, 1.13),
                                   reward=3.5, priority=1, weight_kg=2.0)
        engine.step(return_snapshot=False)
        self.assertEqual(engine._tasks[task_id].reward, 3.5)

    def test_quote_validates_endpoints_weight_and_priority(self):
        engine = self.engine(pricing_model="ride_hailing")
        occupied = self.engine(
            scene=UrbanScene(8, 6, buildings=[
                {"x": 3.0, "y": 2.0, "width": 2.0, "depth": 2.0,
                 "height": 2.0}]),
            starts=[(1.0, 1.0, 1.0)], max_altitude_m=4.0)
        for target, origin, destination, weight, priority in (
                (engine, (20.0, 0.0, 0.0), (1.0, 1.0, 1.0), 0.0, 0),
                (engine, (0.0, 0.0, 0.0), (-1.0, 0.0, 0.0), 0.0, 0),
                (engine, self.start, (1.0, 1.0, 1.0), -1.0, 0),
                (engine, self.start, (1.0, 1.0, 1.0), True, 0),
                (engine, self.start, (1.0, 1.0, 1.0), float("nan"), 0),
                (engine, self.start, (1.0, 1.0, 1.0), float("inf"), 0),
                (engine, self.start, (1.0, 1.0, 1.0), 0.0, -1),
                (engine, self.start, (1.0, 1.0, 1.0), 0.0, 1.5),
                (engine, self.start, (1.0, 1.0, 1.0), 0.0, True),
                (occupied, (3.5, 2.5, 1.0), (3.5, 2.5, 1.0), 0.0, 0)):
            with self.subTest(origin=origin, destination=destination,
                              weight=weight, priority=priority):
                with self.assertRaises(ValueError):
                    target.quote_order(origin, destination, weight_kg=weight,
                                       priority=priority)
        self.assertEqual(engine.session_log["inputs"], [])

    def test_invalid_pricing_settings_and_names_are_rejected(self):
        invalid = (
            {"pricing_base_fare": -1.0},
            {"pricing_base_fare": float("nan")},
            {"pricing_base_fare": True},
            {"pricing_per_meter": -0.1},
            {"pricing_per_meter": float("inf")},
            {"pricing_weight_fee_per_kg": -1.0},
            {"pricing_weight_fee_per_kg": False},
            {"pricing_priority_surcharge": -0.1},
            {"pricing_priority_surcharge": float("nan")},
            {"pricing_priority_surcharge": True},
        )
        for fields in invalid:
            with self.subTest(fields=fields):
                with self.assertRaises(ValueError):
                    self.engine(pricing_model="ride_hailing", **fields)
        for model in ("does_not_exist", "", None, 3):
            with self.subTest(model=model):
                with self.assertRaises(ValueError):
                    self.engine(pricing_model=model)

    def test_auto_pricing_rejects_negative_priority_but_manual_allows_it(self):
        auto = self.engine(pricing_model="ride_hailing")
        with self.assertRaises(ValueError):
            auto.add_order(self.start, (1.37, 0.41, 1.13), priority=-1)
        self.assertEqual(auto.session_log["inputs"], [])
        manual = self.engine()
        task_id = manual.add_order(self.start, (1.37, 0.41, 1.13),
                                   reward=1.0, priority=-1)
        manual.step(return_snapshot=False)
        self.assertEqual(manual._tasks[task_id].reward, 1.0)


class ContinuousResourcePricingReplayTests(ContinuousEngineHelper):
    def test_session_log_replay_preserves_resources_pricing_and_reward(self):
        engine = self.engine(
            resource_model="basic", resource_payload_capacity_kg=4.0,
            resource_battery_capacity_wh=120.0,
            resource_energy_per_meter_wh=1.5,
            resource_payload_energy_factor=0.25,
            resource_battery_reserve_fraction=0.2,
            resource_idle_recharge_wh_per_tick=3.0,
            pricing_model="ride_hailing", pricing_base_fare=4.0,
            pricing_per_meter=0.25, pricing_weight_fee_per_kg=1.5,
            pricing_priority_surcharge=0.3)
        expected = expected_ride_hailing(
            3.0, 2.0, 1, base_fare=4.0, per_meter=0.25,
            weight_fee_per_kg=1.5, priority_surcharge=0.3)
        task_id = engine.add_order(self.start, (3.37, 0.41, 1.13),
                                   reward=999.0, priority=1, weight_kg=2.0)
        for _ in range(6):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        options = log["options"]
        self.assertEqual(options["resource_model"], "basic")
        self.assertEqual(options["resource_payload_capacity_kg"], 4.0)
        self.assertEqual(options["resource_battery_capacity_wh"], 120.0)
        self.assertEqual(options["resource_energy_per_meter_wh"], 1.5)
        self.assertEqual(options["resource_payload_energy_factor"], 0.25)
        self.assertEqual(options["resource_battery_reserve_fraction"], 0.2)
        self.assertEqual(options["resource_idle_recharge_wh_per_tick"], 3.0)
        self.assertEqual(options["pricing_model"], "ride_hailing")
        self.assertEqual(options["pricing_base_fare"], 4.0)
        self.assertEqual(options["pricing_per_meter"], 0.25)
        self.assertEqual(options["pricing_weight_fee_per_kg"], 1.5)
        self.assertEqual(options["pricing_priority_surcharge"], 0.3)
        self.assertAlmostEqual(log["inputs"][0]["reward"], expected, places=9)
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.resource_model_name, "basic")
        self.assertEqual(clone.pricing_model_name, "ride_hailing")
        self.assertEqual(clone._battery_wh, engine._battery_wh)
        self.assertAlmostEqual(clone._tasks[task_id].reward, expected,
                               places=9)
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone.result(), engine.result())

    def test_old_logs_default_to_no_resources_and_manual_pricing(self):
        engine = self.engine()
        task_id = engine.add_order(self.start, (3.37, 0.41, 1.13),
                                   reward=10.0)
        engine.step(return_snapshot=False)
        old = json.loads(json.dumps(engine.session_log))
        for key in tuple(old["options"]):
            if key.startswith(("resource_", "pricing_")):
                del old["options"][key]
        clone = ContinuousUrbanSimulationEngine.from_session_log(old)
        self.assertEqual(clone.resource_model_name, "none")
        self.assertFalse(clone._resource_enabled)
        self.assertEqual(clone.pricing_model_name, "manual")
        self.assertEqual(clone.pricing_base_fare, 5.0)
        self.assertEqual(clone._tasks[task_id].reward, 10.0)
        self.assertNotIn("battery_wh", clone.snapshot()["drones"][0])
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)

    def test_auto_log_without_pricing_options_falls_back_to_manual_reward(self):
        engine = self.engine(pricing_model="ride_hailing")
        expected = expected_ride_hailing(3.0, 2.0, 1)
        task_id = engine.add_order(self.start, (3.37, 0.41, 1.13),
                                   priority=1, weight_kg=2.0)
        engine.step(return_snapshot=False)
        old = json.loads(json.dumps(engine.session_log))
        for key in tuple(old["options"]):
            if key.startswith("pricing_"):
                del old["options"][key]
        clone = ContinuousUrbanSimulationEngine.from_session_log(old)
        self.assertEqual(clone.pricing_model_name, "manual")
        # The recorded input reward is the computed one, so replay stays stable.
        self.assertAlmostEqual(clone._inputs[0]["reward"], expected, places=9)
        self.assertAlmostEqual(clone._tasks[task_id].reward, expected,
                               places=9)
        self.assertEqual(clone.result()["revenue"], engine.result()["revenue"])

    def test_resource_log_without_resource_options_falls_back_to_none(self):
        engine = self.engine(
            resource_model="basic", resource_battery_capacity_wh=100.0,
            resource_battery_reserve_fraction=0.0)
        task_id = engine.add_order(self.start, (3.37, 0.41, 1.13),
                                   reward=5.0, weight_kg=2.0)
        engine.step(return_snapshot=False)
        old = json.loads(json.dumps(engine.session_log))
        for key in tuple(old["options"]):
            if key.startswith("resource_"):
                del old["options"][key]
        clone = ContinuousUrbanSimulationEngine.from_session_log(old)
        self.assertEqual(clone.resource_model_name, "none")
        self.assertFalse(clone._resource_enabled)
        self.assertNotIn("battery_wh", clone.snapshot()["drones"][0])
        self.assertEqual(clone._tasks[task_id].weight_kg, 2.0)
        self.assertEqual(clone._tasks[task_id].reward, 5.0)


if __name__ == "__main__":
    unittest.main()
