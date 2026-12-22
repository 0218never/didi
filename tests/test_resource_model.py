"""Fast checks for the optional payload/battery resource layer."""
import json
import math
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim import resources
from drone_swarm_sim.models import (
    SimulationConfig,
    Task,
    validate_weight,
)
from drone_swarm_sim.resources import BasicResourceModel
from drone_swarm_sim.service import create_server
from drone_swarm_sim.session import SimulationEngine, replay_session_log
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


def make_engine(resource_model="basic", count=1, starts=None, **options):
    config = SimulationConfig(drone_count=count, arrival_rate=0,
                              planning_horizon=24, queue_limit=8, max_wait=40)
    return UrbanSimulationEngine(
        UrbanScene(8, 6), config,
        starts=starts if starts is not None else [(0, i * 2, 0) for i in range(count)],
        max_altitude_m=3, resource_model=resource_model, **options)


class WeightValidationTests(unittest.TestCase):
    def test_validator(self):
        self.assertEqual(validate_weight(0), 0.0)
        self.assertEqual(validate_weight(0.0), 0.0)
        self.assertEqual(validate_weight(3), 3.0)
        self.assertEqual(validate_weight(2.5), 2.5)
        for value in (True, False, -1, -0.5, float("nan"), float("inf"),
                      float("-inf"), "1", None):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    validate_weight(value)

    def test_task_and_order_defaults(self):
        task = Task(1, 0, (0, 0, 0), (1, 0, 0))
        self.assertEqual(task.weight_kg, 0.0)
        self.assertIn("weight_kg", Task.__dataclass_fields__)
        self.assertEqual(task.pickup_distance_m, 0.0)
        self.assertEqual(task.delivery_distance_m, 0.0)
        engine = make_engine(resource_model="none")
        task_id = engine.add_order((0, 0, 0), (1, 0, 0))
        engine.step(return_snapshot=False)
        self.assertEqual(engine._tasks[task_id].weight_kg, 0.0)
        self.assertEqual(engine._inputs[0]["weight_kg"], 0.0)
        self.assertEqual([e for e in engine.event_log
                          if e["type"] == "order_created"][0]["weight_kg"], 0.0)
        with self.assertRaises(ValueError):
            engine.add_order((0, 0, 0), (1, 0, 0), weight_kg=True)

    def test_two_dimensional_weight_is_stored_and_replayed(self):
        config = SimulationConfig(width=4, height=4, drone_count=1,
                                  arrival_rate=0, max_wait=None)
        engine = SimulationEngine(config, starts=[(0, 0)])
        task_id = engine.add_order((0, 0), (1, 0), weight_kg=2.5)
        engine.step()
        self.assertEqual(engine._tasks[task_id].weight_kg, 2.5)
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["inputs"][0]["weight_kg"], 2.5)
        self.assertEqual(log["engine_events"][0]["weight_kg"], 2.5)
        self.assertEqual(replay_session_log(log)._tasks[task_id].weight_kg, 2.5)
        old = json.loads(json.dumps(log))
        old["inputs"][0].pop("weight_kg", None)
        for event in old["engine_events"]:
            event.pop("weight_kg", None)
        self.assertEqual(replay_session_log(old)._tasks[task_id].weight_kg, 0.0)


class RegistryAndModelTests(unittest.TestCase):
    def test_registry_names_lookup_and_unknown_name(self):
        names = resources.resource_model_names()
        self.assertIn("none", names)
        self.assertIn("basic", names)
        self.assertIsInstance(resources.get_resource_model("none"),
                              type(resources.get_resource_model("none")))
        self.assertIsInstance(resources.get_resource_model("basic"),
                              BasicResourceModel)
        with self.assertRaisesRegex(ValueError, "Unknown resource model"):
            resources.get_resource_model("does_not_exist")
        for bad in ("", None, 3):
            with self.assertRaises(ValueError):
                resources.register_resource_model(bad, object())
        with self.assertRaises(TypeError):
            resources.register_resource_model("broken", object())

        class Dummy:
            def mission_energy(self, pickup, delivery, weight):
                return 0.0

            def can_mission(self, battery, pickup, delivery, weight):
                return True

            def step_energy(self, distance, weight):
                return 0.0

            def can_step(self, battery, distance, weight):
                return True

            def recharge(self, battery, ticks=1):
                return battery

        keep = Dummy()
        resources.register_resource_model("dummy_test", keep)
        try:
            self.assertIs(resources.get_resource_model("dummy_test"), keep)
        finally:
            resources.unregister_resource_model("dummy_test")
        self.assertNotIn("dummy_test", resources.resource_model_names())
        with self.assertRaisesRegex(ValueError, "Unknown resource model"):
            resources.unregister_resource_model("dummy_test")
        with self.assertRaises(ValueError):
            resources.unregister_resource_model(None)

    def test_basic_energy_capacity_step_and_recharge(self):
        model = BasicResourceModel(
            payload_capacity_kg=5.0, battery_capacity_wh=100.0,
            energy_per_meter_wh=2.0, payload_energy_factor=0.5,
            battery_reserve_fraction=0.1, idle_recharge_wh_per_tick=3.0)
        self.assertAlmostEqual(model.loaded_energy_multiplier(4.0), 3.0)
        self.assertAlmostEqual(model.loaded_energy_multiplier(0.0), 1.0)
        # pickup 10 m empty + delivery 20 m loaded, weight 4 kg -> 2*(10+60).
        self.assertAlmostEqual(model.mission_energy(10.0, 20.0, 4.0), 140.0)
        self.assertAlmostEqual(model.mission_energy(0.0, 20.0, 0.0), 40.0)
        # Reserve is 10% of 100 Wh.
        self.assertTrue(model.can_mission(150.0, 10.0, 20.0, 4.0))
        self.assertFalse(model.can_mission(149.9, 10.0, 20.0, 4.0))
        self.assertFalse(model.can_mission(1000.0, 10.0, 20.0, 5.1))
        self.assertTrue(model.can_mission(1000.0, 10.0, 20.0, 5.0))
        self.assertAlmostEqual(model.step_energy(3.0, 2.0), 2.0 * 3.0 * 2.0)
        self.assertAlmostEqual(model.step_energy(3.0, 0.0), 6.0)
        self.assertTrue(model.can_step(12.0, 3.0, 2.0))
        self.assertFalse(model.can_step(11.9, 3.0, 2.0))
        self.assertFalse(model.can_step(1000.0, 3.0, 6.0))
        self.assertAlmostEqual(model.recharge(95.0), 98.0)
        self.assertAlmostEqual(model.recharge(99.5), 100.0)
        self.assertAlmostEqual(model.recharge(90.0, ticks=2), 96.0)
        for value in (True, "1", float("nan"), float("inf")):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    model.step_energy(value, 0.0)

    def test_invalid_settings_are_rejected(self):
        invalid = (
            {"payload_capacity_kg": -1.0},
            {"payload_capacity_kg": float("nan")},
            {"payload_capacity_kg": True},
            {"battery_capacity_wh": -1.0},
            {"energy_per_meter_wh": -0.1},
            {"payload_energy_factor": -0.1},
            {"battery_reserve_fraction": -0.1},
            {"battery_reserve_fraction": 1.1},
            {"idle_recharge_wh_per_tick": -1.0},
            {"idle_recharge_wh_per_tick": float("inf")},
        )
        for fields in invalid:
            with self.subTest(fields=fields):
                with self.assertRaises(ValueError):
                    BasicResourceModel(**fields)
                with self.assertRaises(ValueError):
                    make_engine(**{f"resource_{key}": value
                                   for key, value in fields.items()})
        for model in ("does_not_exist", "", None, 3):
            with self.subTest(model=model):
                with self.assertRaises(ValueError):
                    make_engine(resource_model=model)


class ResourceEngineTests(unittest.TestCase):
    def test_overweight_order_stays_waiting_while_normal_order_is_served(self):
        engine = make_engine(resource_payload_capacity_kg=2.0,
                             resource_battery_capacity_wh=1000.0,
                             resource_battery_reserve_fraction=0.0)
        overweight = engine.add_order((0, 0, 0), (1, 0, 0), priority=5,
                                      weight_kg=3.0)
        normal = engine.add_order((1, 0, 0), (2, 0, 0), weight_kg=1.0)
        for _ in range(8):
            engine.step(return_snapshot=False)
        self.assertEqual(engine._tasks[overweight].status, "waiting")
        self.assertIsNone(engine._tasks[overweight].drone_id)
        self.assertEqual(engine._tasks[normal].status, "completed")
        self.assertGreater(engine.result()["resource_infeasible_pairs"], 0)

    def test_insufficient_battery_pair_is_not_assigned(self):
        engine = make_engine(resource_battery_capacity_wh=10.0,
                             resource_energy_per_meter_wh=1.0,
                             resource_payload_energy_factor=0.0,
                             resource_battery_reserve_fraction=0.0,
                             resource_idle_recharge_wh_per_tick=0.0)
        far = engine.add_order((7, 0, 0), (7, 5, 0), priority=5)
        near = engine.add_order((1, 0, 0), (2, 0, 0))
        # Far mission is 7 m pickup + 5 m delivery = 12 Wh > 10 Wh battery.
        for _ in range(8):
            engine.step(return_snapshot=False)
        self.assertEqual(engine._tasks[far].status, "waiting")
        self.assertEqual(engine._tasks[near].status, "completed")
        self.assertGreater(engine.result()["resource_infeasible_pairs"], 0)

    def test_battery_is_consumed_loaded_and_recharges_while_stationary(self):
        engine = make_engine(resource_battery_capacity_wh=100.0,
                             resource_energy_per_meter_wh=2.0,
                             resource_payload_energy_factor=0.5,
                             resource_battery_reserve_fraction=0.0,
                             resource_idle_recharge_wh_per_tick=1.0)
        # Drone starts at the pickup point; weight 2 kg gives multiplier 2.
        engine.add_order((0, 0, 0), (2, 0, 0), weight_kg=2.0)
        engine.step(return_snapshot=False)
        self.assertAlmostEqual(engine.snapshot()["drones"][0]["battery_wh"], 96.0)
        engine.step(return_snapshot=False)
        self.assertAlmostEqual(engine.snapshot()["drones"][0]["battery_wh"], 92.0)
        self.assertEqual(engine.result()["completed_tasks"], 1)
        engine.step(return_snapshot=False)
        self.assertAlmostEqual(engine.snapshot()["drones"][0]["battery_wh"], 93.0)

    def test_resource_guard_holds_fleet_and_recharges_stationary_drone(self):
        engine = make_engine(resource_battery_capacity_wh=8.0,
                             resource_energy_per_meter_wh=2.0,
                             resource_payload_energy_factor=0.0,
                             resource_battery_reserve_fraction=0.0,
                             resource_idle_recharge_wh_per_tick=1.0)
        task = engine.add_order((0, 0, 0), (3, 0, 0))
        engine.update_obstacles(add=[(1, 0, 0)])
        held_at = None
        for _ in range(12):
            before = [d.position for d in engine.drones]
            holds_before = engine.result()["resource_holds"]
            engine.step(return_snapshot=False)
            if engine.result()["resource_holds"] > holds_before:
                held_at = (before, [d.position for d in engine.drones],
                           engine.snapshot()["drones"][0]["battery_wh"])
                break
        self.assertIsNotNone(held_at)
        before, after, battery = held_at
        self.assertEqual(before, after)
        self.assertGreaterEqual(battery, 0.0)
        self.assertTrue(any(event["type"] == "fleet_held"
                            and event.get("reason") == "resource_guard"
                            for event in engine.event_log))
        # The held step recharges the stationary drone so it can recover.
        self.assertGreater(battery, 0.0)
        for _ in range(6):
            engine.step(return_snapshot=False)
            if engine._tasks[task].status == "completed":
                break
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 1)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["separation_conflicts"], 0)
        self.assertGreater(result["resource_holds"], 0)
        self.assertTrue(all(d.position != (1, 0, 0) for d in engine.drones))

    def test_session_log_snapshot_replay_preserves_resources(self):
        engine = make_engine(
            resource_payload_capacity_kg=4.0,
            resource_battery_capacity_wh=120.0,
            resource_energy_per_meter_wh=1.5,
            resource_payload_energy_factor=0.25,
            resource_battery_reserve_fraction=0.2,
            resource_idle_recharge_wh_per_tick=3.0)
        engine.add_order((0, 0, 0), (2, 0, 0), weight_kg=2.0)
        engine.step(return_snapshot=False)
        snapshot = engine.snapshot()
        planner = snapshot["planner"]
        self.assertEqual(planner["resource_model"], "basic")
        self.assertEqual(planner["resource_payload_capacity_kg"], 4.0)
        self.assertEqual(planner["resource_battery_capacity_wh"], 120.0)
        self.assertEqual(planner["resource_energy_per_meter_wh"], 1.5)
        self.assertEqual(planner["resource_payload_energy_factor"], 0.25)
        self.assertEqual(planner["resource_battery_reserve_fraction"], 0.2)
        self.assertEqual(planner["resource_idle_recharge_wh_per_tick"], 3.0)
        drone = snapshot["drones"][0]
        self.assertIn("battery_wh", drone)
        self.assertEqual(drone["battery_capacity_wh"], 120.0)
        self.assertEqual(drone["payload_capacity_kg"], 4.0)
        self.assertEqual(drone["payload_weight_kg"], 2.0)
        log = json.loads(json.dumps(engine.session_log))
        options = log["options"]
        self.assertEqual(options["resource_model"], "basic")
        self.assertEqual(options["resource_battery_capacity_wh"], 120.0)
        self.assertEqual(options["resource_idle_recharge_wh_per_tick"], 3.0)
        self.assertEqual(log["inputs"][0]["weight_kg"], 2.0)
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone._tasks[0].weight_kg, 2.0)
        self.assertEqual(clone._battery_wh, engine._battery_wh)

    def test_old_log_defaults_to_no_resources_and_zero_weight(self):
        engine = make_engine(resource_model="none")
        task = engine.add_order((0, 0, 0), (2, 0, 0))
        engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        for key in tuple(log["options"]):
            if key.startswith("resource_"):
                del log["options"][key]
        for row in log["inputs"]:
            if row["type"] == "order":
                row.pop("weight_kg", None)
        for event in log["engine_events"]:
            event.pop("weight_kg", None)
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.resource_model_name, "none")
        self.assertFalse(clone._resource_enabled)
        self.assertEqual(clone._tasks[task].weight_kg, 0.0)
        self.assertNotIn("battery_wh", clone.snapshot()["drones"][0])
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)

    def test_none_model_matches_default_behavior(self):
        default = make_engine(resource_model="none")
        explicit = make_engine(resource_model="none",
                               resource_battery_capacity_wh=12.0)
        for engine in (default, explicit):
            engine.add_order((0, 0, 0), (6, 0, 0), weight_kg=4.0)
        for _ in range(8):
            default.step(return_snapshot=False)
            explicit.step(return_snapshot=False)
            self.assertEqual([d.position for d in default.drones],
                             [d.position for d in explicit.drones])
        self.assertEqual(default.snapshot(include_trails=True)["drones"],
                         explicit.snapshot(include_trails=True)["drones"])
        self.assertEqual(default.snapshot()["planner"]["resource_model"], "none")
        self.assertEqual(explicit.resource_model_name, "none")
        self.assertEqual(default.event_log, explicit.event_log)
        self.assertEqual(default.result()["resource_holds"], 0)
        self.assertEqual(default.result()["resource_infeasible_pairs"], 0)
        self.assertNotIn("battery_wh", default.snapshot()["drones"][0])


class ResourceServiceTests(unittest.TestCase):
    def setUp(self):
        self.server = create_server(
            SimulationConfig(drone_count=1, queue_limit=8),
            mode="3d", urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)],
            clock_hz=30, max_altitude_m=5, resource_model="basic",
            resource_payload_capacity_kg=2.0,
            resource_battery_capacity_wh=1000.0,
            resource_battery_reserve_fraction=0.0)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(2)

    def request(self, path, body=None):
        request = Request(self.base + path,
                          data=None if body is None else json.dumps(body).encode(),
                          headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=5) as response:
            return json.loads(response.read())

    def test_orders_weight_and_resource_settings_plumbing(self):
        queued = self.request("/api/orders", {
            "origin": [0, 0, 0], "destination": [1, 0, 0], "weight_kg": 3.0})
        self.assertEqual(queued["weight_kg"], 3.0)
        self.request("/api/control", {"action": "step"})
        state = self.request("/api/state")
        self.assertEqual(state["orders"][0]["status"], "waiting")
        self.assertEqual(state["orders"][0]["weight_kg"], 3.0)
        self.assertEqual(state["planner"]["resource_model"], "basic")
        self.assertEqual(state["planner"]["resource_payload_capacity_kg"], 2.0)
        self.assertEqual(self.request("/api/session")["options"]["resource_model"],
                         "basic")
        normal = self.request("/api/orders", {
            "origin": [1, 0, 0], "destination": [2, 0, 0], "weight_kg": 1.0})
        self.assertEqual(normal["weight_kg"], 1.0)
        old_body = self.request("/api/orders", {
            "origin": [3, 0, 0], "destination": [4, 0, 0]})
        self.assertNotIn("weight_kg", old_body)
        self.request("/api/control", {"action": "step"})
        state = self.request("/api/state")
        self.assertIn("battery_wh", state["drones"][0])

    def test_invalid_weight_is_rejected(self):
        for weight in (True, -1, -0.5, "heavy", None):
            with self.subTest(weight=weight):
                with self.assertRaises(HTTPError) as error:
                    self.request("/api/orders", {
                        "origin": [0, 0, 0], "destination": [1, 0, 0],
                        "weight_kg": weight})
                self.assertEqual(error.exception.code, 400)
        self.assertEqual(self.request("/api/state")["summary"]["generated_tasks"], 0)

    def test_2d_mode_rejects_resource_model(self):
        with self.assertRaisesRegex(ValueError, "3d"):
            create_server(SimulationConfig(drone_count=1), mode="2d",
                          grid=None, resource_model="basic")


if __name__ == "__main__":
    unittest.main()
