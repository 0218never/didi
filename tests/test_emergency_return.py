"""Opt-in low-battery emergency return / alternate landing (P0 subset)."""
import contextlib
import io
import json
import sys
import unittest
from unittest.mock import patch

import run_session_server
from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.emergency import emergency_model_names, validate_emergency_model
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene


HOME = {"id": "p1", "x": 1.0, "y": 1.0, "altitude": 1.0}
ALT = {"id": "p9", "x": 9.0, "y": 1.0, "altitude": 1.0}
START = (1.0, 1.0, 1.0)
BASE = dict(
    resource_model="basic", resource_battery_capacity_wh=20.0,
    resource_energy_per_meter_wh=1.0, resource_payload_energy_factor=0.0,
    resource_battery_reserve_fraction=0.0,
    resource_idle_recharge_wh_per_tick=2.0,
    facility_model="basic", emergency_model="basic")


def emergency_events(engine):
    return [event for event in engine.event_log
            if event["type"].startswith("emergency_")]


def events_of(engine, kind):
    return [event for event in engine.event_log if event["type"] == kind]


class EmergencyHelper(unittest.TestCase):
    def engine(self, *, pads=(HOME,), starts=(START,), count=None, scene=None,
               **options):
        if scene is None:
            scene = UrbanScene(12, 8, pads=[dict(pad) for pad in pads])
        if count is None:
            count = 1 if starts is None else len(starts)
        config = SimulationConfig(
            drone_count=count, arrival_rate=0,
            queue_limit=options.pop("queue_limit", 8),
            max_wait=options.pop("max_wait", None),
            solver=options.pop("solver", "python"))
        defaults = dict(max_altitude_m=4.0, radius_m=0.15, tick_seconds=1.0,
                        max_speed_m_s=2.0, planner_sample_count=32)
        defaults.update(options)
        return ContinuousUrbanSimulationEngine(
            scene, config, starts=None if starts is None else list(starts),
            **defaults)

    def basic_engine(self, *, pads=(HOME,), starts=(START,), **options):
        defaults = dict(BASE)
        defaults.update(options)
        return self.engine(pads=pads, starts=starts, **defaults)

    @staticmethod
    def detour_scene():
        # Wall between the drone and the pickup forces a route much longer than
        # the straight-line dispatch estimate.
        return UrbanScene(
            12, 12, pads=[{"id": "p1", "x": 0.5, "y": 5.0, "altitude": 1.0}],
            buildings=[{"x": 4.0, "y": 0.0, "width": 1.5, "depth": 10.0,
                        "height": 5.0}])

    def detour_engine(self, **options):
        defaults = dict(
            resource_model="basic", resource_battery_capacity_wh=24.0,
            resource_energy_per_meter_wh=1.0,
            resource_payload_energy_factor=0.0,
            resource_battery_reserve_fraction=0.0,
            resource_idle_recharge_wh_per_tick=1.0,
            facility_model="basic", emergency_model="basic",
            max_altitude_m=3.0, planner_sample_count=128)
        defaults.update(options)
        return self.engine(
            scene=self.detour_scene(), starts=[(0.5, 5.0, 1.0)],
            **defaults)


class EmergencyOptionTests(EmergencyHelper):
    def test_default_none_matches_explicit_none_and_old_logs(self):
        self.assertEqual(emergency_model_names(), ["none", "basic"])
        default = self.engine()
        explicit = self.engine(emergency_model="none")
        for engine in (default, explicit):
            engine.add_order(START, (4.37, 0.41, 1.13), reward=1.0)
            for _ in range(4):
                engine.step(return_snapshot=False)
        self.assertEqual(default.snapshot(), explicit.snapshot())
        self.assertEqual(default.event_log, explicit.event_log)
        self.assertEqual(default.config_fingerprint,
                         explicit.config_fingerprint)
        self.assertEqual(default.emergency_model_name, "none")
        snapshot = default.snapshot()
        self.assertEqual(snapshot["emergency_model"], "none")
        self.assertEqual(snapshot["planner"]["emergency_model"], "none")
        self.assertEqual(default.session_log["options"]["emergency_model"],
                         "none")
        self.assertNotIn("emergency_state", snapshot["drones"][0])
        self.assertNotIn("emergency_pad", snapshot["drones"][0])
        for key in ("emergency_returns", "emergency_landings",
                    "emergency_alternate_landings", "low_battery_holds",
                    "emergency_requeues"):
            self.assertEqual(default.result()[key], 0)

        old = json.loads(json.dumps(default.session_log))
        del old["options"]["emergency_model"]
        replay = ContinuousUrbanSimulationEngine.from_session_log(old)
        self.assertEqual(replay.emergency_model_name, "none")
        self.assertEqual(replay.snapshot(), default.snapshot())
        self.assertEqual(replay.event_log, default.event_log)
        self.assertEqual(replay.config_fingerprint,
                         default.config_fingerprint)

    def test_basic_requires_resource_and_facility_and_records_options(self):
        for name in ("does_not_exist", "", None, 3):
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    validate_emergency_model(name)
        with self.assertRaises(ValueError) as error:
            self.engine(emergency_model="basic", facility_model="basic")
        self.assertIn("resource_model", str(error.exception))
        with self.assertRaises(ValueError) as error:
            self.basic_engine(facility_model="none")
        self.assertIn("facility_model", str(error.exception))
        self.assertEqual(validate_emergency_model("basic"), "basic")

        engine = self.basic_engine()
        snapshot = engine.snapshot()
        self.assertEqual(snapshot["emergency_model"], "basic")
        self.assertEqual(snapshot["planner"]["emergency_model"], "basic")
        self.assertEqual(engine.session_log["options"]["emergency_model"],
                         "basic")
        self.assertEqual(snapshot["drones"][0]["emergency_state"], None)
        self.assertEqual(snapshot["drones"][0]["emergency_pad"], None)
        self.assertTrue(engine.session_log["options"]["emergency_model"])
        none_engine = self.basic_engine(emergency_model="none")
        self.assertNotEqual(engine.config_fingerprint,
                            none_engine.config_fingerprint)
        self.assertEqual(engine.config_fingerprint,
                         self.basic_engine().config_fingerprint)

    def test_automatic_emergency_replay_roundtrip_and_old_log_fallback(self):
        engine = self.detour_engine()
        engine.add_order((8.0, 5.0, 1.0), (8.0, 7.0, 1.0), reward=1.0)
        for _ in range(10):
            engine.step(return_snapshot=False)
        self.assertGreater(engine.result()["emergency_returns"], 0)
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["options"]["emergency_model"], "basic")
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.emergency_model_name, "basic")
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone.result(), engine.result())
        self.assertEqual(clone.config_fingerprint,
                         engine.config_fingerprint)
        self.assertTrue(any(event["type"] == "emergency_return"
                            for event in clone.event_log))

        stripped = json.loads(json.dumps(log))
        del stripped["options"]["emergency_model"]
        legacy = ContinuousUrbanSimulationEngine.from_session_log(stripped)
        self.assertEqual(legacy.emergency_model_name, "none")
        self.assertNotIn("emergency_state", legacy.snapshot()["drones"][0])


class EmergencyDispatchReserveTests(EmergencyHelper):
    def test_mission_only_pair_is_filtered_by_return_reserve(self):
        # Delivery is 4 m (4 Wh), estimated return home is another 4 m: a
        # 6 Wh battery passes the legacy mission-only test but not the reserve.
        options = dict(resource_battery_capacity_wh=6.0,
                       resource_idle_recharge_wh_per_tick=0.0)
        basic = self.basic_engine(**options)
        legacy = self.basic_engine(emergency_model="none", **options)
        for engine in (basic, legacy):
            engine.add_order(START, (5.0, 1.0, 1.0), reward=1.0)
        snapshot = basic.step()
        self.assertEqual(snapshot["orders"][0]["status"], "waiting")
        self.assertIsNone(snapshot["orders"][0]["drone_id"])
        self.assertGreater(basic.result()["resource_infeasible_pairs"], 0)
        self.assertEqual(legacy.step()["orders"][0]["status"], "delivering")
        self.assertEqual(legacy.result()["resource_infeasible_pairs"], 0)

    def test_pair_with_return_energy_is_assigned_and_completed(self):
        engine = self.basic_engine()
        task_id = engine.add_order(START, (5.0, 1.0, 1.0), reward=1.0)
        snapshot = engine.step()
        self.assertEqual(snapshot["orders"][0]["drone_id"], 0)
        for _ in range(10):
            snapshot = engine.step()
            if snapshot["orders"][0]["status"] == "completed":
                break
        self.assertEqual(engine._tasks[task_id].status, "completed")
        self.assertEqual(engine.result()["emergency_returns"], 0)
        self.assertFalse(emergency_events(engine))

    def test_per_drone_resource_profile_reserve_filters_only_low_drone(self):
        profiles = [
            {"battery_capacity_wh": 4.0, "energy_per_meter_wh": 1.0,
             "payload_energy_factor": 0.0, "payload_capacity_kg": 5.0,
             "battery_reserve_fraction": 0.0,
             "idle_recharge_wh_per_tick": 0.0},
            {"battery_capacity_wh": 20.0, "energy_per_meter_wh": 1.0,
             "payload_energy_factor": 0.0, "payload_capacity_kg": 5.0,
             "battery_reserve_fraction": 0.0,
             "idle_recharge_wh_per_tick": 1.0},
        ]
        engine = self.basic_engine(
            pads=(HOME, ALT), starts=[START, (9.0, 1.0, 1.0)],
            drone_profiles=profiles)
        self.assertEqual(engine.home_pads, ["p1", "p9"])
        engine.add_order((5.0, 1.0, 1.0), (7.0, 1.0, 1.0), reward=1.0)
        snapshot = engine.step()
        self.assertEqual(snapshot["orders"][0]["drone_id"], 1)
        self.assertGreater(engine.result()["resource_infeasible_pairs"], 0)
        self.assertEqual(snapshot["drones"][0]["battery_wh"], 4.0)
        self.assertEqual(snapshot["drones"][1]["battery_wh"], 18.0)


class EmergencyRuntimeTests(EmergencyHelper):
    def test_pre_pickup_abort_requeues_order_and_returns_home(self):
        engine = self.detour_engine()
        task_id = engine.add_order((8.0, 5.0, 1.0), (8.0, 7.0, 1.0),
                                   reward=1.0)
        for _ in range(20):
            engine.step(return_snapshot=False)
            if events_of(engine, "emergency_return"):
                break
        task = engine._tasks[task_id]
        self.assertEqual(task.status, "waiting")
        self.assertIsNone(task.drone_id)
        self.assertIsNone(engine.drones[0].task_id)
        self.assertEqual(engine._priority.get(task_id), 0)
        requeue = events_of(engine, "order_requeued")[0]
        self.assertEqual(requeue["reason"], "emergency_low_battery")
        self.assertEqual(requeue["old_drone_id"], 0)
        self.assertIsNone(requeue["new_drone_id"])
        self.assertEqual(requeue["task_id"], task_id)
        returned = events_of(engine, "emergency_return")[0]
        self.assertEqual(returned["reason"], "low_battery")
        self.assertEqual(returned["pad_id"], "p1")
        self.assertEqual(returned["task_id"], task_id)
        self.assertEqual(returned["drone_id"], 0)
        self.assertFalse(returned["alternate_pad"])
        self.assertIn("battery_wh", returned)
        self.assertIn("battery_capacity_wh", returned)
        self.assertIn("required_energy_wh", returned)
        self.assertGreater(returned["required_energy_wh"],
                           returned["battery_wh"])
        # Accounting is preserved across the requeue.
        self.assertGreater(task.pickup_distance_m, 0.0)
        self.assertGreater(task.pickup_shortest_length, 0)
        self.assertEqual(task.delivery_distance_m, 0.0)
        self.assertIsNone(task.completion_time)
        self.assertFalse(engine.drones[0].picked_up)
        self.assertEqual(engine.result()["emergency_requeues"], 1)
        self.assertEqual(engine.result()["emergency_returns"], 1)
        self.assertEqual(engine.result()["completed_tasks"], 0)

        for _ in range(10):
            snapshot = engine.step()
            if snapshot["drones"][0]["lifecycle"] in ("docked", "charging"):
                break
        self.assertIn(snapshot["drones"][0]["lifecycle"], ("docked", "charging"))
        self.assertEqual(snapshot["drones"][0]["position"], [0.5, 5.0, 1.0])
        self.assertEqual(snapshot["facilities"][0]["occupants"], [0])
        arrived = events_of(engine, "emergency_pad_arrived")[0]
        self.assertEqual(arrived["pad_id"], "p1")
        self.assertFalse(arrived["alternate_pad"])
        result = engine.result()
        self.assertEqual(result["emergency_returns"], 1)
        self.assertEqual(result["emergency_requeues"], 1)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["separation_conflicts"], 0)
        self.assertTrue(all(value >= 0.0
                            for value in engine._battery_wh.values()))
        counts = engine.safety_ledger()["counts"]
        self.assertEqual(counts["emergency_returns"], 1)
        self.assertEqual(counts["emergency_pad_arrivals"], 1)
        self.assertEqual(counts["emergency_requeues"], 1)
        self.assertEqual(engine.safety_ledger()["engine_stats"][
            "emergency_returns"], 1)
        self.assertIn("emergency_return",
                      [event["type"] for event in engine.event_log])

    def test_picked_up_policy_continues_then_lands_recharges_and_resumes(self):
        # Full battery: deliver + return is affordable, so no emergency event.
        normal = self.basic_engine()
        normal.add_order(START, (9.0, 1.0, 1.0), reward=1.0)
        for _ in range(12):
            normal.step(return_snapshot=False)
            if normal.result()["completed_tasks"]:
                break
        self.assertEqual(normal.result()["completed_tasks"], 1)
        self.assertFalse(emergency_events(normal))

        # Battery is enough for neither delivery + reserve + return nor a safe
        # return after delivering: the picked-up delivery is conservatively
        # suspended at the nearest pad without changing order ownership.
        engine = self.basic_engine(
            pads=(HOME, {"id": "p2", "x": 3.0, "y": 1.0, "altitude": 1.0}),
            resource_battery_capacity_wh=30.0,
            resource_idle_recharge_wh_per_tick=5.0)
        task_id = engine.add_order(START, (9.0, 1.0, 1.0), reward=1.0)
        engine.step(return_snapshot=False)
        task = engine._tasks[task_id]
        self.assertEqual(task.status, "delivering")
        self.assertTrue(engine.drones[0].picked_up)
        pickup_time = task.pickup_time
        engine._battery_wh[0] = 5.0
        snapshot = engine.step()
        task = engine._tasks[task_id]
        landing = events_of(engine, "emergency_landing")[0]
        self.assertEqual(landing["reason"], "low_battery")
        self.assertEqual(landing["drone_id"], 0)
        self.assertEqual(landing["task_id"], task_id)
        self.assertEqual(landing["pad_id"], "p2")
        self.assertTrue(landing["alternate_pad"])
        self.assertEqual(task.status, "delivering")
        self.assertEqual(task.drone_id, 0)
        self.assertEqual(engine.drones[0].task_id, task_id)
        self.assertEqual(task.pickup_time, pickup_time)
        self.assertIsNone(task.completion_time)
        self.assertEqual(engine.result()["completed_tasks"], 0)
        self.assertEqual(engine.result()["emergency_landings"], 1)
        self.assertEqual(engine.result()["emergency_requeues"], 0)

        # Arrive at the alternate pad, occupy it, recharge there and resume.
        landed = None
        for _ in range(20):
            snapshot = engine.step()
            if snapshot["drones"][0].get("emergency_state") == "landed":
                landed = snapshot
                break
        self.assertIsNotNone(landed)
        pad = next(item for item in landed["facilities"]
                   if item["id"] == "p2")
        self.assertEqual(pad["occupants"], [0])
        self.assertEqual(pad["reservations"], [])
        self.assertEqual(engine._tasks[task_id].status, "delivering")
        for _ in range(20):
            snapshot = engine.step()
            if snapshot["orders"][0]["status"] == "completed":
                break
        self.assertEqual(engine._tasks[task_id].status, "completed")
        self.assertEqual(engine._tasks[task_id].drone_id, 0)
        self.assertEqual(engine._tasks[task_id].pickup_time, pickup_time)
        result = engine.result()
        self.assertEqual(result["emergency_landings"], 1)
        self.assertEqual(result["emergency_alternate_landings"], 1)
        self.assertEqual(result["emergency_requeues"], 0)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["separation_conflicts"], 0)
        self.assertIn("charge_started", [e["type"] for e in engine.event_log])
        self.assertTrue(any(e["type"] == "emergency_pad_arrived"
                            and e["pad_id"] == "p2"
                            for e in engine.event_log))
        counts = engine.safety_ledger()["counts"]
        self.assertEqual(counts["emergency_landings"], 1)
        self.assertEqual(counts["emergency_alternate_landings"], 1)
        self.assertEqual(result["emergency_landings"], 1)

    def test_picked_up_no_usable_pad_holds_without_false_completion(self):
        engine = self.basic_engine()
        task_id = engine.add_order(START, (9.0, 1.0, 1.0), reward=1.0)
        engine.step(return_snapshot=False)
        engine._battery_wh[0] = 0.1
        snapshot = engine.step()
        position = list(engine.drones[0].position)
        hold = events_of(engine, "emergency_hold")[0]
        self.assertEqual(hold["reason"], "no_usable_pad")
        self.assertEqual(hold["task_id"], task_id)
        self.assertEqual(hold["drone_id"], 0)
        self.assertTrue(hold["picked_up"])
        self.assertEqual(hold["battery_wh"], 0.1)
        task = engine._tasks[task_id]
        self.assertEqual(task.status, "delivering")
        self.assertEqual(task.drone_id, 0)
        self.assertTrue(engine.drones[0].picked_up)
        self.assertIsNone(task.completion_time)
        self.assertEqual(engine.drones[0].position, tuple(position))
        self.assertEqual(snapshot["drones"][0]["emergency_state"], "holding")
        self.assertEqual(engine.result()["low_battery_holds"], 1)
        self.assertEqual(engine.result()["emergency_landings"], 0)
        self.assertEqual(engine.result()["emergency_returns"], 0)
        for _ in range(4):
            snapshot = engine.step()
        self.assertEqual(engine.drones[0].position, tuple(position))
        self.assertEqual(engine._battery_wh[0], 0.1)
        self.assertEqual(engine.result()["low_battery_holds"], 1)
        self.assertEqual(len(events_of(engine, "emergency_hold")), 1)
        self.assertEqual(engine.result()["resource_holds"], 0)
        self.assertEqual(engine.result()["completed_tasks"], 0)
        self.assertEqual(engine._tasks[task_id].status, "delivering")
        counts = engine.safety_ledger()["counts"]
        self.assertEqual(counts["low_battery_holds"], 1)
        self.assertEqual(engine.safety_ledger()["engine_stats"][
            "low_battery_holds"], 1)

    def test_idle_low_battery_takes_alternate_pad_charges_and_returns_home(self):
        engine = self.basic_engine(pads=(HOME, (
            {"id": "p2", "x": 7.0, "y": 1.0, "altitude": 1.0})))
        task_id = engine.add_order(START, (7.0, 1.0, 1.0), reward=1.0)
        for _ in range(6):
            engine.step(return_snapshot=False)
            if engine._tasks[task_id].status == "completed":
                break
        self.assertEqual(engine._tasks[task_id].status, "completed")
        self.assertEqual(engine.drones[0].position, (7.0, 1.0, 1.0))
        engine._battery_wh[0] = 2.0
        snapshot = engine.step()
        returned = events_of(engine, "emergency_return")[0]
        self.assertIsNone(returned["task_id"])
        self.assertEqual(returned["reason"], "low_battery")
        self.assertEqual(returned["pad_id"], "p2")
        self.assertTrue(returned["alternate_pad"])
        self.assertEqual(snapshot["drones"][0]["emergency_state"], "returning")
        pad = next(item for item in snapshot["facilities"] if item["id"] == "p2")
        self.assertEqual(pad["reservations"], [0])
        landed = None
        for _ in range(10):
            snapshot = engine.step()
            if snapshot["drones"][0].get("emergency_state") == "landed":
                landed = snapshot
                break
        self.assertIsNotNone(landed)
        pad = next(item for item in landed["facilities"] if item["id"] == "p2")
        self.assertEqual(pad["occupants"], [0])
        self.assertEqual(pad["reservations"], [])
        self.assertEqual(pad["home_drones"], [])
        home = next(item for item in landed["facilities"] if item["id"] == "p1")
        self.assertEqual(home["occupants"], [])
        self.assertEqual(home["reservations"], [])
        # The landed drone recharges at the alternate pad until home is
        # reachable, then returns and docks at its own home.
        for _ in range(20):
            snapshot = engine.step()
            if snapshot["drones"][0]["lifecycle"] == "docked":
                break
        self.assertEqual(snapshot["drones"][0]["lifecycle"], "docked")
        self.assertEqual(engine.drones[0].position, (1.0, 1.0, 1.0))
        facilities = {item["id"]: item for item in snapshot["facilities"]}
        self.assertEqual(facilities["p1"]["occupants"], [0])
        self.assertEqual(facilities["p2"]["occupants"], [])
        self.assertEqual(facilities["p2"]["reservations"], [])
        self.assertTrue(any(e["type"] == "charge_started"
                            and e["pad_id"] == "p2"
                            for e in engine.event_log))
        self.assertTrue(any(e["type"] == "emergency_pad_arrived"
                            and e["alternate_pad"] is True
                            for e in engine.event_log))
        result = engine.result()
        self.assertEqual(result["emergency_returns"], 2)
        self.assertEqual(result["emergency_alternate_landings"], 1)
        self.assertEqual(result["emergency_landings"], 0)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["separation_conflicts"], 0)
        self.assertTrue(all(value >= 0.0
                            for value in engine._battery_wh.values()))
        counts = engine.safety_ledger()["counts"]
        self.assertEqual(counts["emergency_alternate_landings"], 1)
        self.assertEqual(counts["emergency_returns"], 2)

    def test_idle_no_usable_pad_holds_safely_and_emits_once(self):
        engine = self.basic_engine()
        task_id = engine.add_order(START, (7.0, 1.0, 1.0), reward=1.0)
        for _ in range(6):
            engine.step(return_snapshot=False)
            if engine._tasks[task_id].status == "completed":
                break
        self.assertEqual(engine._tasks[task_id].status, "completed")
        engine._battery_wh[0] = 0.1
        snapshot = engine.step()
        hold = events_of(engine, "emergency_hold")[0]
        self.assertIsNone(hold["task_id"])
        self.assertEqual(hold["reason"], "no_usable_pad")
        self.assertEqual(hold["drone_id"], 0)
        self.assertEqual(hold["battery_wh"], 0.1)
        self.assertEqual(snapshot["drones"][0]["emergency_state"], "holding")
        self.assertEqual(snapshot["drones"][0]["position"], [7.0, 1.0, 1.0])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [])
        self.assertEqual(engine.result()["low_battery_holds"], 1)
        self.assertEqual(engine.result()["emergency_returns"], 0)
        for _ in range(4):
            snapshot = engine.step()
        self.assertEqual(engine.drones[0].position, (7.0, 1.0, 1.0))
        self.assertEqual(engine._battery_wh[0], 0.1)
        self.assertEqual(engine.result()["low_battery_holds"], 1)
        self.assertEqual(len(events_of(engine, "emergency_hold")), 1)
        self.assertEqual(engine.result()["resource_holds"], 0)
        self.assertEqual(engine.safety_ledger()["counts"]
                         ["low_battery_holds"], 1)


class EmergencyServiceTests(EmergencyHelper):
    def make_server(self, **options):
        defaults = dict(
            mode="3d", map_mode="continuous",
            urban_scene=UrbanScene(12, 8, pads=[dict(HOME), dict(ALT)]),
            starts=[START], max_altitude_m=4.0, planner_sample_count=8,
            resource_model="basic", facility_model="basic",
            emergency_model="basic")
        defaults.update(options)
        return create_server(
            SimulationConfig(drone_count=1, queue_limit=8), **defaults)

    def test_create_server_passes_emergency_model(self):
        server = self.make_server()
        try:
            engine = server.engine
            self.assertEqual(engine.emergency_model_name, "basic")
            state = engine.snapshot()
            self.assertEqual(state["emergency_model"], "basic")
            self.assertEqual(state["planner"]["emergency_model"], "basic")
            self.assertEqual(state["drones"][0]["emergency_state"], None)
        finally:
            server.server_close()
        default = self.make_server(
            emergency_model="none", resource_model="none",
            facility_model="none")
        try:
            self.assertEqual(default.engine.emergency_model_name, "none")
            self.assertEqual(default.engine.snapshot()["emergency_model"],
                             "none")
        finally:
            default.server_close()

    def test_create_server_rejects_legacy_modes_and_invalid_combinations(self):
        for mode, map_mode, extra in (
                ("3d", "voxel", dict(
                    urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)],
                    max_altitude_m=5)),
                ("2d", "voxel", dict(grid=Grid(5, 5)))):
            with self.subTest(mode=mode, map_mode=map_mode):
                with self.assertRaises(ValueError) as error:
                    create_server(
                        SimulationConfig(drone_count=1), mode=mode,
                        map_mode=map_mode, emergency_model="basic", **extra)
                self.assertIn("emergency_model", str(error.exception))
        with self.assertRaises(ValueError) as error:
            self.make_server(resource_model="none")
        self.assertIn("resource_model", str(error.exception))
        with self.assertRaises(ValueError) as error:
            self.make_server(facility_model="none")
        self.assertIn("facility_model", str(error.exception))
        for name in ("does_not_exist", "", None, 3):
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    self.make_server(emergency_model=name)


class EmergencyCliTests(unittest.TestCase):
    class FakeServer:
        server_port = 1

        def serve_forever(self):
            raise KeyboardInterrupt

        def server_close(self):
            pass

    def run_main(self, argv):
        stderr = io.StringIO()
        with patch.object(sys, "argv", ["run_session_server.py", *argv]):
            with contextlib.redirect_stderr(stderr):
                with self.assertRaises(SystemExit) as error:
                    run_session_server.main()
        return error.exception.code, stderr.getvalue()

    def capture(self, argv):
        captured = {}

        def fake_create(config, **options):
            captured.update(options)
            return self.FakeServer()

        stdout = io.StringIO()
        with patch.object(run_session_server, "create_server", fake_create):
            with patch.object(sys, "argv", ["run_session_server.py", *argv]):
                with contextlib.redirect_stdout(stdout):
                    run_session_server.main()
        return captured

    def test_cli_passes_emergency_flag_and_keeps_default(self):
        captured = self.capture(
            ["--scene", "", "--emergency-model", "basic",
             "--resource-model", "basic", "--facility-model", "basic"])
        self.assertEqual(captured["emergency_model"], "basic")
        self.assertEqual(captured["map_mode"], "continuous")
        defaults = self.capture(["--scene", ""])
        self.assertEqual(defaults["emergency_model"], "none")

    def test_cli_rejects_legacy_modes_bad_values_and_missing_prerequisites(self):
        code, stderr = self.run_main(
            ["--emergency-model", "basic", "--map-mode", "voxel",
             "--resource-model", "basic", "--facility-model", "basic",
             "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--emergency-model", stderr)
        code, stderr = self.run_main(
            ["--emergency-model", "bogus", "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--emergency-model", stderr)
        code, stderr = self.run_main(
            ["--emergency-model", "basic", "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--resource-model", stderr)
        code, stderr = self.run_main(
            ["--emergency-model", "basic", "--resource-model", "basic",
             "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--facility-model", stderr)

    def test_cli_help_lists_emergency_option(self):
        stdout = io.StringIO()
        with patch.object(sys, "argv", ["run_session_server.py", "--help"]):
            with contextlib.redirect_stdout(stdout):
                with self.assertRaises(SystemExit) as error:
                    run_session_server.main()
        self.assertEqual(error.exception.code, 0)
        self.assertIn("--emergency-model", stdout.getvalue())


if __name__ == "__main__":
    unittest.main()
