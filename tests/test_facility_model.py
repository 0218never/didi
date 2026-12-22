"""Opt-in facility / charging operations for the continuous 3D engine (P0)."""
import contextlib
import io
import json
import sys
import unittest
from unittest.mock import patch

import run_session_server
from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.facilities import (
    facility_model_names,
    normalize_facilities,
    validate_facility_model,
)
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene


START = (0.37, 0.41, 1.13)
PAD_HOME = {"id": "p1", "x": 1.0, "y": 1.0, "altitude": 1.0}
PAD_B = {"id": "p2", "x": 9.0, "y": 1.0, "altitude": 1.0}
LIFECYCLES = {"idle", "docked", "charging", "returning", "to_pickup",
              "delivering"}
FACILITY_EVENTS = ("pad_reserved", "pad_released", "docked", "departed",
                   "charge_started", "charge_finished")

BASE_RESOURCE = dict(
    resource_model="basic", resource_battery_capacity_wh=20.0,
    resource_energy_per_meter_wh=1.0, resource_payload_energy_factor=0.0,
    resource_battery_reserve_fraction=0.0,
    resource_idle_recharge_wh_per_tick=2.0)


def facility_events(engine):
    return [event for event in engine.event_log
            if event["type"] in FACILITY_EVENTS]


class FacilityHelper(unittest.TestCase):
    def engine(self, *, pads=(), starts=(START,), count=None, scene=None,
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

    def basic_resource_engine(self, *, pads=(PAD_HOME,),
                              start=(1.0, 1.0, 1.0), starts=None, **options):
        if starts is None:
            starts = [start]
        defaults = dict(BASE_RESOURCE)
        defaults.update(options)
        defaults.setdefault("facility_model", "basic")
        return self.engine(pads=pads, starts=starts, **defaults)


class FacilityNormalizationTests(unittest.TestCase):
    def test_defaults_overrides_generated_ids_and_unknown_fields(self):
        pads = [
            {"x": 1.0, "y": 2.0, "altitude": 1.5, "label": "ignored"},
            {"id": "b", "x": 3, "y": 4, "altitude": 2,
             "capacity": 4, "charging": False, "available": False,
             "colour": "red"},
        ]
        normalized = normalize_facilities(pads)
        self.assertEqual(normalized, [
            {"id": "pad-0", "position": (1.0, 2.0, 1.5), "capacity": 1,
             "available": True, "charging": True},
            {"id": "b", "position": (3.0, 4.0, 2.0), "capacity": 4,
             "available": False, "charging": False},
        ])
        self.assertEqual(
            normalize_facilities([{"x": 1, "y": 1, "altitude": 1}],
                                 default_capacity=3)[0]["capacity"], 3)
        # Explicit pad capacity wins over the engine-level default.
        self.assertEqual(
            normalize_facilities(
                [{"x": 1, "y": 1, "altitude": 1, "capacity": 2}],
                default_capacity=5)[0]["capacity"], 2)
        self.assertEqual(normalize_facilities(None), [])
        self.assertEqual(normalize_facilities([]), [])
        self.assertEqual(facility_model_names(), ["none", "basic"])
        self.assertEqual(validate_facility_model("basic"), "basic")

    def test_validation_errors(self):
        good = {"id": "a", "x": 1.0, "y": 2.0, "altitude": 1.0}
        invalid_pads = (
            "pads",
            {"id": "a", "x": 1, "y": 1, "altitude": 1},
            [None],
            [{"id": "a", "x": 1, "y": 1}],
            [dict(good, x=float("nan"))],
            [dict(good, y=float("inf"))],
            [dict(good, altitude=True)],
            [dict(good, x="1")],
            [dict(good, id="")],
            [dict(good, id=3)],
            [dict(good), dict(good)],
            [dict(good, capacity=0)],
            [dict(good, capacity=-1)],
            [dict(good, capacity=1.5)],
            [dict(good, capacity=True)],
            [dict(good, charging=1)],
            [dict(good, charging="yes")],
            [dict(good, available=0)],
            [dict(good, available=None)],
        )
        for pads in invalid_pads:
            with self.subTest(pads=pads):
                with self.assertRaises(ValueError):
                    normalize_facilities(pads)
        for default in (0, -1, True, 1.5, "2"):
            with self.subTest(default=default):
                with self.assertRaises(ValueError):
                    normalize_facilities([good], default_capacity=default)
        for name in ("does_not_exist", "", None, 3):
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    validate_facility_model(name)

    def test_engine_rejects_unusable_pads_only_in_basic_mode(self):
        scene = UrbanScene(12, 8, buildings=[
            {"x": 2.0, "y": 2.0, "width": 2.0, "depth": 2.0,
             "height": 2.0}],
            pads=[{"id": "blocked", "x": 3.0, "y": 3.0, "altitude": 1.0}])
        config = SimulationConfig(drone_count=1, arrival_rate=0,
                                  queue_limit=8, max_wait=None)
        # The default facility model does not interpret scene pads.
        legacy = ContinuousUrbanSimulationEngine(
            scene, config, starts=[START], max_altitude_m=4.0,
            planner_sample_count=32)
        self.assertEqual(legacy.facility_model_name, "none")
        with self.assertRaises(ValueError) as error:
            ContinuousUrbanSimulationEngine(
                scene, config, starts=[START], max_altitude_m=4.0,
                planner_sample_count=32, facility_model="basic")
        self.assertIn("blocked", str(error.exception))
        # Malformed facility fields are rejected by the engine in basic mode.
        bad = UrbanScene(12, 8, pads=[
            {"id": "p", "x": 1.0, "y": 1.0, "altitude": 1.0,
             "capacity": 0}])
        with self.assertRaises(ValueError):
            ContinuousUrbanSimulationEngine(
                bad, config, starts=[START], max_altitude_m=4.0,
                planner_sample_count=32, facility_model="basic")


class FacilityDefaultBehaviorTests(FacilityHelper):
    def test_default_none_matches_explicit_none_and_keeps_idle_hold(self):
        default = self.engine(pads=[PAD_HOME], starts=[(4.0, 1.0, 1.0)])
        explicit = self.engine(pads=[PAD_HOME], starts=[(4.0, 1.0, 1.0)],
                               facility_model="none")
        self.assertEqual(default.facility_model_name, "none")
        self.assertEqual(default.pad_capacity, 1)
        self.assertFalse(default._facility_enabled)
        self.assertEqual(default.home_pads, [None])
        default.add_order((4.0, 1.0, 1.0), (6.0, 1.0, 1.0), reward=1.0)
        explicit.add_order((4.0, 1.0, 1.0), (6.0, 1.0, 1.0), reward=1.0)
        for _ in range(3):
            default.step(return_snapshot=False)
            explicit.step(return_snapshot=False)
        self.assertEqual(default.snapshot(), explicit.snapshot())
        self.assertEqual(default.event_log, explicit.event_log)
        self.assertEqual(default.config_fingerprint,
                         explicit.config_fingerprint)
        self.assertEqual(default.session_log["options"]["facility_model"],
                         "none")
        self.assertEqual(default.session_log["options"]["pad_capacity"], 1)
        snapshot = default.snapshot()
        self.assertEqual(snapshot["facility_model"], "none")
        self.assertNotIn("facilities", snapshot)
        self.assertNotIn("home_pads", snapshot)
        self.assertEqual(snapshot["planner"]["facility_model"], "none")
        self.assertEqual(snapshot["planner"]["pad_capacity"], 1)
        self.assertNotIn("facility_pads", snapshot["planner"])
        for drone in snapshot["drones"]:
            self.assertNotIn("lifecycle", drone)
            self.assertNotIn("home_pad", drone)

    def test_default_none_keeps_universal_stationary_recharge(self):
        # No pads => no home in basic mode, so an idle drone must not recharge.
        legacy = self.engine(pads=[], starts=[(4.0, 1.0, 1.0)],
                             **BASE_RESOURCE)
        basic = self.engine(pads=[], starts=[(4.0, 1.0, 1.0)],
                            facility_model="basic", **BASE_RESOURCE)
        self.assertIsNone(basic.home_pads[0])
        for engine in (legacy, basic):
            engine._battery_wh[0] = 10.0
            engine.step(return_snapshot=False)
        self.assertEqual(legacy._battery_wh[0], 12.0)
        self.assertEqual(basic._battery_wh[0], 10.0)
        self.assertEqual(basic.snapshot()["drones"][0]["lifecycle"], "idle")
        self.assertEqual(basic.snapshot()["drones"][0]["status"], "idle")


class HomeAssignmentTests(FacilityHelper):
    def test_explicit_starts_assign_nearest_available_pads_with_capacity(self):
        pads = [
            {"id": "p1", "x": 1.0, "y": 1.0, "altitude": 1.0},
            {"id": "p2", "x": 6.0, "y": 1.0, "altitude": 1.0,
             "capacity": 2},
            {"id": "p3", "x": 3.0, "y": 1.0, "altitude": 1.0,
             "available": False},
        ]
        starts = [(0.5, 1.0, 1.0), (6.0, 1.0, 1.0), (6.0, 3.0, 1.0),
                  (8.0, 5.0, 1.0)]
        engine = self.engine(pads=pads, starts=starts, facility_model="basic")
        self.assertEqual(engine.home_pads, ["p1", "p2", "p2", None])
        snapshot = engine.snapshot()
        self.assertEqual(
            [drone["lifecycle"] for drone in snapshot["drones"]],
            ["returning", "docked", "returning", "idle"])
        self.assertEqual(
            [drone["home_pad"] for drone in snapshot["drones"]],
            ["p1", "p2", "p2", None])
        pads_by_id = {pad["id"]: pad for pad in snapshot["facilities"]}
        self.assertEqual(pads_by_id["p1"]["occupants"], [])
        self.assertEqual(pads_by_id["p1"]["reservations"], [0])
        self.assertEqual(pads_by_id["p1"]["home_drones"], [0])
        self.assertEqual(pads_by_id["p2"]["occupants"], [1])
        self.assertEqual(pads_by_id["p2"]["reservations"], [2])
        self.assertEqual(pads_by_id["p2"]["home_drones"], [1, 2])
        self.assertFalse(pads_by_id["p3"]["available"])
        self.assertEqual(pads_by_id["p3"]["home_drones"], [])
        self.assertEqual(pads_by_id["p3"]["occupants"], [])

    def test_no_starts_align_homes_with_available_pads(self):
        engine = self.engine(
            pads=[PAD_HOME, PAD_B,
                  {"id": "off", "x": 5.0, "y": 5.0, "altitude": 1.0,
                   "available": False}],
            starts=None, count=2, facility_model="basic")
        self.assertEqual(engine.starts, [(1.0, 1.0, 1.0), (9.0, 1.0, 1.0)])
        self.assertEqual(engine.home_pads, ["p1", "p2"])
        snapshot = engine.snapshot()
        self.assertEqual([drone["lifecycle"] for drone in snapshot["drones"]],
                         ["docked", "docked"])
        self.assertEqual(
            [pad["home_drones"] for pad in snapshot["facilities"]],
            [[0], [1], []])

    def test_capacity_greater_than_one_shares_a_home_but_only_one_occupant(self):
        pads = [{"id": "shared", "x": 2.0, "y": 2.0, "altitude": 1.0,
                 "capacity": 2}]
        engine = self.engine(pads=pads, starts=None, count=2,
                             facility_model="basic")
        self.assertEqual(engine.starts[0], (2.0, 2.0, 1.0))
        self.assertNotEqual(engine.starts[1], (2.0, 2.0, 1.0))
        self.assertEqual(engine.home_pads, ["shared", "shared"])
        snapshot = engine.snapshot()
        self.assertEqual([drone["lifecycle"] for drone in snapshot["drones"]],
                         ["docked", "returning"])
        pad = snapshot["facilities"][0]
        self.assertEqual(pad["capacity"], 2)
        self.assertEqual(pad["occupants"], [0])
        self.assertEqual(pad["reservations"], [1])
        self.assertEqual(pad["home_drones"], [0, 1])
        # Continuous separation stays authoritative: the second holder waits
        # instead of co-locating with the docked occupant or at capacity.
        for _ in range(4):
            engine.step(return_snapshot=False)
        snapshot = engine.snapshot()
        self.assertEqual([drone["lifecycle"] for drone in snapshot["drones"]],
                         ["docked", "returning"])
        self.assertEqual(snapshot["facilities"][0]["occupants"], [0])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [1])
        self.assertEqual(engine.result()["collisions"], 0)
        self.assertEqual(engine.result()["separation_conflicts"], 0)

    def test_home_assignment_is_deterministic_with_pad_order_tie_break(self):
        pads = [{"id": "first", "x": 2.0, "y": 2.0, "altitude": 1.0},
                {"id": "second", "x": 6.0, "y": 2.0, "altitude": 1.0}]
        # Start exactly between the two pads: the earlier pad wins the tie.
        starts = [(4.0, 2.0, 1.0)]
        one = self.engine(pads=pads, starts=starts, facility_model="basic")
        two = self.engine(pads=pads, starts=starts, facility_model="basic")
        self.assertEqual(one.home_pads, ["first"])
        self.assertEqual(one.home_pads, two.home_pads)
        self.assertEqual(one.snapshot(), two.snapshot())


class ReturnAndDockingTests(FacilityHelper):
    def test_idle_drone_returns_home_docks_and_events_once(self):
        engine = self.engine(pads=[PAD_HOME], starts=[(3.0, 1.0, 1.0)],
                             facility_model="basic")
        self.assertEqual(engine.home_pads, ["p1"])
        snapshot = engine.snapshot()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["lifecycle"], "returning")
        self.assertEqual(drone["status"], "idle")
        self.assertEqual(drone["home_pad"], "p1")
        self.assertEqual(snapshot["facilities"][0]["reservations"], [0])
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["position"], [1.0, 1.0, 1.0])
        self.assertEqual(drone["lifecycle"], "docked")
        self.assertEqual(drone["status"], "idle")
        self.assertEqual(snapshot["facilities"][0]["occupants"], [0])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [])
        events = facility_events(engine)
        self.assertEqual([(e["tick"], e["type"], e.get("reason"))
                          for e in events],
                         [(1, "pad_released", "docked"),
                          (1, "docked", "at_home")])
        for _ in range(3):
            engine.step(return_snapshot=False)
        events = facility_events(engine)
        self.assertEqual([e["type"] for e in events],
                         ["pad_released", "docked"])
        for event in events:
            self.assertEqual(event["drone_id"], 0)
            self.assertEqual(event["pad_id"], "p1")

    def test_returning_drone_is_dispatchable_and_uses_task_goal(self):
        engine = self.engine(pads=[PAD_HOME], starts=[(5.0, 1.0, 1.0)],
                             facility_model="basic")
        self.assertEqual(engine.snapshot()["drones"][0]["lifecycle"],
                         "returning")
        task_id = engine.add_order((5.0, 1.0, 1.0), (9.0, 1.0, 1.0),
                                   reward=1.0)
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(snapshot["orders"][0]["drone_id"], 0)
        self.assertEqual(drone["lifecycle"], "delivering")
        self.assertEqual(drone["position"], [7.0, 1.0, 1.0])
        # The return reservation was released because the drone took a task.
        self.assertEqual(snapshot["facilities"][0]["reservations"], [])
        self.assertTrue(any(
            e["type"] == "pad_released" and e["reason"] == "assigned_task"
            and e["drone_id"] == 0 for e in facility_events(engine)))
        for _ in range(8):
            snapshot = engine.step()
            if snapshot["drones"][0]["lifecycle"] == "docked":
                break
        self.assertEqual(snapshot["orders"][0]["status"], "completed")
        self.assertEqual(snapshot["drones"][0]["home_pad"], "p1")
        self.assertEqual(snapshot["drones"][0]["lifecycle"], "docked")
        self.assertEqual(snapshot["drones"][0]["position"],
                         [1.0, 1.0, 1.0])

    def test_charging_drone_remains_dispatchable_and_assignment_ends_charge(self):
        engine = self.basic_resource_engine(starts=[(1.0, 1.0, 1.0)],
                                            resource_battery_capacity_wh=10.0)
        engine._battery_wh[0] = 6.0
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["lifecycle"], "charging")
        self.assertEqual(drone["battery_wh"], 8.0)
        self.assertEqual(
            [e["type"] for e in facility_events(engine)],
            ["charge_started"])
        engine.add_order((1.0, 1.0, 1.0), (5.0, 1.0, 1.0), reward=1.0)
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(snapshot["orders"][0]["drone_id"], 0)
        self.assertEqual(drone["lifecycle"], "delivering")
        # Tick 2 did not charge: the drone left at the start of the tick.
        self.assertEqual(drone["battery_wh"], 6.0)
        events = facility_events(engine)
        self.assertEqual(
            [(e["type"], e["reason"]) for e in events],
            [("charge_started", "docked"),
             ("charge_finished", "assigned_task"),
             ("departed", "assigned_task")])
        self.assertEqual(snapshot["facilities"][0]["occupants"], [])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [])


class ChargingTests(FacilityHelper):
    def test_charge_lifecycle_uses_home_pad_rate_cap_and_events_once(self):
        engine = self.basic_resource_engine(starts=[(1.0, 1.0, 1.0)])
        task_id = engine.add_order((1.0, 1.0, 1.0), (5.0, 1.0, 1.0),
                                   reward=1.0)
        history = []
        for _ in range(12):
            snapshot = engine.step()
            drone = snapshot["drones"][0]
            history.append((snapshot["tick"], drone["lifecycle"],
                            drone["battery_wh"]))
        self.assertEqual(engine._tasks[task_id].status, "completed")
        events = facility_events(engine)
        summary = [(e["tick"], e["type"], e.get("reason")) for e in events]
        self.assertEqual(summary, [
            (0, "departed", "assigned_task"),
            (2, "pad_reserved", "returning_home"),
            (4, "pad_released", "docked"),
            (4, "docked", "at_home"),
            (5, "charge_started", "docked"),
            (8, "charge_finished", "battery_full"),
        ])
        started = next(e for e in events if e["type"] == "charge_started")
        finished = next(e for e in events if e["type"] == "charge_finished")
        self.assertEqual(started["drone_id"], 0)
        self.assertEqual(started["pad_id"], "p1")
        self.assertEqual(started["battery_wh"], 12.0)
        self.assertEqual(started["battery_capacity_wh"], 20.0)
        self.assertEqual(started["charge_rate_wh_per_tick"], 2.0)
        self.assertEqual(finished["drone_id"], 0)
        self.assertEqual(finished["pad_id"], "p1")
        self.assertEqual(finished["battery_wh"], 20.0)
        # Battery never exceeds capacity and the drone stays docked afterwads.
        self.assertTrue(all(0.0 <= battery <= 20.0
                            for _, _, battery in history))
        self.assertEqual(history[3], (4, "docked", 12.0))
        self.assertEqual(history[4], (5, "charging", 14.0))
        self.assertEqual(history[7], (8, "docked", 20.0))
        self.assertEqual(history[-1], (12, "docked", 20.0))
        self.assertEqual(
            [e["type"] for e in events if e["type"] == "charge_started"],
            ["charge_started"])
        self.assertEqual(
            [e["type"] for e in events if e["type"] == "charge_finished"],
            ["charge_finished"])
        # Further stationary ticks add no events and do not overcharge.
        for _ in range(3):
            engine.step(return_snapshot=False)
        self.assertEqual(engine._battery_wh[0], 20.0)
        self.assertEqual(facility_events(engine), events)

    def test_charging_disabled_pad_and_zero_rate_never_charge(self):
        disabled = self.basic_resource_engine(
            pads=[dict(PAD_HOME, charging=False)], starts=[(1.0, 1.0, 1.0)],
            resource_battery_capacity_wh=10.0)
        disabled._battery_wh[0] = 4.0
        for _ in range(3):
            disabled.step(return_snapshot=False)
        self.assertEqual(disabled._battery_wh[0], 4.0)
        self.assertEqual(disabled.snapshot()["drones"][0]["lifecycle"],
                         "docked")
        self.assertEqual(disabled.snapshot()["facilities"][0]["occupants"], [0])
        self.assertFalse(disabled.snapshot()["facilities"][0]["charging"])
        self.assertEqual(facility_events(disabled), [])

        zero_rate = self.basic_resource_engine(
            starts=[(1.0, 1.0, 1.0)],
            resource_idle_recharge_wh_per_tick=0.0,
            resource_battery_capacity_wh=10.0)
        zero_rate._battery_wh[0] = 4.0
        zero_rate.step(return_snapshot=False)
        self.assertEqual(zero_rate._battery_wh[0], 4.0)
        self.assertEqual(zero_rate.snapshot()["drones"][0]["lifecycle"],
                         "docked")
        self.assertEqual(facility_events(zero_rate), [])

    def test_unavailable_pad_is_not_home_and_never_charges(self):
        pads = [dict(PAD_HOME, available=False)]
        engine = self.basic_resource_engine(
            pads=pads, starts=[(1.0, 1.0, 1.0)],
            resource_battery_capacity_wh=10.0)
        self.assertIsNone(engine.home_pads[0])
        engine._battery_wh[0] = 4.0
        for _ in range(3):
            engine.step(return_snapshot=False)
        snapshot = engine.snapshot()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["position"], [1.0, 1.0, 1.0])
        self.assertEqual(drone["lifecycle"], "idle")
        self.assertIsNone(drone["home_pad"])
        self.assertEqual(drone["battery_wh"], 4.0)
        pad = snapshot["facilities"][0]
        self.assertFalse(pad["available"])
        self.assertEqual(pad["occupants"], [])
        self.assertEqual(pad["reservations"], [])
        self.assertEqual(pad["home_drones"], [])
        self.assertEqual(facility_events(engine), [])

    def test_non_home_dock_or_stationary_hold_does_not_recharge(self):
        pads = [PAD_HOME, dict(PAD_B, available=False)]
        engine = self.basic_resource_engine(
            pads=pads, starts=[(9.0, 1.0, 1.0)],
            resource_battery_capacity_wh=10.0)
        self.assertEqual(engine.home_pads, ["p1"])
        engine._battery_wh[0] = 0.2
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["position"], [9.0, 1.0, 1.0])
        self.assertEqual(drone["lifecycle"], "returning")
        self.assertEqual(drone["battery_wh"], 0.2)
        self.assertEqual(engine.result()["resource_holds"], 1)
        self.assertTrue(any(e["type"] == "fleet_held"
                            and e.get("reason") == "resource_guard"
                            for e in engine.event_log))
        self.assertEqual(facility_events(engine), [])
        by_id = {pad["id"]: pad for pad in snapshot["facilities"]}
        self.assertEqual(by_id["p2"]["occupants"], [])
        self.assertEqual(by_id["p1"]["occupants"], [])

    def test_per_drone_profile_charge_rate_and_capacity_are_used(self):
        profiles = [
            {"battery_capacity_wh": 10.0, "idle_recharge_wh_per_tick": 1.0},
            {"battery_capacity_wh": 20.0, "idle_recharge_wh_per_tick": 4.0},
        ]
        engine = self.basic_resource_engine(
            pads=[PAD_HOME, PAD_B],
            starts=[(1.0, 1.0, 1.0), (9.0, 1.0, 1.0)], drone_profiles=profiles)
        engine._battery_wh[0] = 5.0
        engine._battery_wh[1] = 8.0
        snapshot = engine.step()
        self.assertEqual([drone["lifecycle"] for drone in snapshot["drones"]],
                         ["charging", "charging"])
        self.assertEqual([drone["battery_wh"] for drone in snapshot["drones"]],
                         [6.0, 12.0])
        self.assertEqual([drone["battery_capacity_wh"]
                          for drone in snapshot["drones"]], [10.0, 20.0])
        for _ in range(3):
            snapshot = engine.step()
        self.assertEqual([drone["battery_wh"] for drone in snapshot["drones"]],
                         [9.0, 20.0])
        self.assertEqual([drone["lifecycle"] for drone in snapshot["drones"]],
                         ["charging", "docked"])
        started = [e for e in facility_events(engine)
                   if e["type"] == "charge_started"]
        self.assertEqual([(e["drone_id"], e["charge_rate_wh_per_tick"])
                          for e in started], [(0, 1.0), (1, 4.0)])
        finished = [e for e in facility_events(engine)
                    if e["type"] == "charge_finished"]
        self.assertEqual([(e["drone_id"], e["reason"]) for e in finished],
                         [(1, "battery_full")])
        for _ in range(2):
            snapshot = engine.step()
        self.assertEqual([drone["battery_wh"] for drone in snapshot["drones"]],
                         [10.0, 20.0])
        self.assertEqual([drone["lifecycle"] for drone in snapshot["drones"]],
                         ["docked", "docked"])
        self.assertEqual(len([e for e in facility_events(engine)
                              if e["type"] == "charge_started"]), 2)


class ResourceGuardCoexistenceTests(FacilityHelper):
    def test_resource_guard_still_holds_fleet_and_docked_drone_charges(self):
        pads = [{"id": "p0", "x": 0.3, "y": 1.0, "altitude": 1.0},
                {"id": "p1", "x": 10.0, "y": 1.0, "altitude": 1.0}]
        engine = self.basic_resource_engine(
            pads=pads, starts=[(0.3, 1.0, 1.0), (10.0, 1.0, 1.0)],
            resource_battery_capacity_wh=100.0,
            resource_idle_recharge_wh_per_tick=3.0)
        engine._battery_wh[0] = 10.0
        task_id = engine.add_order((10.0, 1.0, 1.0), (6.0, 1.0, 1.0),
                                   reward=1.0)
        snapshot = engine.step()
        self.assertEqual(snapshot["orders"][0]["drone_id"], 1)
        self.assertEqual(snapshot["drones"][0]["lifecycle"], "charging")
        self.assertEqual(snapshot["drones"][0]["battery_wh"], 13.0)
        self.assertEqual(snapshot["drones"][1]["battery_wh"], 98.0)
        engine._battery_wh[1] = 0.5
        snapshot = engine.step()
        self.assertEqual(engine.result()["resource_holds"], 1)
        self.assertEqual(snapshot["tick"], 2)
        self.assertEqual(engine._tasks[task_id].status, "delivering")
        self.assertEqual(snapshot["drones"][1]["position"], [8.0, 1.0, 1.0])
        self.assertEqual(snapshot["drones"][1]["battery_wh"], 0.5)
        self.assertEqual(snapshot["drones"][1]["lifecycle"], "delivering")
        # The docked, stationary drone keeps charging through the held tick.
        self.assertEqual(snapshot["drones"][0]["lifecycle"], "charging")
        self.assertEqual(snapshot["drones"][0]["battery_wh"], 16.0)
        self.assertTrue(any(e["type"] == "fleet_held"
                            and e.get("reason") == "resource_guard"
                            for e in engine.event_log))
        self.assertTrue(all(value >= 0.0
                            for value in engine._battery_wh.values()))
        self.assertEqual(engine.result()["collisions"], 0)
        self.assertEqual(engine.result()["separation_conflicts"], 0)

    def test_returning_drone_without_battery_holds_without_recharging(self):
        engine = self.basic_resource_engine(
            pads=[PAD_HOME], starts=[(5.0, 1.0, 1.0)],
            resource_battery_capacity_wh=10.0)
        engine._battery_wh[0] = 0.5
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["position"], [5.0, 1.0, 1.0])
        self.assertEqual(drone["battery_wh"], 0.5)
        self.assertEqual(drone["lifecycle"], "returning")
        self.assertEqual(engine.result()["resource_holds"], 1)
        self.assertEqual(facility_events(engine), [])
        snapshot = engine.step()
        self.assertEqual(snapshot["drones"][0]["position"], [5.0, 1.0, 1.0])
        self.assertEqual(snapshot["drones"][0]["battery_wh"], 0.5)
        self.assertEqual(snapshot["drones"][0]["lifecycle"], "returning")
        self.assertEqual(engine.result()["resource_holds"], 2)


class FacilitySnapshotReplayTests(FacilityHelper):
    def test_snapshot_shape_and_facility_metadata(self):
        engine = self.engine(
            pads=[PAD_HOME, PAD_B],
            starts=[(1.0, 1.0, 1.0), (4.0, 3.0, 1.0)], facility_model="basic")
        snapshot = engine.snapshot()
        self.assertEqual(snapshot["facility_model"], "basic")
        self.assertEqual(snapshot["home_pads"], ["p1", "p2"])
        self.assertIsInstance(snapshot["facilities"], list)
        self.assertEqual(len(snapshot["facilities"]), 2)
        for pad in snapshot["facilities"]:
            self.assertEqual(
                set(pad), {"id", "position", "capacity", "available",
                           "charging", "occupants", "reservations",
                           "home_drones"})
            self.assertEqual(len(pad["position"]), 3)
            self.assertIsInstance(pad["occupants"], list)
            self.assertIsInstance(pad["reservations"], list)
        by_id = {pad["id"]: pad for pad in snapshot["facilities"]}
        self.assertEqual(by_id["p1"]["occupants"], [0])
        self.assertEqual(by_id["p1"]["home_drones"], [0])
        self.assertEqual(by_id["p2"]["reservations"], [1])
        self.assertEqual(by_id["p2"]["home_drones"], [1])
        for drone in snapshot["drones"]:
            self.assertIn(drone["lifecycle"], LIFECYCLES)
            self.assertIn("status", drone)
            self.assertIn("home_pad", drone)
        planner = snapshot["planner"]
        self.assertEqual(planner["facility_model"], "basic")
        self.assertEqual(planner["pad_capacity"], 1)
        self.assertEqual(planner["home_pads"], ["p1", "p2"])
        self.assertEqual(
            [pad["id"] for pad in planner["facility_pads"]], ["p1", "p2"])
        options = engine.session_log["options"]
        self.assertEqual(options["facility_model"], "basic")
        self.assertEqual(options["pad_capacity"], 1)
        self.assertEqual(engine.session_log["home_pads"], ["p1", "p2"])
        self.assertEqual(
            [pad["id"] for pad in engine.session_log["facility_pads"]],
            ["p1", "p2"])

    def test_session_log_replay_roundtrip_and_fingerprint_sensitivity(self):
        engine = self.basic_resource_engine(starts=[(1.0, 1.0, 1.0)])
        engine.add_order((1.0, 1.0, 1.0), (5.0, 1.0, 1.0), reward=1.0)
        for _ in range(10):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["options"]["facility_model"], "basic")
        self.assertEqual(log["options"]["pad_capacity"], 1)
        self.assertEqual(log["home_pads"], ["p1"])
        self.assertEqual([pad["id"] for pad in log["facility_pads"]], ["p1"])
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.facility_model_name, "basic")
        self.assertEqual(clone.home_pads, engine.home_pads)
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone.result(), engine.result())
        self.assertEqual(clone.config_fingerprint,
                         engine.config_fingerprint)
        self.assertIn("charge_finished",
                      [event["type"] for event in clone.event_log])

        same = self.basic_resource_engine(starts=[(1.0, 1.0, 1.0)])
        self.assertEqual(same.config_fingerprint, engine.config_fingerprint)
        without = self.basic_resource_engine(
            starts=[(1.0, 1.0, 1.0)], facility_model="none")
        self.assertNotEqual(without.config_fingerprint,
                            engine.config_fingerprint)
        wider = self.basic_resource_engine(
            starts=[(1.0, 1.0, 1.0)], pad_capacity=2)
        self.assertNotEqual(wider.config_fingerprint,
                            engine.config_fingerprint)
        self.assertEqual(wider.home_pads, ["p1"])
        self.assertEqual(wider.facility_pads[0]["capacity"], 2)
        no_charge = self.basic_resource_engine(
            pads=[dict(PAD_HOME, charging=False)],
            starts=[(1.0, 1.0, 1.0)])
        self.assertNotEqual(no_charge.config_fingerprint,
                            engine.config_fingerprint)
        unavailable = self.basic_resource_engine(
            pads=[dict(PAD_HOME, available=False)],
            starts=[(1.0, 1.0, 1.0)])
        self.assertNotEqual(unavailable.config_fingerprint,
                            engine.config_fingerprint)
        self.assertIsNone(unavailable.home_pads[0])

    def test_old_logs_without_facility_options_default_to_none(self):
        engine = self.engine(pads=[PAD_HOME], starts=[START])
        engine.add_order(START, (2.37, 0.41, 1.13), reward=1.0)
        for _ in range(3):
            engine.step(return_snapshot=False)
        old = json.loads(json.dumps(engine.session_log))
        del old["options"]["facility_model"]
        del old["options"]["pad_capacity"]
        clone = ContinuousUrbanSimulationEngine.from_session_log(old)
        self.assertEqual(clone.facility_model_name, "none")
        self.assertEqual(clone.pad_capacity, 1)
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone.config_fingerprint,
                         engine.config_fingerprint)
        self.assertNotIn("facilities", clone.snapshot())

        basic = self.basic_resource_engine(starts=[(1.0, 1.0, 1.0)])
        basic.step(return_snapshot=False)
        stripped = json.loads(json.dumps(basic.session_log))
        del stripped["options"]["facility_model"]
        del stripped["options"]["pad_capacity"]
        del stripped["home_pads"]
        del stripped["facility_pads"]
        replay = ContinuousUrbanSimulationEngine.from_session_log(stripped)
        self.assertEqual(replay.facility_model_name, "none")
        self.assertNotIn("facilities", replay.snapshot())
        for drone in replay.snapshot()["drones"]:
            self.assertNotIn("lifecycle", drone)
            self.assertNotIn("home_pad", drone)
        self.assertEqual(replay.home_pads, [None])


class FacilityServiceTests(FacilityHelper):
    def make_server(self, **options):
        defaults = dict(
            mode="3d", map_mode="continuous",
            urban_scene=UrbanScene(12, 8, pads=[dict(PAD_HOME),
                                                dict(PAD_B)]),
            starts=[(1.0, 1.0, 1.0)], max_altitude_m=4.0,
            planner_sample_count=8)
        defaults.update(options)
        return create_server(
            SimulationConfig(drone_count=1, queue_limit=8), **defaults)

    def test_create_server_passes_facility_options_and_exposes_state(self):
        server = self.make_server(facility_model="basic", pad_capacity=2)
        try:
            engine = server.engine
            self.assertEqual(engine.facility_model_name, "basic")
            self.assertEqual(engine.pad_capacity, 2)
            self.assertEqual(engine.home_pads, ["p1"])
            self.assertEqual(engine.facility_pads[0]["capacity"], 2)
            state = engine.snapshot()
            self.assertEqual(state["facility_model"], "basic")
            self.assertEqual(state["drones"][0]["lifecycle"], "docked")
            self.assertEqual(state["drones"][0]["home_pad"], "p1")
            self.assertEqual(state["planner"]["facility_model"], "basic")
            self.assertEqual(state["planner"]["pad_capacity"], 2)
            self.assertEqual(state["facilities"][0]["capacity"], 2)
            self.assertEqual(state["facilities"][0]["occupants"], [0])
            self.assertNotIn("battery_wh", state["drones"][0])
        finally:
            server.server_close()

    def test_create_server_defaults_to_none_and_works_without_resources(self):
        server = self.make_server()
        try:
            self.assertEqual(server.engine.facility_model_name, "none")
            self.assertEqual(server.engine.pad_capacity, 1)
            state = server.engine.snapshot()
            self.assertEqual(state["facility_model"], "none")
            self.assertNotIn("facilities", state)
            self.assertNotIn("lifecycle", state["drones"][0])
        finally:
            server.server_close()

    def test_create_server_rejects_facility_mode_in_legacy_modes(self):
        for mode, map_mode, extra in (
                ("3d", "voxel", dict(urban_scene=UrbanScene(7, 6),
                                     starts=[(0, 0, 0)], max_altitude_m=5)),
                ("2d", "voxel", dict(grid=Grid(5, 5)))):
            with self.subTest(mode=mode, map_mode=map_mode):
                with self.assertRaises(ValueError) as error:
                    create_server(SimulationConfig(drone_count=1),
                                  mode=mode, map_mode=map_mode,
                                  facility_model="basic", **extra)
                self.assertIn("facility_model", str(error.exception))

    def test_create_server_rejects_invalid_facility_settings(self):
        for facility_model in ("does_not_exist", "", None, 3):
            with self.subTest(facility_model=facility_model):
                with self.assertRaises(ValueError):
                    self.make_server(facility_model=facility_model)
        for pad_capacity in (0, -1, True, 1.5, "2"):
            with self.subTest(pad_capacity=pad_capacity):
                with self.assertRaises(ValueError):
                    self.make_server(facility_model="basic",
                                     pad_capacity=pad_capacity)


class FacilityCliTests(unittest.TestCase):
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

    def test_cli_passes_facility_flags_and_keeps_defaults(self):
        captured = self.capture(["--scene", "", "--facility-model", "basic",
                                 "--pad-capacity", "2"])
        self.assertEqual(captured["facility_model"], "basic")
        self.assertEqual(captured["pad_capacity"], 2)
        self.assertEqual(captured["map_mode"], "continuous")
        defaults = self.capture(["--scene", ""])
        self.assertEqual(defaults["facility_model"], "none")
        self.assertEqual(defaults["pad_capacity"], 1)

    def test_cli_rejects_facility_flags_in_legacy_mode_and_bad_values(self):
        code, stderr = self.run_main(
            ["--facility-model", "basic", "--map-mode", "voxel", "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--facility-model", stderr)
        code, stderr = self.run_main(
            ["--facility-model", "bogus", "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--facility-model", stderr)
        code, stderr = self.run_main(
            ["--facility-model", "basic", "--pad-capacity", "0",
             "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--pad-capacity", stderr)
        code, stderr = self.run_main(
            ["--pad-capacity", "2", "--map-mode", "voxel", "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--pad-capacity", stderr)

    def test_cli_help_lists_facility_options(self):
        stdout = io.StringIO()
        with patch.object(sys, "argv", ["run_session_server.py", "--help"]):
            with contextlib.redirect_stdout(stdout):
                with self.assertRaises(SystemExit) as error:
                    run_session_server.main()
        self.assertEqual(error.exception.code, 0)
        self.assertIn("--facility-model", stdout.getvalue())
        self.assertIn("--pad-capacity", stdout.getvalue())


if __name__ == "__main__":
    unittest.main()
