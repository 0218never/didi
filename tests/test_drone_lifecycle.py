"""Fast checks for manual drone operational lifecycle in the continuous engine."""
import json
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim.continuous_session import (
    ContinuousUrbanSimulationEngine,
    OPERATIONAL_STATUSES,
    normalize_drone_status,
)
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene


START = (0.37, 0.41, 1.13)
OTHER = (3.63, 2.17, 1.6)
DESTINATION = (4.37, 0.41, 1.13)
PAD_HOME = {"id": "p1", "x": 1.0, "y": 1.0, "altitude": 1.0}
BASE_RESOURCE = dict(
    resource_model="basic", resource_battery_capacity_wh=20.0,
    resource_energy_per_meter_wh=1.0, resource_payload_energy_factor=0.0,
    resource_battery_reserve_fraction=0.0,
    resource_idle_recharge_wh_per_tick=2.0)


def lifecycle_events(engine):
    return [event for event in engine.event_log
            if event["type"].startswith("drone_status")]


def facility_events(engine):
    return [event for event in engine.event_log
            if event["type"] in (
                "pad_reserved", "pad_released", "docked", "departed",
                "charge_started", "charge_finished")]


class LifecycleHelper(unittest.TestCase):
    def engine(self, *, count=None, starts=None, scene=None, **options):
        if starts is None:
            starts = [START] if count in (None, 1) else [START, OTHER][:count]
        if count is None:
            count = len(starts)
        if scene is None:
            scene = UrbanScene(10, 6)
        config = SimulationConfig(
            drone_count=count, arrival_rate=0,
            queue_limit=options.pop("queue_limit", 8),
            max_wait=options.pop("max_wait", None), solver="python")
        defaults = dict(max_altitude_m=4.0, radius_m=0.15, tick_seconds=1.0,
                        max_speed_m_s=2.0, planner_sample_count=32)
        defaults.update(options)
        return ContinuousUrbanSimulationEngine(
            scene, config, starts=list(starts), **defaults)


class DefaultAndValidationTests(LifecycleHelper):
    def test_default_available_and_no_lifecycle_commands_keep_behavior(self):
        engine = self.engine()
        twin = self.engine()
        self.assertEqual(engine.config_fingerprint, twin.config_fingerprint)
        drone = engine.snapshot()["drones"][0]
        self.assertEqual(drone["operational_status"], "available")
        self.assertTrue(drone["available"])
        self.assertEqual(drone["operational_since_tick"], 0)
        self.assertIsNone(drone["operational_until_tick"])
        self.assertEqual(drone["operational_reason"], "")
        # No facility model and no lifecycle command: historical snapshot
        # shape is preserved (the operational fields are the only additions).
        self.assertNotIn("lifecycle", drone)
        self.assertEqual(engine.snapshot()["unavailable_drones"], [])
        self.assertEqual(engine.lifecycle_ledger()["change_count"], 0)
        self.assertEqual(engine.lifecycle_ledger()["issues"], [])
        for _ in range(3):
            engine.step(return_snapshot=False)
            twin.step(return_snapshot=False)
        self.assertEqual(engine.snapshot(), twin.snapshot())
        self.assertEqual(engine.event_log, twin.event_log)
        self.assertEqual(lifecycle_events(engine), [])
        self.assertEqual(
            engine.ledger()["lifecycle_ledger"]["counts"]["status_changes"], 0)
        # Runtime lifecycle state is not part of the configuration fingerprint.
        engine.set_drone_status(0, "maintenance", reason="fingerprint_check")
        self.assertEqual(engine.config_fingerprint, twin.config_fingerprint)

    def test_status_aliases_and_validation_leave_state_and_inputs_untouched(self):
        self.assertEqual(OPERATIONAL_STATUSES,
                         ("available", "maintenance", "faulted", "grounded"))
        for alias, canonical in (("available", "available"),
                                 ("idle", "available"),
                                 ("repaired", "available"),
                                 ("maintenance", "maintenance"),
                                 ("faulted", "faulted"),
                                 ("grounded", "grounded")):
            with self.subTest(alias=alias):
                self.assertEqual(normalize_drone_status(alias), canonical)
        for bad_status in ("fault", "unknown", "AVAILABLE", "idle ", "", None,
                           3, True):
            with self.subTest(status=bad_status):
                with self.assertRaises(ValueError):
                    normalize_drone_status(bad_status)

        engine = self.engine()
        inputs_before = len(engine._inputs)
        pending_before = len(engine._pending)
        bad_commands = (
            (-1, "maintenance", {}), (1, "maintenance", {}),
            (True, "maintenance", {}), ("0", "maintenance", {}),
            (1.0, "maintenance", {}), (None, "maintenance", {}),
            (0, "idle ", {}), (0, "broken", {}), (0, None, {}),
            (0, "maintenance", {"duration_ticks": 0}),
            (0, "maintenance", {"duration_ticks": -1}),
            (0, "maintenance", {"duration_ticks": True}),
            (0, "maintenance", {"duration_ticks": 1.5}),
            (0, "maintenance", {"duration_ticks": "2"}),
            (0, "faulted", {"duration_ticks": 2}),
            (0, "grounded", {"duration_ticks": 2}),
            (0, "available", {"duration_ticks": 2}),
            (0, "repaired", {"duration_ticks": 2}),
            (0, "maintenance", {"reason": None}),
            (0, "maintenance", {"reason": 7}),
            (0, "maintenance", {"reason": "x" * 257}),
        )
        for drone_id, status, options in bad_commands:
            with self.subTest(drone_id=drone_id, status=status, options=options):
                with self.assertRaises(ValueError):
                    engine.set_drone_status(drone_id, status, **options)
        self.assertEqual(len(engine._inputs), inputs_before)
        self.assertEqual(len(engine._pending), pending_before)
        self.assertEqual(engine.tick, 0)
        self.assertEqual(
            engine.snapshot()["drones"][0]["operational_status"], "available")
        self.assertFalse(lifecycle_events(engine))

        # Setting the already-current status is queued and applied as an
        # idempotent no-op (an ignored audit event, no state change).
        engine.set_drone_status(0, "available", reason="noop")
        self.assertEqual(engine._inputs[-1]["status"], "available")
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["operational_status"], "available")
        self.assertEqual(drone["operational_since_tick"], 0)
        self.assertEqual(drone["operational_reason"], "")
        ignored = [event for event in engine.event_log
                   if event["type"] == "drone_status_ignored"]
        self.assertEqual(len(ignored), 1)
        self.assertEqual(ignored[0]["reason"], "unchanged")
        self.assertEqual(ignored[0]["command_reason"], "noop")
        self.assertEqual(ignored[0]["requested_status"], "available")
        self.assertEqual(
            [event for event in engine.event_log
             if event["type"] == "drone_status_changed"], [])
        self.assertEqual(engine.lifecycle_ledger()["counts"]["ignored_commands"],
                         1)


class MaintenanceTests(LifecycleHelper):
    def test_maintenance_duration_starts_next_tick_excludes_dispatch_and_expires(self):
        engine = self.engine()
        self.assertEqual(engine.set_drone_status(
            0, "maintenance", duration_ticks=2, reason="scheduled_check"), 0)
        queued = engine._inputs[-1]
        self.assertEqual(queued["type"], "drone_status")
        self.assertEqual(queued["effective_tick"], 0)
        self.assertEqual(queued["drone_id"], 0)
        self.assertEqual(queued["duration_ticks"], 2)
        self.assertEqual(queued["reason"], "scheduled_check")
        # The command is queued, not applied yet.
        self.assertEqual(
            engine.snapshot()["drones"][0]["operational_status"], "available")
        engine.add_order(START, DESTINATION, reward=5.0)

        first = engine.step()
        drone = first["drones"][0]
        self.assertEqual(first["tick"], 1)
        self.assertEqual(drone["operational_status"], "maintenance")
        self.assertFalse(drone["available"])
        self.assertEqual(drone["status"], "idle")  # task-derived status kept
        self.assertEqual(drone["lifecycle"], "maintenance")
        self.assertEqual(drone["operational_since_tick"], 1)
        self.assertEqual(drone["operational_until_tick"], 3)
        self.assertEqual(drone["operational_reason"], "scheduled_check")
        self.assertIsNone(drone["task_id"])
        self.assertEqual(first["orders"][0]["status"], "waiting")
        self.assertIsNone(first["orders"][0]["drone_id"])
        self.assertEqual(first["unavailable_drones"], [0])
        self.assertNotIn("order_assigned",
                         [event["type"] for event in first["recent_events"]])

        second = engine.step()
        self.assertEqual(second["tick"], 2)
        self.assertEqual(second["drones"][0]["operational_status"], "maintenance")
        self.assertEqual(second["drones"][0]["operational_until_tick"], 3)
        self.assertEqual(second["orders"][0]["status"], "waiting")
        self.assertEqual(second["unavailable_drones"], [0])

        third = engine.step()
        self.assertEqual(third["tick"], 3)
        drone = third["drones"][0]
        self.assertEqual(drone["operational_status"], "available")
        self.assertTrue(drone["available"])
        self.assertIsNone(drone["operational_until_tick"])
        self.assertEqual(drone["operational_reason"], "")
        self.assertEqual(drone["operational_since_tick"], 3)
        self.assertEqual(drone["lifecycle"], "idle")
        self.assertEqual(third["unavailable_drones"], [])
        # Expiry happens at the tick boundary after that tick's dispatch, so
        # the order is still waiting at tick 3 and can be assigned from tick 4.
        self.assertEqual(third["orders"][0]["status"], "waiting")
        self.assertEqual(third["orders"][0]["drone_id"], None)

        fourth = engine.step()
        self.assertEqual(fourth["orders"][0]["drone_id"], 0)
        self.assertIn(fourth["orders"][0]["status"], ("to_pickup", "delivering"))

        changes = [event for event in engine.event_log
                   if event["type"] == "drone_status_changed"]
        self.assertEqual(len(changes), 2)
        started, finished = changes
        self.assertEqual((started["from_status"], started["to_status"]),
                         ("available", "maintenance"))
        self.assertEqual(started["cause"], "command")
        self.assertEqual(started["reason"], "scheduled_check")
        self.assertEqual(started["duration_ticks"], 2)
        self.assertEqual(started["until_tick"], 3)
        self.assertEqual(started["since_tick"], 1)
        self.assertEqual(started["drone_id"], 0)
        self.assertEqual(started["tick"], 0)  # tick processing the command
        self.assertEqual((finished["from_status"], finished["to_status"]),
                         ("maintenance", "available"))
        self.assertEqual(finished["cause"], "duration_expired")
        self.assertEqual(finished["reason"], "scheduled_check")
        self.assertIsNone(finished["duration_ticks"])
        self.assertIsNone(finished["until_tick"])
        self.assertEqual(finished["ended_duration_ticks"], 2)
        self.assertEqual(finished["ended_until_tick"], 3)
        self.assertEqual(finished["since_tick"], 3)
        self.assertEqual(finished["tick"], 3)

        ledger = engine.lifecycle_ledger()
        self.assertEqual(ledger["change_count"], 2)
        self.assertEqual(ledger["counts"], {
            "status_changes": 2, "maintenance_starts": 1,
            "maintenance_finishes": 1, "faults": 0, "groundings": 0,
            "restorations": 1, "duration_expirations": 1,
            "ignored_commands": 0})
        self.assertEqual(
            [(row["drone_id"], row["from_status"], row["to_status"],
              row["cause"], row["reason"], row["duration_ticks"],
              row["until_tick"], row["since_tick"])
             for row in ledger["changes"]],
            [(0, "available", "maintenance", "command",
              "scheduled_check", 2, 3, 1),
             (0, "maintenance", "available", "duration_expired",
              "scheduled_check", None, None, 3)])
        self.assertEqual(engine.ledger()["lifecycle_ledger"], ledger)
        safety = engine.safety_ledger()["counts"]
        self.assertEqual(safety["status_changes"], 2)
        self.assertEqual(safety["maintenance_starts"], 1)
        self.assertEqual(safety["maintenance_finishes"], 1)
        self.assertEqual(safety["restorations"], 1)
        self.assertEqual(safety["faults"], 0)

        for _ in range(5):
            if engine.result()["completed_tasks"]:
                break
            engine.step(return_snapshot=False)
        self.assertEqual(engine.result()["completed_tasks"], 1)
        self.assertEqual(
            [event for event in engine.event_log
             if event["type"] == "drone_status_changed"], changes)

    def test_faulted_and_grounded_persist_until_explicit_restore(self):
        engine = self.engine()
        engine.set_drone_status(0, "faulted", reason="motor_failure")
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual((snapshot["tick"], drone["operational_status"]),
                         (1, "faulted"))
        self.assertEqual(drone["operational_since_tick"], 1)
        self.assertIsNone(drone["operational_until_tick"])
        self.assertEqual(drone["operational_reason"], "motor_failure")
        self.assertEqual(drone["lifecycle"], "faulted")
        self.assertFalse(drone["available"])

        # Repeating the same status neither resets the since tick/reason nor
        # starts a new duration; it is an explicit no-op audit event.
        engine.set_drone_status(0, "faulted", reason="second_fault_command")
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["operational_since_tick"], 1)
        self.assertEqual(drone["operational_reason"], "motor_failure")
        for _ in range(3):
            snapshot = engine.step()
        self.assertEqual(snapshot["tick"], 5)
        self.assertEqual(snapshot["drones"][0]["operational_status"], "faulted")

        engine.set_drone_status(0, "repaired", reason="motor_replaced")
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(snapshot["tick"], 6)
        self.assertEqual(drone["operational_status"], "available")
        self.assertEqual(drone["operational_since_tick"], 6)
        self.assertEqual(drone["operational_reason"], "")
        self.assertTrue(drone["available"])
        self.assertEqual(drone["lifecycle"], "idle")

        engine.set_drone_status(0, "grounded", reason="weather")
        snapshot = engine.step()
        self.assertEqual(snapshot["drones"][0]["operational_status"], "grounded")
        self.assertEqual(snapshot["drones"][0]["operational_reason"], "weather")
        self.assertIsNone(snapshot["drones"][0]["operational_until_tick"])
        for _ in range(3):
            snapshot = engine.step()
        self.assertEqual(snapshot["drones"][0]["operational_status"], "grounded")
        self.assertEqual(snapshot["drones"][0]["operational_since_tick"], 7)

        engine.set_drone_status(0, "available", reason="weather_cleared")
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(drone["operational_status"], "available")
        self.assertEqual(drone["operational_since_tick"], snapshot["tick"])
        self.assertEqual(drone["operational_reason"], "")

        changes = [event for event in engine.event_log
                   if event["type"] == "drone_status_changed"]
        self.assertEqual(
            [(event["from_status"], event["to_status"], event["cause"],
              event["reason"]) for event in changes],
            [("available", "faulted", "command", "motor_failure"),
             ("faulted", "available", "command", "motor_replaced"),
             ("available", "grounded", "command", "weather"),
             ("grounded", "available", "command", "weather_cleared")])
        ignored = [event for event in engine.event_log
                   if event["type"] == "drone_status_ignored"]
        self.assertEqual(len(ignored), 1)
        self.assertEqual(ignored[0]["reason"], "unchanged")
        self.assertEqual(ignored[0]["command_reason"], "second_fault_command")
        counts = engine.lifecycle_ledger()["counts"]
        self.assertEqual((counts["faults"], counts["groundings"],
                          counts["restorations"]), (1, 1, 2))
        self.assertEqual(engine.safety_ledger()["counts"]["faults"], 1)
        self.assertEqual(engine.safety_ledger()["counts"]["groundings"], 1)

    def test_active_task_status_command_is_rejected_and_ownership_preserved(self):
        engine = self.engine()
        task_id = engine.add_order(START, DESTINATION, reward=5.0)
        snapshot = engine.step()
        drone = engine.drones[0]
        order = engine._tasks[task_id]
        self.assertEqual(drone.task_id, task_id)
        self.assertEqual(order.drone_id, 0)
        picked_up_before = drone.picked_up
        self.assertIn(snapshot["orders"][0]["status"],
                      ("to_pickup", "delivering"))
        inputs_before = len(engine._inputs)
        pending_before = len(engine._pending)
        for status, options in (("maintenance", {"duration_ticks": 3}),
                                ("faulted", {}), ("grounded", {}),
                                ("available", {})):
            with self.subTest(status=status):
                with self.assertRaises(ValueError):
                    engine.set_drone_status(0, status, reason="while_busy",
                                            **options)
        self.assertEqual(len(engine._inputs), inputs_before)
        self.assertEqual(len(engine._pending), pending_before)
        self.assertEqual(drone.task_id, task_id)
        self.assertEqual(order.drone_id, 0)
        self.assertEqual(drone.picked_up, picked_up_before)
        self.assertEqual(
            engine.snapshot()["drones"][0]["operational_status"], "available")
        self.assertEqual(lifecycle_events(engine), [])

        for _ in range(8):
            if engine.result()["completed_tasks"]:
                break
            engine.step(return_snapshot=False)
        self.assertEqual(engine.result()["completed_tasks"], 1)
        self.assertIsNone(engine.drones[0].task_id)
        # Once idle again the same kind of command is accepted.
        engine.set_drone_status(0, "grounded", reason="after_flight")
        snapshot = engine.step()
        self.assertEqual(snapshot["drones"][0]["operational_status"], "grounded")


class FacilityAndResourceLifecycleTests(LifecycleHelper):
    def basic_engine(self, *, starts, pads=(PAD_HOME,), **options):
        defaults = dict(BASE_RESOURCE)
        defaults.update(options)
        return self.engine(
            scene=UrbanScene(12, 8, pads=[dict(pad) for pad in pads]),
            starts=starts, facility_model="basic", **defaults)

    def test_facility_maintenance_ends_charge_excludes_dispatch_and_resumes(self):
        engine = self.basic_engine(starts=[(1.0, 1.0, 1.0)])
        engine._battery_wh[0] = 10.0
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(snapshot["tick"], 1)
        self.assertEqual(drone["lifecycle"], "charging")
        self.assertEqual(drone["battery_wh"], 12.0)
        self.assertEqual(snapshot["facilities"][0]["occupants"], [0])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [])
        self.assertEqual(
            len([event for event in engine.event_log
                 if event["type"] == "charge_started"]), 1)

        engine.set_drone_status(0, "maintenance", duration_ticks=3,
                                reason="inspection")
        engine.add_order((1.0, 1.0, 1.0), (5.0, 1.0, 1.0), reward=1.0)
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(snapshot["tick"], 2)
        self.assertEqual(drone["operational_status"], "maintenance")
        self.assertEqual(drone["lifecycle"], "maintenance")
        self.assertEqual(drone["operational_since_tick"], 2)
        self.assertEqual(drone["operational_until_tick"], 5)
        self.assertEqual(drone["operational_reason"], "inspection")
        self.assertIsNone(drone["task_id"])
        self.assertEqual(snapshot["orders"][0]["status"], "waiting")
        self.assertEqual(drone["battery_wh"], 12.0)
        self.assertFalse(engine._charging[0])
        # The docked drone keeps its pad occupant slot; charging stops.
        self.assertEqual(snapshot["facilities"][0]["occupants"], [0])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [])
        finished = [event for event in engine.event_log
                    if event["type"] == "charge_finished"]
        self.assertEqual(len(finished), 1)
        self.assertEqual(finished[0]["reason"], "maintenance")
        self.assertEqual(finished[0]["drone_id"], 0)
        self.assertEqual(finished[0]["pad_id"], "p1")
        self.assertEqual(finished[0]["battery_wh"], 12.0)
        status_events = [event for event in engine.event_log
                         if event["type"] == "drone_status_changed"]
        self.assertEqual(len(status_events), 1)

        for expected_tick in (3, 4):
            snapshot = engine.step()
            drone = snapshot["drones"][0]
            self.assertEqual(snapshot["tick"], expected_tick)
            self.assertEqual(drone["operational_status"], "maintenance")
            self.assertEqual(drone["lifecycle"], "maintenance")
            self.assertEqual(drone["battery_wh"], 12.0)
            self.assertEqual(snapshot["orders"][0]["status"], "waiting")
            self.assertEqual(snapshot["facilities"][0]["occupants"], [0])
            self.assertEqual(snapshot["facilities"][0]["reservations"], [])
            self.assertFalse(engine._charging[0])

        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(snapshot["tick"], 5)
        self.assertEqual(drone["operational_status"], "available")
        self.assertIsNone(drone["operational_until_tick"])
        self.assertEqual(drone["lifecycle"], "charging")
        self.assertEqual(drone["battery_wh"], 14.0)
        self.assertEqual(snapshot["facilities"][0]["occupants"], [0])
        self.assertEqual(snapshot["orders"][0]["status"], "waiting")
        self.assertEqual(
            len([event for event in engine.event_log
                 if event["type"] == "charge_started"]), 2)
        self.assertEqual(engine.event_log[-2]["type"], "charge_started")

        snapshot = engine.step()
        self.assertEqual(snapshot["tick"], 6)
        drone = snapshot["drones"][0]
        self.assertEqual(snapshot["orders"][0]["drone_id"], 0)
        self.assertIn(snapshot["orders"][0]["status"],
                      ("to_pickup", "delivering"))
        self.assertEqual(drone["task_id"], 0)
        self.assertEqual(snapshot["facilities"][0]["occupants"], [])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [])
        self.assertFalse(engine._charging[0])
        departed = [event for event in engine.event_log
                    if event["type"] == "departed"]
        self.assertEqual(len(departed), 1)
        self.assertEqual(departed[0]["reason"], "assigned_task")
        charges = [event for event in engine.event_log
                   if event["type"] == "charge_finished"]
        self.assertEqual(charges[-1]["reason"], "assigned_task")

        for _ in range(10):
            if engine.result()["completed_tasks"]:
                break
            snapshot = engine.step()
        self.assertEqual(engine.result()["completed_tasks"], 1)
        self.assertTrue(all(0.0 <= value <= 20.0
                            for value in engine._battery_wh.values()))

    def test_faulted_drone_releases_pad_reservation_and_does_not_return(self):
        engine = self.basic_engine(starts=[(5.0, 1.0, 1.0)])
        initial = engine.snapshot()
        drone = initial["drones"][0]
        self.assertEqual(drone["lifecycle"], "returning")
        self.assertEqual(drone["operational_status"], "available")
        self.assertEqual(initial["facilities"][0]["occupants"], [])
        self.assertEqual(initial["facilities"][0]["reservations"], [0])

        engine.set_drone_status(0, "faulted", reason="motor_failure")
        for expected_tick in (1, 2, 3):
            snapshot = engine.step()
            drone = snapshot["drones"][0]
            self.assertEqual(snapshot["tick"], expected_tick)
            self.assertEqual(drone["position"], [5.0, 1.0, 1.0])
            self.assertEqual(drone["operational_status"], "faulted")
            self.assertEqual(drone["lifecycle"], "faulted")
            self.assertFalse(drone["available"])
            self.assertEqual(snapshot["facilities"][0]["occupants"], [])
            self.assertEqual(snapshot["facilities"][0]["reservations"], [])
            self.assertFalse(engine._reserved[0])
        released = [event for event in engine.event_log
                    if event["type"] == "pad_released"]
        self.assertEqual(len(released), 1)
        self.assertEqual(released[0]["reason"], "unavailable")
        self.assertEqual(released[0]["operational_status"], "faulted")
        self.assertEqual(released[0]["drone_id"], 0)
        self.assertEqual(lifecycle_events(engine)[-1]["to_status"], "faulted")

        engine.set_drone_status(0, "repaired", reason="motor_replaced")
        snapshot = engine.step()
        drone = snapshot["drones"][0]
        self.assertEqual(snapshot["tick"], 4)
        self.assertEqual(drone["operational_status"], "available")
        self.assertEqual(drone["lifecycle"], "returning")
        self.assertNotEqual(drone["position"], [5.0, 1.0, 1.0])
        self.assertEqual(snapshot["facilities"][0]["occupants"], [])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [0])
        reserved = [event for event in engine.event_log
                    if event["type"] == "pad_reserved"]
        self.assertEqual(len(reserved), 1)
        self.assertEqual(reserved[0]["reason"], "returning_home")
        self.assertGreater(reserved[0]["tick"], 0)

        for _ in range(5):
            snapshot = engine.step()
            if snapshot["facilities"][0]["occupants"] == [0]:
                break
        self.assertEqual(snapshot["facilities"][0]["occupants"], [0])
        self.assertEqual(snapshot["facilities"][0]["reservations"], [])
        self.assertEqual(snapshot["drones"][0]["position"], [1.0, 1.0, 1.0])
        self.assertIn(snapshot["drones"][0]["lifecycle"],
                      ("docked", "charging"))
        docked = [event for event in engine.event_log
                  if event["type"] == "docked"]
        self.assertEqual(len(docked), 1)
        self.assertEqual(docked[0]["pad_id"], "p1")

    def test_unavailable_drone_never_gets_legacy_stationary_recharge(self):
        engine = self.engine(**BASE_RESOURCE)
        engine._battery_wh[0] = 0.1
        engine.set_drone_status(0, "maintenance", reason="charge_blocked")
        for _ in range(3):
            snapshot = engine.step()
            self.assertEqual(snapshot["drones"][0]["battery_wh"], 0.1)
            self.assertEqual(snapshot["drones"][0]["operational_status"],
                             "maintenance")
        self.assertEqual(engine.result()["resource_holds"], 0)
        engine.set_drone_status(0, "available", reason="restored")
        snapshot = engine.step()
        self.assertEqual(snapshot["drones"][0]["operational_status"], "available")
        self.assertAlmostEqual(snapshot["drones"][0]["battery_wh"], 2.1)
        self.assertEqual(engine.result()["resource_holds"], 0)

    def test_unavailable_drone_holds_with_trajectory_and_dynamics_enabled(self):
        engine = self.engine(
            count=2, starts=[START, OTHER], planner_sample_count=48,
            trajectory="catmull_rom", dynamics="limits")
        engine.set_drone_status(0, "grounded", reason="weather")
        engine.add_order(OTHER, (7.0, 2.17, 1.6), reward=1.0)
        snapshot = engine.step()
        for _ in range(14):
            drone = snapshot["drones"][0]
            self.assertEqual(drone["position"], list(START))
            self.assertEqual(drone["operational_status"], "grounded")
            self.assertEqual(drone["lifecycle"], "grounded")
            self.assertNotIn(0, snapshot.get("last_trajectories", {}))
            if snapshot["orders"] and \
                    snapshot["orders"][0]["status"] == "completed":
                break
            snapshot = engine.step()
        self.assertEqual(snapshot["orders"][0]["status"], "completed")
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 1)
        self.assertEqual(result["dynamics_holds"], 0)
        self.assertEqual(result["resource_holds"], 0)
        self.assertEqual(result["route_failures"], 0)
        self.assertEqual(engine.drones[0].position, START)
        grounded_events = [event for event in engine.event_log
                           if event["type"] == "drone_status_changed"
                           and event["to_status"] == "grounded"]
        self.assertEqual(len(grounded_events), 1)
        self.assertEqual(grounded_events[0]["reason"], "weather")


class SessionReplayLifecycleTests(LifecycleHelper):
    def test_session_log_roundtrip_replay_and_lifecycle_ledger(self):
        engine = self.engine()
        engine.add_order(START, DESTINATION, reward=5.0)
        engine.set_drone_status(0, "maintenance", duration_ticks=2,
                                reason="scheduled_check")
        snapshot = engine.step()
        self.assertEqual(snapshot["drones"][0]["operational_status"],
                         "maintenance")
        engine.step(return_snapshot=False)
        engine.step(return_snapshot=False)
        engine.step(return_snapshot=False)  # tick 4: order assigned
        self.assertEqual(engine._tasks[0].drone_id, 0)
        for _ in range(6):
            if engine.result()["completed_tasks"]:
                break
            engine.step(return_snapshot=False)
        engine.set_drone_status(0, "grounded", reason="weather")
        engine.step(return_snapshot=False)
        engine.set_drone_status(0, "available", reason="weather_cleared")
        engine.step(return_snapshot=False)

        log = json.loads(json.dumps(engine.session_log))
        status_inputs = [row for row in log["inputs"]
                         if row["type"] == "drone_status"]
        self.assertEqual(len(status_inputs), 3)
        self.assertEqual(
            [(row["status"], row["duration_ticks"], row["reason"])
             for row in status_inputs],
            [("maintenance", 2, "scheduled_check"),
             ("grounded", None, "weather"),
             ("available", None, "weather_cleared")])
        self.assertEqual(log["config_fingerprint"], engine.config_fingerprint)

        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone.lifecycle_ledger(), engine.lifecycle_ledger())
        self.assertEqual(clone.safety_ledger(), engine.safety_ledger())
        self.assertEqual(clone._operational_status, engine._operational_status)
        again = ContinuousUrbanSimulationEngine.from_session_log(
            json.loads(json.dumps(log)))
        self.assertEqual(again.snapshot(), clone.snapshot())
        self.assertEqual(again.event_log, clone.event_log)

        partial = ContinuousUrbanSimulationEngine.from_session_log(log, ticks=2)
        self.assertEqual(partial.tick, 2)
        drone = partial.snapshot()["drones"][0]
        self.assertEqual(drone["operational_status"], "maintenance")
        self.assertEqual(drone["operational_until_tick"], 3)
        self.assertEqual(partial.snapshot()["orders"][0]["status"], "waiting")
        self.assertEqual(
            [row["type"] for row in partial._inputs],
            ["order", "drone_status"])

        # Continue both original and replay; lifecycle expiry and dispatch
        # remain identical after the replay boundary.
        for _ in range(6):
            clone.step(return_snapshot=False)
            engine.step(return_snapshot=False)
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)

    def test_logs_without_lifecycle_inputs_replay_as_available(self):
        engine = self.engine(count=2, starts=[START, OTHER])
        engine.add_order(START, DESTINATION, reward=1.0)
        for _ in range(3):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        self.assertNotIn("drone_status",
                         [row["type"] for row in log["inputs"]])
        self.assertFalse(any(event["type"].startswith("drone_status")
                             for event in log["engine_events"]))
        replay = ContinuousUrbanSimulationEngine.from_session_log(log)
        for drone in replay.snapshot()["drones"]:
            self.assertEqual(drone["operational_status"], "available")
            self.assertTrue(drone["available"])
            self.assertIsNone(drone["operational_until_tick"])
            self.assertEqual(drone["operational_reason"], "")
            self.assertEqual(drone["operational_since_tick"], 0)
        self.assertEqual(replay.snapshot(), engine.snapshot())
        self.assertEqual(replay.lifecycle_ledger()["change_count"], 0)
        # Dropping all lifecycle metadata from a newer record also replays.
        stripped = json.loads(json.dumps(log))
        for row in stripped["inputs"]:
            row.pop("duration_ticks", None)
        self.assertEqual(
            ContinuousUrbanSimulationEngine.from_session_log(
                stripped).snapshot()["drones"][0]["operational_status"],
            "available")


class ServiceLifecycleTests(LifecycleHelper):
    def setUp(self):
        self.servers = []
        self.base = None
        self.server = None

    def tearDown(self):
        for server, thread in self.servers:
            server.shutdown()
            server.server_close()
            thread.join(2)
            self.assertFalse(server.clock_thread.is_alive())
        self.servers.clear()

    def start_server(self, **options):
        options.setdefault("mode", "3d")
        map_mode = options.setdefault("map_mode", "continuous")
        options.setdefault("urban_scene", UrbanScene(10, 6))
        options.setdefault("clock_hz", 30)
        if map_mode == "continuous":
            options.setdefault("starts", [START])
            options.setdefault("max_altitude_m", 5)
            options.setdefault("planner_sample_count", 32)
        config = SimulationConfig(drone_count=1, queue_limit=8, solver="python")
        server = create_server(config, **options)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.servers.append((server, thread))
        self.server = server
        self.base = f"http://127.0.0.1:{server.server_port}"
        return server

    def request(self, path, body=None):
        request = Request(
            self.base + path,
            data=None if body is None else json.dumps(body).encode(),
            headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=10) as response:
            return json.loads(response.read())

    def assert_http_error(self, path, body, status):
        with self.assertRaises(HTTPError) as error:
            self.request(path, body)
        self.assertEqual(error.exception.code, status)
        return json.loads(error.exception.read())

    def test_status_endpoint_queues_reports_errors_and_replays(self):
        self.start_server()
        read = self.request("/api/drones/0/status")
        self.assertEqual(read["tick"], 0)
        self.assertEqual(read["drone"]["operational_status"], "available")
        self.assertTrue(read["drone"]["available"])
        self.assertIsNone(read["drone"]["operational_until_tick"])

        queued = self.request("/api/drones/0/status", {
            "status": "maintenance", "duration_ticks": 2,
            "reason": "planned_inspection"})
        self.assertEqual(queued["status"], "status_change_queued")
        self.assertEqual(queued["drone_id"], 0)
        self.assertEqual(queued["operational_status"], "maintenance")
        self.assertEqual(queued["requested_status"], "maintenance")
        self.assertEqual(queued["duration_ticks"], 2)
        self.assertEqual(queued["reason"], "planned_inspection")
        self.assertEqual(queued["effective_tick"], 0)
        self.assertEqual(queued["tick_received"], 0)

        self.request("/api/orders", {
            "origin": list(START), "destination": list(DESTINATION),
            "reward": 3.0})
        session = self.request("/api/session")
        rows = session["inputs"]
        self.assertEqual([row["type"] for row in rows],
                         ["drone_status", "order"])
        self.assertEqual(rows[0]["drone_id"], 0)
        self.assertEqual(rows[0]["status"], "maintenance")
        self.assertEqual(rows[0]["duration_ticks"], 2)
        self.assertEqual(rows[0]["reason"], "planned_inspection")

        # Queued, not yet applied.
        state = self.request("/api/state")
        drone = state["drones"][0]
        self.assertEqual(drone["operational_status"], "available")
        # The lifecycle key appears as soon as a lifecycle command is queued;
        # the queued command itself is not applied before the next step.
        self.assertEqual(drone["lifecycle"], "idle")

        state = self.request("/api/control", {"action": "step"})["state"]
        drone = state["drones"][0]
        self.assertEqual(state["tick"], 1)
        self.assertEqual(drone["operational_status"], "maintenance")
        self.assertFalse(drone["available"])
        self.assertEqual(drone["lifecycle"], "maintenance")
        self.assertEqual(drone["operational_until_tick"], 3)
        self.assertEqual(drone["operational_since_tick"], 1)
        self.assertEqual(drone["operational_reason"], "planned_inspection")
        self.assertEqual(state["orders"][0]["status"], "waiting")
        self.assertEqual(state["unavailable_drones"], [0])

        read = self.request("/api/drones/0/status")
        self.assertEqual(read["drone"]["operational_status"], "maintenance")
        self.assertEqual(read["drone"]["lifecycle"], "maintenance")

        # Engine-level validation errors are HTTP 400 invalid_input.
        for path, body in (
                ("/api/drones/9/status", {"status": "faulted"}),
                ("/api/drones/0/status", {"status": "broken"}),
                ("/api/drones/0/status", {"status": "maintenance",
                                           "duration_ticks": 0}),
                ("/api/drones/0/status", {"status": "faulted",
                                           "duration_ticks": 2}),
                ("/api/drones/0/status", {"status": "maintenance",
                                           "reason": "x" * 257}),
                ("/api/drones/0/status", {})):
            with self.subTest(path=path, body=body):
                error = self.assert_http_error(path, body, 400)
                self.assertEqual(error["code"], "invalid_input")
        self.assertEqual(self.request("/api/state")["tick"], 1)
        self.assert_http_error("/api/drones/99/status", None, 400)

        for _ in range(4):
            state = self.request("/api/control",
                                 {"action": "step"})["state"]
            if state["orders"][0]["drone_id"] == 0:
                break
        self.assertEqual(state["orders"][0]["drone_id"], 0)
        self.assertEqual(state["orders"][0]["status"], "delivering")
        self.assertEqual(state["drones"][0]["operational_status"], "available")
        inputs_before = len(self.request("/api/session")["inputs"])
        error = self.assert_http_error(
            "/api/drones/0/status", {"status": "maintenance"}, 400)
        self.assertIn("active task", error["error"])
        self.assertEqual(len(self.request("/api/session")["inputs"]),
                         inputs_before)

        ledger = self.request("/api/ledger")
        self.assertEqual(ledger["lifecycle_ledger"]["change_count"], 2)
        self.assertEqual(
            ledger["lifecycle_ledger"]["counts"]["maintenance_starts"], 1)
        self.assertEqual(
            ledger["lifecycle_ledger"]["counts"]["maintenance_finishes"], 1)
        self.assertEqual(ledger["safety_ledger"]["counts"]["status_changes"], 2)

        session = self.request("/api/session")
        clone = ContinuousUrbanSimulationEngine.from_session_log(session)
        self.assertEqual(clone.snapshot(), self.server.engine.snapshot())
        self.assertEqual(clone.event_log, self.server.engine.event_log)
        clone.step(return_snapshot=False)
        self.server.engine.step(return_snapshot=False)
        self.assertEqual(clone.snapshot(), self.server.engine.snapshot())

    def test_status_endpoint_rejects_non_continuous_modes(self):
        self.start_server(map_mode="voxel", starts=[(0, 0, 0)],
                          max_altitude_m=5)
        error = self.assert_http_error(
            "/api/drones/0/status", {"status": "maintenance"}, 400)
        self.assertIn("continuous", error["error"])
        self.assert_http_error("/api/drones/0/status", None, 400)
        state = self.request("/api/state")
        self.assertEqual(state["map_mode"], "voxel")
        self.assertNotIn("operational_status", state["drones"][0])


if __name__ == "__main__":
    unittest.main()
