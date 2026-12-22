"""Fast checks for continuous dynamic world-coordinate AABB obstacles (SAF-01)."""
import json
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim.collision import ContinuousSceneMap
from drone_swarm_sim.continuous_planner import ContinuousPathPlanner
from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene


START = (0.5, 0.5, 1.0)
GOAL = (7.5, 0.5, 1.0)
# A box in front of the straight START -> GOAL route (clearance-expanded by
# radius_m=0.15), leaving room to detour in y/z.
WALL = {"id": "wall", "min": [3.5, 0.0, 0.5], "max": [4.5, 1.0, 1.5]}
# A box enclosing GOAL (inside the 8x4x4 scene).
GOAL_BOX = {"id": "goal-box", "min": [7.0, 0.0, 0.5], "max": [8.0, 1.0, 1.5]}


def make_engine(*, starts=(START,), width=8, height=4, max_altitude_m=4.0,
                sample_count=96, **options):
    config = SimulationConfig(
        drone_count=len(starts), arrival_rate=0,
        queue_limit=options.pop("queue_limit", 4),
        max_wait=options.pop("max_wait", None))
    return ContinuousUrbanSimulationEngine(
        UrbanScene(width, height), config, starts=list(starts),
        max_altitude_m=max_altitude_m, radius_m=0.15,
        planner_sample_count=sample_count, **options)


class ContinuousObstacleCollisionPlannerTests(unittest.TestCase):
    def test_scene_map_dynamic_aabbs_use_clearance_and_can_be_cleared(self):
        scene = UrbanScene(8, 4)
        scene_map = ContinuousSceneMap(scene, 4.0, clearance_m=0.2)
        box = {"id": "o1", "min": [2.0, 1.0, 1.0], "max": [3.0, 2.0, 2.0]}
        self.assertTrue(scene_map.is_point_free((1.7, 1.5, 1.5)))
        scene_map.set_dynamic_obstacles([box])
        self.assertEqual(scene_map.dynamic_obstacles[0]["id"], "o1")
        self.assertEqual(scene_map.dynamic_obstacles[0]["min"], (2.0, 1.0, 1.0))
        self.assertFalse(scene_map.is_point_free((2.5, 1.5, 1.5)))
        # 0.2 m outside the box face counts as occupied (building semantics).
        self.assertFalse(scene_map.is_point_free((1.9, 1.5, 1.5)))
        self.assertTrue(scene_map.is_point_free((1.7, 1.5, 1.5)))
        self.assertFalse(scene_map.is_segment_free(
            (1.0, 1.5, 1.5), (4.0, 1.5, 1.5)))
        self.assertFalse(scene_map.is_polyline_free(
            [(1.0, 1.5, 1.5), (4.0, 1.5, 1.5)]))
        self.assertTrue(scene_map.is_segment_free(
            (1.0, 0.5, 1.5), (4.0, 0.5, 1.5)))
        scene_map.set_dynamic_obstacles([])
        self.assertTrue(scene_map.is_point_free((2.5, 1.5, 1.5)))
        self.assertTrue(scene_map.is_segment_free(
            (1.0, 1.5, 1.5), (4.0, 1.5, 1.5)))

    def test_dynamic_aabb_validation_is_atomic(self):
        scene_map = ContinuousSceneMap(UrbanScene(8, 4), 4.0)
        keep = {"id": "keep", "min": [1.0, 1.0, 1.0],
                "max": [2.0, 2.0, 2.0]}
        scene_map.set_dynamic_obstacles([keep])
        invalid = [
            "not-a-box",
            5,
            [{"id": "x", "min": [1.0, 1.0], "max": [2.0, 2.0, 2.0]}],
            [{"id": "x", "min": [1.0, 1.0, 0.0, 0.0],
              "max": [2.0, 2.0, 2.0]}],
            [{"id": "x", "min": [float("nan"), 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "x", "min": [1.0, 0.0, float("inf")],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "x", "min": [True, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "x", "min": [1.0, 0.0, 0.0],
              "max": [1.0, 1.0, 1.0]}],
            [{"id": "x", "min": [2.0, 0.0, 0.0],
              "max": [1.0, 1.0, 1.0]}],
            [{"id": "x", "min": [-0.1, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "x", "min": [1.0, 0.0, 0.0],
              "max": [9.0, 1.0, 1.0]}],
            [{"id": "x", "min": [1.0, 0.0, 0.0],
              "max": [2.0, 1.0, 4.5]}],
            [{"id": "", "min": [1.0, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": 7, "min": [1.0, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "x", "min": [1.0, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]},
             {"id": "x", "min": [3.0, 0.0, 0.0],
              "max": [4.0, 1.0, 1.0]}],
            [{"min": [1.0, 0.0, 0.0], "max": [2.0, 1.0, 1.0]},
             {"id": "x", "min": [3.0, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
        ]
        for obstacles in invalid:
            with self.subTest(obstacles=obstacles):
                with self.assertRaises(ValueError):
                    scene_map.set_dynamic_obstacles(obstacles)
                # A failed replacement must leave the previous set untouched.
                self.assertEqual(scene_map.dynamic_obstacles[0]["id"], "keep")
        self.assertTrue(scene_map.is_point_free((3.0, 1.5, 1.5)))

    def test_planner_detours_and_removal_restores_route_and_roadmap(self):
        planner = ContinuousPathPlanner(
            UrbanScene(8, 4), max_altitude_m=4.0, clearance_m=0.15,
            sample_count=128)
        original_nodes = planner.node_count
        original_edges = planner.edge_count
        self.assertEqual(planner.plan(START, GOAL), [START, GOAL])

        self.assertTrue(planner.set_dynamic_obstacles([dict(WALL)]))
        self.assertEqual(planner.obstacle_revision, 1)
        self.assertEqual(planner.dynamic_obstacles[0]["id"], "wall")
        path = planner.plan(START, GOAL)
        self.assertIsNotNone(path)
        self.assertNotEqual(path, [START, GOAL])
        self.assertEqual(path[0], START)
        self.assertEqual(path[-1], GOAL)
        # Validate against an independently constructed map with the same box.
        observer = ContinuousSceneMap(
            UrbanScene(8, 4), 4.0, clearance_m=0.15)
        observer.set_dynamic_obstacles([dict(WALL)])
        self.assertTrue(observer.is_polyline_free(path))
        self.assertFalse(observer.is_segment_free(START, GOAL))

        # An equal active set is a deterministic no-op.
        self.assertFalse(planner.set_dynamic_obstacles([dict(WALL)]))
        self.assertEqual(planner.obstacle_revision, 1)
        # Invalid replacement leaves both obstacle set and roadmap untouched.
        with self.assertRaises(ValueError):
            planner.set_dynamic_obstacles(
                [{"id": "bad", "min": [1.0, 1.0, 1.0],
                  "max": [1.0, 2.0, 2.0]}])
        self.assertEqual(planner.dynamic_obstacles[0]["id"], "wall")
        still_safe = planner.plan(START, GOAL)
        self.assertTrue(observer.is_polyline_free(still_safe))

        self.assertTrue(planner.set_dynamic_obstacles([]))
        self.assertEqual(planner.obstacle_revision, 2)
        self.assertEqual(planner.node_count, original_nodes)
        self.assertEqual(planner.edge_count, original_edges)
        self.assertEqual(planner.plan(START, GOAL), [START, GOAL])
        self.assertEqual(planner.dynamic_obstacles, ())

        # The constructor accepts an initial obstacle list as well.
        blocked = ContinuousPathPlanner(
            UrbanScene(8, 4), max_altitude_m=4.0, clearance_m=0.15,
            sample_count=128, obstacles=[dict(WALL)])
        self.assertEqual(blocked.dynamic_obstacles[0]["id"], "wall")
        self.assertNotEqual(blocked.plan(START, GOAL), [START, GOAL])


class ContinuousObstacleEngineTests(unittest.TestCase):
    def test_add_remove_validation_and_request_queue_semantics(self):
        engine = make_engine()
        invalid_additions = [
            [{"min": [1.0, 0.0, 0.0], "max": [2.0, 1.0, 1.0]}],
            [{"id": "", "min": [1.0, 0.0, 0.0], "max": [2.0, 1.0, 1.0]}],
            [{"id": 3, "min": [1.0, 0.0, 0.0], "max": [2.0, 1.0, 1.0]}],
            [{"id": "o1", "min": [1.0, 0.0], "max": [2.0, 1.0, 1.0]}],
            [{"id": "o1", "min": [1.0, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0, 2.0]}],
            [{"id": "o1", "min": [float("nan"), 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "o1", "min": [1.0, 0.0, float("inf")],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "o1", "min": [True, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "o1", "min": [1.0, 0.0, 0.0],
              "max": [1.0, 1.0, 1.0]}],
            [{"id": "o1", "min": [2.0, 0.0, 0.0],
              "max": [1.0, 1.0, 1.0]}],
            [{"id": "o1", "min": [-0.1, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]}],
            [{"id": "o1", "min": [7.5, 0.0, 0.0],
              "max": [8.5, 1.0, 1.0]}],
            [{"id": "o1", "min": [1.0, 0.0, 3.5],
              "max": [2.0, 1.0, 4.5]}],
            [{"id": "o1", "min": [1.0, 0.0, 0.0],
              "max": [2.0, 1.0, 1.0]},
             {"id": "o1", "min": [3.0, 0.0, 0.0],
              "max": [4.0, 1.0, 1.0]}],
            # The clearance-expanded box must not touch the current drone.
            [{"id": "near", "min": [0.0, 0.0, 0.0],
              "max": [0.4, 0.4, 1.0]}],
            [{"id": "hit", "min": [0.0, 0.0, 0.0],
              "max": [1.0, 1.0, 2.0]}],
        ]
        for additions in invalid_additions:
            with self.subTest(add=additions):
                with self.assertRaises(ValueError):
                    engine.update_obstacles(add=additions)
                self.assertEqual(engine.session_log["inputs"], [])
        for add, remove in (
                (5, []),
                ("bad", []),
                (None, []),
                ({"id": "o1", "min": [1.0, 0.0, 0.0],
                  "max": [2.0, 1.0, 1.0]}, [])):
            with self.subTest(add=add, remove=remove):
                with self.assertRaises(ValueError):
                    engine.update_obstacles(add=add, remove=remove)
                self.assertEqual(engine.session_log["inputs"], [])
        for removals in ([1], [{"bogus": "x"}], [None], "bad", 5):
            with self.subTest(remove=removals):
                with self.assertRaises(ValueError):
                    engine.update_obstacles(remove=removals)
                self.assertEqual(engine.session_log["inputs"], [])

        # Valid immediate updates are queued, not applied until the next step.
        self.assertEqual(engine.update_obstacles(add=[dict(WALL)]), 0)
        self.assertEqual(engine.tick, 0)
        self.assertEqual(engine.snapshot()["obstacles"], [])
        self.assertEqual(engine.session_log["inputs"][0]["type"], "obstacles")
        self.assertEqual(engine.session_log["inputs"][0]["add"][0]["id"], "wall")
        snapshot = engine.step()
        self.assertEqual(snapshot["obstacles"], [
            {"id": "wall", "min": [3.5, 0.0, 0.5],
             "max": [4.5, 1.0, 1.5]}])
        self.assertEqual(snapshot["scheduled_obstacles"], [])
        self.assertEqual(snapshot["stats"]["obstacles_added"], 1)
        self.assertEqual(snapshot["stats"]["obstacle_events"], 1)
        updated = [row for row in engine.event_log
                   if row["type"] == "obstacles_updated"]
        self.assertEqual(len(updated), 1)
        self.assertEqual(updated[0]["add_ids"], ["wall"])
        self.assertEqual(updated[0]["source"], "immediate")
        self.assertEqual(updated[0]["effective_tick"], 0)

        # A queued removal is also not applied until the following step.
        engine.update_obstacles(remove=["wall"])
        self.assertEqual(engine.snapshot()["obstacles"][0]["id"], "wall")
        snapshot = engine.step()
        self.assertEqual(snapshot["obstacles"], [])
        self.assertEqual(snapshot["stats"]["obstacles_removed"], 1)
        self.assertEqual(snapshot["stats"]["obstacle_events"], 2)
        self.assertEqual(
            [row["type"] for row in engine.event_log
             if row["type"] == "route_invalidated"],
            ["route_invalidated"])

        # Removing an unknown id is a queued no-op without an update event.
        engine.update_obstacles(remove=["missing"])
        engine.step()
        self.assertEqual(
            len([row for row in engine.event_log
                 if row["type"] == "obstacles_updated"]), 2)

        # Duplicate active id at application time rejects the whole update.
        engine.update_obstacles(add=[dict(WALL)])
        engine.update_obstacles(add=[{
            "id": "wall", "min": [2.0, 0.0, 2.0],
            "max": [2.5, 0.5, 2.5]}])
        snapshot = engine.step()
        self.assertEqual(snapshot["obstacles"], [
            {"id": "wall", "min": [3.5, 0.0, 0.5],
             "max": [4.5, 1.0, 1.5]}])
        rejected = [row for row in engine.event_log
                    if row["type"] == "obstacles_rejected"]
        self.assertEqual(len(rejected), 1)
        self.assertEqual(rejected[0]["reason"], "duplicate_id")
        self.assertEqual(rejected[0]["obstacle_ids"], ["wall"])
        self.assertEqual(rejected[0]["source"], "immediate")
        self.assertEqual(snapshot["stats"]["obstacle_rejections"], 1)
        self.assertEqual(snapshot["stats"]["obstacles_added"], 2)

        # Listing the same id in add and remove replaces its box atomically
        # (remove first, then add); the previous box is not left active.
        replacement = {"id": "wall", "min": [1.0, 2.5, 2.5],
                       "max": [2.0, 3.5, 3.5]}
        engine.update_obstacles(add=[replacement], remove=["wall"])
        snapshot = engine.step()
        self.assertEqual(snapshot["obstacles"], [
            {"id": "wall", "min": [1.0, 2.5, 2.5],
             "max": [2.0, 3.5, 3.5]}])
        self.assertEqual(snapshot["stats"]["obstacles_added"], 3)
        self.assertEqual(snapshot["stats"]["obstacles_removed"], 2)
        self.assertEqual(snapshot["stats"]["obstacle_events"], 4)
        self.assertEqual(
            len([row for row in engine.event_log
                 if row["type"] == "obstacles_rejected"]), 1)

    def test_obstacle_in_path_is_avoided_and_every_move_stays_safe(self):
        engine = make_engine(sample_count=128)
        engine.add_order(START, GOAL, reward=5.0)
        engine.update_obstacles(add=[dict(WALL)])
        observer = ContinuousSceneMap(
            UrbanScene(8, 4), 4.0, clearance_m=0.15)
        previous = START
        for _ in range(12):
            snapshot = engine.step()
            position = tuple(snapshot["drones"][0]["position"])
            observer.set_dynamic_obstacles([dict(WALL)])
            self.assertTrue(observer.is_point_free(position))
            self.assertTrue(observer.is_segment_free(previous, position))
            previous = position
            if engine._tasks[0].status == "completed":
                break
        self.assertEqual(engine._tasks[0].status, "completed")
        trail = engine.drones[0].trail
        # The committed route is not the straight line: it detours around WALL.
        self.assertTrue(any(abs(point[1] - 0.5) > 1e-6
                            or abs(point[2] - 1.0) > 1e-6
                            for point in trail[1:-1]))
        self.assertFalse(any(row["type"] == "obstacles_rejected"
                             for row in engine.event_log))
        result = engine.result()
        for key in ("collisions", "safety_holds", "continuous_occupancy_holds",
                    "route_failures"):
            self.assertEqual(result[key], 0, key)

    def test_removal_restores_reachability_cache_and_completes_order(self):
        engine = make_engine(sample_count=96)
        engine.add_order(START, GOAL)
        engine.update_obstacles(add=[dict(GOAL_BOX)])
        snapshot = engine.step()
        self.assertEqual(snapshot["obstacles"][0]["id"], "goal-box")
        self.assertIsNone(engine.drones[0].task_id)
        self.assertEqual(engine._tasks[0].status, "waiting")
        self.assertFalse(engine._reachable(START, GOAL))
        self.assertEqual(engine.drones[0].position, START)

        engine.update_obstacles(remove=["goal-box"])
        snapshot = engine.step()
        self.assertEqual(snapshot["obstacles"], [])
        self.assertTrue(engine._reachable(START, GOAL))
        self.assertIsNotNone(engine.drones[0].task_id)
        for _ in range(12):
            if engine._tasks[0].status == "completed":
                break
            engine.step()
        self.assertEqual(engine._tasks[0].status, "completed")
        self.assertEqual(engine.result()["completed_tasks"], 1)

    def test_waiting_order_expires_when_endpoint_stays_blocked(self):
        engine = make_engine(max_wait=2, sample_count=32)
        engine.add_order(START, GOAL)
        engine.update_obstacles(add=[dict(GOAL_BOX)])
        engine.step()
        self.assertEqual(engine._tasks[0].status, "waiting")
        for _ in range(3):
            engine.step()
        self.assertEqual(engine._tasks[0].status, "expired")
        self.assertTrue(any(row["type"] == "order_expired"
                            for row in engine.event_log))
        self.assertEqual(engine.drones[0].position, START)
        self.assertEqual(engine.result()["expired_tasks"], 1)

    def test_assigned_drone_holds_at_blocked_destination_and_resumes(self):
        engine = make_engine(sample_count=96)
        engine.add_order(START, GOAL)
        engine.step()
        self.assertEqual(engine._tasks[0].status, "delivering")
        held = engine.drones[0].position
        engine.update_obstacles(add=[dict(GOAL_BOX)])
        snapshot = engine.step()
        self.assertEqual(tuple(snapshot["drones"][0]["position"]), held)
        self.assertEqual(snapshot["drones"][0]["blocked_reason"],
                         "goal_occupied")
        self.assertEqual(snapshot["drones"][0]["blocked_ticks"], 1)
        self.assertEqual(snapshot["orders"][0]["status"], "delivering")
        self.assertEqual(engine.result()["completed_tasks"], 0)
        self.assertEqual(engine.result()["route_failures"], 1)
        self.assertTrue(any(row["type"] == "route_blocked"
                            for row in engine.event_log))

        engine.update_obstacles(remove=["goal-box"])
        for _ in range(10):
            snapshot = engine.step()
            if snapshot["orders"][0]["status"] == "completed":
                break
        self.assertEqual(snapshot["orders"][0]["status"], "completed")
        self.assertEqual(engine.result()["completed_tasks"], 1)
        self.assertIsNone(snapshot["drones"][0]["blocked_reason"])
        self.assertEqual(engine.drones[0].position, GOAL)

    def test_scheduled_future_add_and_remove_semantics(self):
        engine = make_engine(sample_count=96)
        engine.add_order(START, GOAL, reward=5.0)
        events = [
            {"effective_tick": 1, "add": [dict(WALL)]},
            {"effective_tick": 6, "remove": ["wall"]},
        ]
        self.assertEqual(engine.schedule_obstacles(events), 0)
        self.assertEqual(engine.session_log["inputs"][-1]["type"],
                         "obstacle_schedule")
        self.assertEqual(engine.snapshot()["scheduled_obstacles"], [])
        snapshot = engine.step()  # tick 1: the schedule input is queued
        self.assertEqual(engine.tick, 1)
        self.assertEqual(snapshot["obstacles"], [])
        self.assertEqual(snapshot["scheduled_obstacles"], [
            {"effective_tick": 1,
             "add": [{"id": "wall", "min": [3.5, 0.0, 0.5],
                      "max": [4.5, 1.0, 1.5]}],
             "remove": []},
            {"effective_tick": 6, "add": [], "remove": ["wall"]},
        ])
        snapshot = engine.step()  # tick 2: event due at tick 1 is now active
        self.assertEqual(engine.tick, 2)
        self.assertEqual(snapshot["obstacles"][0]["id"], "wall")
        self.assertEqual([row["effective_tick"]
                          for row in snapshot["scheduled_obstacles"]], [6])
        while engine.tick < 7:
            snapshot = engine.step()
        self.assertEqual(snapshot["obstacles"], [])
        self.assertEqual(snapshot["scheduled_obstacles"], [])
        self.assertEqual(engine._tasks[0].status, "completed")
        updated = [row for row in engine.event_log
                   if row["type"] == "obstacles_updated"]
        self.assertEqual([row["effective_tick"] for row in updated], [1, 6])
        self.assertEqual([row["source"] for row in updated],
                         ["scheduled", "scheduled"])
        self.assertEqual(updated[0]["add_ids"], ["wall"])
        self.assertEqual(updated[1]["remove_ids"], ["wall"])
        scheduled = [row for row in engine.event_log
                     if row["type"] == "obstacles_scheduled"]
        self.assertEqual(len(scheduled), 1)
        self.assertEqual(scheduled[0]["effective_ticks"], [1, 6])
        self.assertFalse(any(row["type"] == "obstacles_rejected"
                             for row in engine.event_log))
        stats = engine.result()
        self.assertEqual(stats["obstacles_added"], 1)
        self.assertEqual(stats["obstacles_removed"], 1)
        self.assertEqual(stats["obstacle_events"], 2)
        self.assertEqual(stats["obstacle_rejections"], 0)

    def test_scheduled_addition_overlapping_drone_is_rejected(self):
        engine = make_engine(sample_count=32)
        occupying = {"id": "drone-box", "min": [0.0, 0.0, 0.0],
                     "max": [1.0, 1.0, 2.0]}
        engine.schedule_obstacles([
            {"effective_tick": 1, "add": [occupying]},
            {"effective_tick": 3, "remove": ["drone-box"]},
        ])
        snapshot = engine.step()  # tick 1: schedule input queued
        self.assertEqual([row["effective_tick"]
                          for row in snapshot["scheduled_obstacles"]], [1, 3])
        self.assertEqual(snapshot["obstacles"], [])
        snapshot = engine.step()  # tick 2: due at 1, overlaps drone -> rejected
        self.assertEqual(engine.tick, 2)
        self.assertEqual(engine.drones[0].position, START)
        self.assertEqual(snapshot["obstacles"], [])
        # The rejected add is skipped; only its own event is gone.  The later
        # removal remains scheduled and is applied as an unknown-id no-op.
        self.assertEqual([row["effective_tick"]
                          for row in snapshot["scheduled_obstacles"]], [3])
        for _ in range(3):
            snapshot = engine.step()
        self.assertEqual(snapshot["obstacles"], [])
        self.assertEqual(snapshot["scheduled_obstacles"], [])
        rejected = [row for row in engine.event_log
                    if row["type"] == "obstacles_rejected"]
        self.assertEqual(len(rejected), 1)
        self.assertEqual(rejected[0]["reason"], "occupied_by_drone")
        self.assertEqual(rejected[0]["obstacle_ids"], ["drone-box"])
        self.assertEqual(rejected[0]["effective_tick"], 1)
        self.assertEqual(rejected[0]["source"], "scheduled")
        self.assertEqual(rejected[0]["drone_ids"], [0])
        self.assertFalse(any(row["type"] == "obstacles_updated" and "drone-box"
                             in (row["add_ids"] + row["remove_ids"])
                             for row in engine.event_log))
        stats = engine.result()
        self.assertEqual(stats["obstacle_rejections"], 1)
        self.assertEqual(stats["obstacles_added"], 0)
        self.assertEqual(stats["obstacles_removed"], 0)
        self.assertEqual(stats["obstacle_events"], 0)

    def test_schedule_validation_is_atomic_and_requires_future_ticks(self):
        engine = make_engine(sample_count=32)
        invalid = [
            [],
            "not-a-list",
            5,
            {"effective_tick": 1},
            [{}],
            [{"effective_tick": 0}],
            [{"effective_tick": -1, "add": [dict(WALL)]}],
            [{"effective_tick": True, "add": [dict(WALL)]}],
            [{"effective_tick": 1.0, "add": [dict(WALL)]}],
            [{"effective_tick": 1, "add": [{"id": "x",
                                              "min": [1.0, 0.0, 0.0],
                                              "max": [2.0, 1.0, 1.0]},
                                             {"id": "x",
                                              "min": [3.0, 0.0, 0.0],
                                              "max": [4.0, 1.0, 1.0]}]}],
            [{"effective_tick": 1, "add": [{"id": "x",
                                              "min": [9.0, 0.0, 0.0],
                                              "max": [10.0, 1.0, 1.0]}]}],
            [{"effective_tick": 1, "remove": [1]}],
            [{"effective_tick": 1, "add": [[1, 0, 0]]}],
            [{"effective_tick": 1, "add": "bad"}],
            [{"effective_tick": 1, "remove": 5}],
        ]
        for events in invalid:
            with self.subTest(events=events):
                with self.assertRaises(ValueError):
                    engine.schedule_obstacles(events)
        self.assertEqual(engine.session_log["inputs"], [])
        engine.step()
        with self.assertRaises(ValueError):
            engine.schedule_obstacles(
                [{"effective_tick": engine.tick, "add": [dict(WALL)]}])
        self.assertEqual(engine.session_log["inputs"], [])
        # Scheduling does not reject solely because a future box covers a drone
        # now; that check happens when the event becomes due.
        engine.schedule_obstacles(
            [{"effective_tick": engine.tick + 2, "add": [{
                "id": "later", "min": [0.0, 0.0, 0.0],
                "max": [1.0, 1.0, 2.0]}]}])
        self.assertEqual(engine.session_log["inputs"][-1]["type"],
                         "obstacle_schedule")

    def test_session_log_replay_reconstructs_obstacles_and_schedule(self):
        engine = make_engine(sample_count=96)
        engine.add_order(START, GOAL, reward=5.0)
        engine.update_obstacles(add=[dict(WALL)])
        engine.schedule_obstacles([
            {"effective_tick": 7, "remove": ["wall"]},
            {"effective_tick": 8, "add": [dict(GOAL_BOX)]},
        ])
        for _ in range(3):
            engine.step()
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["obstacles"][0]["id"], "wall")
        self.assertEqual([row["effective_tick"]
                          for row in log["scheduled_obstacles"]], [7, 8])
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone._obstacles, engine._obstacles)
        self.assertEqual(clone._obstacle_schedule, engine._obstacle_schedule)
        self.assertEqual(clone.planner.obstacle_revision,
                         engine.planner.obstacle_revision)
        for _ in range(8):
            engine.step()
            clone.step()
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(engine._tasks[0].status, "completed")
        self.assertIn("obstacles", engine.snapshot())

    def test_old_log_without_obstacles_replays_with_empty_obstacle_state(self):
        engine = make_engine(sample_count=32)
        engine.add_order(START, GOAL)
        engine.step()
        log = json.loads(json.dumps(engine.session_log))
        # Simulate a pre-SAF-01 log: no obstacle state fields and no obstacle
        # inputs/events (the replay only relies on inputs).
        log.pop("obstacles", None)
        log.pop("scheduled_obstacles", None)
        self.assertFalse(any(row["type"].startswith("obstacle")
                             for row in log["inputs"]))
        self.assertFalse(any(row["type"].startswith("obstacle")
                             for row in log["engine_events"]))
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.snapshot()["obstacles"], [])
        self.assertEqual(clone.snapshot()["scheduled_obstacles"], [])
        result = clone.result()
        for key in ("obstacles_added", "obstacles_removed",
                    "obstacle_events", "obstacle_rejections"):
            self.assertEqual(result[key], 0, key)
        self.assertEqual(clone.planner.dynamic_obstacles, ())
        self.assertEqual(clone.snapshot(include_trails=True),
                         engine.snapshot(include_trails=True))
        self.assertEqual(clone.event_log, engine.event_log)


class ContinuousObstacleServiceTests(unittest.TestCase):
    def setUp(self):
        self.servers = []
        self.server = None
        self.base = None

    def tearDown(self):
        for server, thread in self.servers:
            server.shutdown()
            server.server_close()
            thread.join(2)
            self.assertFalse(server.clock_thread.is_alive())
        self.servers.clear()

    def start_server(self, *, map_mode="continuous", **options):
        options.setdefault("mode", "3d")
        options.setdefault("map_mode", map_mode)
        options.setdefault("clock_hz", 30)
        if map_mode == "continuous":
            options.setdefault("urban_scene", UrbanScene(8, 4))
            options.setdefault("starts", [START])
            options.setdefault("max_altitude_m", 4)
            options.setdefault("planner_sample_count", 32)
        else:
            options.setdefault("urban_scene", UrbanScene(7, 6))
            options.setdefault("starts", [(0, 0, 0)])
            options.setdefault("max_altitude_m", 5)
        config = SimulationConfig(drone_count=1, arrival_rate=0,
                                  queue_limit=4, solver="python")
        server = create_server(config, **options)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.servers.append((server, thread))
        self.server = server
        self.base = f"http://127.0.0.1:{server.server_port}"
        return server, self.base

    def request(self, path, body=None):
        request = Request(
            self.base + path,
            data=None if body is None else json.dumps(body).encode(),
            headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=10) as response:
            return json.loads(response.read())

    def step(self):
        return self.request("/api/control", {"action": "step"})["state"]

    def test_continuous_immediate_obstacle_add_remove(self):
        self.start_server()
        state = self.request("/api/state")
        self.assertEqual(state["obstacles"], [])
        self.assertEqual(state["scheduled_obstacles"], [])
        self.assertNotIn("grid", state)

        queued = self.request("/api/obstacles", {"add": [dict(WALL)]})
        self.assertEqual(queued["status"], "obstacles_queued")
        self.assertEqual(queued["tick_received"], 0)
        self.assertEqual(queued["effective_tick"], 0)
        self.assertEqual(self.request("/api/state")["obstacles"], [])

        state = self.step()
        self.assertEqual(state["obstacles"], [
            {"id": "wall", "min": [3.5, 0.0, 0.5],
             "max": [4.5, 1.0, 1.5]}])
        self.assertEqual(state["scheduled_obstacles"], [])
        events = self.request("/api/events?after=0")["events"]
        self.assertTrue(any(event["type"] == "obstacles_updated"
                            and event.get("add_ids") == ["wall"]
                            for event in events))

        queued = self.request("/api/obstacles", {"remove": ["wall"]})
        self.assertEqual(queued["status"], "obstacles_queued")
        self.assertEqual(len(self.request("/api/state")["obstacles"]), 1)
        state = self.step()
        self.assertEqual(state["obstacles"], [])
        session = self.request("/api/session")
        self.assertEqual([row["type"] for row in session["inputs"]],
                         ["obstacles", "obstacles"])

    def test_continuous_effective_tick_obstacle_schedule_add_and_remove(self):
        self.start_server()
        queued = self.request("/api/obstacles", {
            "add": [dict(WALL)], "effective_tick": 2})
        self.assertEqual(queued["status"], "obstacle_schedule_queued")
        self.assertEqual(queued["effective_tick"], 2)
        self.assertEqual(queued["tick_received"], 0)
        state = self.request("/api/state")
        self.assertEqual(state["tick"], 0)
        self.assertEqual(state["scheduled_obstacles"], [])
        state = self.step()
        self.assertEqual(state["tick"], 1)
        self.assertEqual(state["obstacles"], [])
        self.assertEqual(state["scheduled_obstacles"], [
            {"effective_tick": 2,
             "add": [{"id": "wall", "min": [3.5, 0.0, 0.5],
                      "max": [4.5, 1.0, 1.5]}],
             "remove": []}])
        state = self.step()
        self.assertEqual(state["tick"], 2)
        self.assertEqual(state["obstacles"], [])
        state = self.step()
        self.assertEqual(state["tick"], 3)
        self.assertEqual(state["obstacles"][0]["id"], "wall")
        self.assertEqual(state["scheduled_obstacles"], [])

        queued = self.request("/api/obstacles", {
            "remove": ["wall"], "effective_tick": 5})
        self.assertEqual(queued["status"], "obstacle_schedule_queued")
        for _ in range(4):
            state = self.step()
        # Removal due at tick 5 is applied at the start of the step from 5 to 6.
        self.assertGreaterEqual(state["tick"], 5)
        while state["tick"] < 6:
            state = self.step()
        self.assertEqual(state["obstacles"], [])
        self.assertEqual(state["scheduled_obstacles"], [])
        events = self.request("/api/events?after=0")["events"]
        self.assertTrue(any(event["type"] == "obstacles_scheduled"
                            for event in events))
        self.assertEqual(
            [event["effective_tick"] for event in events
             if event["type"] == "obstacles_updated"], [2, 5])

    def test_continuous_obstacle_invalid_inputs_are_400_and_atomic(self):
        self.start_server()
        invalid = [
            {"add": [{"min": [1.0, 0.0, 0.0], "max": [2.0, 1.0, 1.0]}]},
            {"add": [{"id": "bad", "min": [1.0, 0.0],
                      "max": [2.0, 1.0, 1.0]}]},
            {"add": [{"id": "bad", "min": [2.0, 0.0, 0.0],
                      "max": [2.0, 1.0, 1.0]}]},
            {"add": [{"id": "bad", "min": [1.0, 0.0, 0.0],
                      "max": [20.0, 1.0, 1.0]}]},
            {"add": [{"id": "bad", "min": [0.0, 0.0, 0.0],
                      "max": [1.0, 1.0, 2.0]}]},
            {"add": [{"id": "a", "min": [1.0, 0.0, 0.0],
                      "max": [2.0, 1.0, 1.0]},
                     {"id": "a", "min": [3.0, 0.0, 0.0],
                      "max": [4.0, 1.0, 1.0]}]},
            {"add": [{"id": "a", "min": [1.0, 0.0, 0.0],
                      "max": [2.0, 1.0, 1.0]}], "effective_tick": 0},
            {"add": [{"id": "a", "min": [1.0, 0.0, 0.0],
                      "max": [2.0, 1.0, 1.0]}], "effective_tick": "2"},
            {"add": [[1, 0, 0]]},
            {"remove": [1]},
            {"add": [{"id": "a", "min": [1.0, 0.0, 0.0],
                      "max": [2.0, 1.0, 1.0]}], "effective_tick": True},
        ]
        for body in invalid:
            with self.subTest(body=body):
                with self.assertRaises(HTTPError) as error:
                    self.request("/api/obstacles", body)
                self.assertEqual(error.exception.code, 400)
                payload = json.loads(error.exception.read())
                self.assertIn("error", payload)
        self.assertEqual(self.request("/api/session")["inputs"], [])
        state = self.request("/api/state")
        self.assertEqual(state["obstacles"], [])
        self.assertEqual(state["scheduled_obstacles"], [])
        self.assertEqual(state["tick"], 0)

    def test_voxel_obstacle_endpoint_behavior_is_unchanged(self):
        self.start_server(map_mode="voxel")
        state = self.request("/api/state")
        self.assertEqual(state["map_mode"], "voxel")
        self.assertIn("grid", state)
        queued = self.request("/api/obstacles", {
            "add": [[6, 5, 1]], "effective_tick": 2})
        self.assertEqual(queued["status"], "obstacle_schedule_queued")
        self.assertEqual(queued["effective_tick"], 2)
        self.step()
        self.assertEqual(self.request("/api/state")["scheduled_obstacles"], [
            {"effective_tick": 2, "add": [[6, 5, 1]], "remove": []}])
        self.step()
        self.assertEqual(self.request("/api/state")["obstacles"], [])
        state = self.step()
        self.assertIn([6, 5, 1], state["obstacles"])
        queued = self.request("/api/obstacles", {"add": [[5, 5, 1]]})
        self.assertEqual(queued["status"], "obstacles_queued")
        state = self.step()
        self.assertIn([5, 5, 1], state["obstacles"])
        self.request("/api/obstacles", {"remove": [[5, 5, 1]]})
        state = self.step()
        self.assertNotIn([5, 5, 1], state["obstacles"])
        # Voxel payloads still reject continuous-shaped obstacle boxes.
        with self.assertRaises(HTTPError) as error:
            self.request("/api/obstacles", {"add": [dict(WALL)]})
        self.assertEqual(error.exception.code, 400)


if __name__ == "__main__":
    unittest.main()
