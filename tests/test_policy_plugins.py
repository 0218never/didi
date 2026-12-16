import json
import unittest

from drone_swarm_sim.dispatch import _solve, assign_tasks
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import Drone, SimulationConfig, Task
from drone_swarm_sim.policies import (
    admission_policy_names,
    assignment_policy_names,
    fleet_planner_names,
    get_admission_policy,
    get_assignment_policy,
    get_fleet_planner,
    register_admission_policy,
    register_assignment_policy,
    register_fleet_planner,
    unregister_admission_policy,
    unregister_assignment_policy,
    unregister_fleet_planner,
)
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


class _FixedAssignmentPolicy:
    def __init__(self):
        self.calls = []

    def solve(self, costs, context=None):
        self.calls.append((costs, context))
        return [(0, 0)] if costs and costs[0] else []


class _StationaryFleetPlanner:
    def __init__(self):
        self.calls = []

    def plan(self, planner, requests, *, horizon, blocked=(), max_expansions=50000,
             minimum_separation_m=0., stats=None, heuristic=None):
        requests = list(requests)
        self.calls.append(dict(requests=requests, horizon=horizon, blocked=blocked,
                               max_expansions=max_expansions,
                               minimum_separation_m=minimum_separation_m,
                               stats=stats, heuristic=heuristic))
        return [[start] for start, _ in requests]


class _ContextAssignmentPolicy:
    def __init__(self):
        self.contexts = []

    def solve(self, costs, context=None):
        self.contexts.append(context)
        return []


class _AlwaysRejectAdmissionPolicy:
    def __init__(self):
        self.calls = []

    def decide(self, waiting, limit, resume_at, paused):
        self.calls.append((waiting, limit, resume_at, paused))
        return (False, paused)


class PolicyPluginTests(unittest.TestCase):
    def test_builtin_policies_are_registered(self):
        self.assertTrue({"python", "greedy", "scipy"} <= set(assignment_policy_names()))
        self.assertIn("space_time_astar", fleet_planner_names())

    def test_custom_assignment_policy_is_used(self):
        name = "test-fixed-assignment"
        policy = _FixedAssignmentPolicy()
        register_assignment_policy(name, policy)
        try:
            self.assertIn(name, assignment_policy_names())
            self.assertIs(get_assignment_policy(name), policy)
            self.assertEqual(_solve([[5, 1], [1, 5]], name), [(0, 0)])
            self.assertEqual(len(policy.calls), 1)
            self.assertIsNone(policy.calls[0][1])

            grid = Grid(3, 1)
            drones = [Drone(0, (0, 0)), Drone(1, (2, 0))]
            tasks = [Task(1, 0, (2, 0), (0, 0)), Task(2, 0, (0, 0), (2, 0))]
            self.assertEqual(assign_tasks(drones, tasks, grid, 0, name), [(0, 1)])
            self.assertEqual(len(policy.calls), 2)
        finally:
            unregister_assignment_policy(name)
        self.assertNotIn(name, assignment_policy_names())
        with self.assertRaises(ValueError) as caught:
            _solve([[0]], name)
        self.assertEqual(str(caught.exception), "Unknown assignment solver")

    def test_custom_fleet_planner_is_used_and_logged(self):
        name = "test-stationary-fleet"
        planner = _StationaryFleetPlanner()
        register_fleet_planner(name, planner)
        try:
            self.assertIs(get_fleet_planner(name), planner)
            config = SimulationConfig(drone_count=2, arrival_rate=0, planning_horizon=24,
                                      queue_limit=4, max_wait=40)
            engine = UrbanSimulationEngine(UrbanScene(8, 6), config,
                                           starts=[(0, 0, 0), (0, 2, 0)],
                                           max_altitude_m=3, fleet_planner=name)
            engine.add_order((0, 0, 0), (7, 0, 0))
            engine.step()
            self.assertTrue(planner.calls)
            self.assertEqual(planner.calls[0]["horizon"], 24)
            self.assertEqual(planner.calls[0]["minimum_separation_m"], 0.3)
            self.assertEqual(engine.session_log["options"]["fleet_planner"], name)
            self.assertEqual(engine.snapshot()["planner"]["fleet_planner"], name)
            self.assertEqual(engine.snapshot()["planner"]["solver"], "python")
        finally:
            unregister_fleet_planner(name)
        self.assertNotIn(name, fleet_planner_names())

    def test_unknown_registry_names_raise(self):
        with self.assertRaises(ValueError) as caught:
            get_assignment_policy("no-such-assignment")
        self.assertEqual(str(caught.exception), "Unknown assignment solver")
        with self.assertRaises(ValueError) as caught:
            get_fleet_planner("no-such-fleet")
        self.assertEqual(str(caught.exception), "Unknown fleet planner")
        with self.assertRaises(ValueError) as caught:
            UrbanSimulationEngine(UrbanScene(8, 6),
                                  SimulationConfig(drone_count=1, arrival_rate=0),
                                  starts=[(0, 0, 0)], max_altitude_m=3,
                                  fleet_planner="no-such-fleet")
        self.assertEqual(str(caught.exception), "Unknown fleet planner")

    def test_assignment_context_is_passed_on_2d_and_3d_paths(self):
        name = "test-context-assignment"
        policy = _ContextAssignmentPolicy()
        register_assignment_policy(name, policy)
        try:
            grid = Grid(3, 1)
            drones = [Drone(0, (0, 0)), Drone(1, (2, 0))]
            tasks = [Task(1, 0, (2, 0), (0, 0)), Task(2, 0, (0, 0), (2, 0))]
            self.assertEqual(assign_tasks(drones, tasks, grid, 0, name), [])
            context = policy.contexts[-1]
            self.assertEqual(context["mode"], "2d")
            self.assertIs(context["grid"], grid)
            self.assertEqual(context["now"], 0)
            self.assertEqual(len(context["idle_drones"]), 2)
            self.assertEqual(len(context["waiting_tasks"]), 2)
            self.assertIsInstance(context["unreachable"], int)
            self.assertEqual(len(context["discounts"]), 2)
            self.assertEqual(context["distances"], [[2, 0], [0, 2]])
            self.assertEqual(context["rewards"], [0.0, 0.0])
            self.assertEqual(context["priorities"], [0, 0])

            config = SimulationConfig(drone_count=2, arrival_rate=0, planning_horizon=24,
                                      queue_limit=4, max_wait=40, solver=name)
            engine = UrbanSimulationEngine(UrbanScene(8, 6), config,
                                           starts=[(0, 0, 0), (0, 2, 0)],
                                           max_altitude_m=3)
            engine.add_order((0, 0, 0), (7, 0, 0))
            engine.step()
            context = policy.contexts[-1]
            self.assertEqual(context["mode"], "3d")
            self.assertIs(context["engine"], engine)
            self.assertEqual(context["tick"], 0)
            self.assertIs(context["planner"], engine.planner)
            self.assertEqual(len(context["idle_drones"]), 2)
            self.assertEqual(len(context["orders"]), 1)
            self.assertIsInstance(context["unreachable"], int)
            self.assertIsInstance(context["urgency_weight"], int)
            self.assertEqual(len(context["distances"]), 2)
            self.assertTrue(all(len(row) == 1 for row in context["distances"]))
            self.assertEqual(context["distances"][0][0], 0)
            self.assertEqual(context["rewards"], [0.0])
            self.assertEqual(context["priorities"], [0])
        finally:
            unregister_assignment_policy(name)

    def test_task_reward_default_validation_and_replay(self):
        self.assertEqual(Task(1, 0, (0, 0), (1, 1)).reward, 0.0)
        config = SimulationConfig(drone_count=1, arrival_rate=0, planning_horizon=24,
                                  queue_limit=4, max_wait=40)
        engine = UrbanSimulationEngine(UrbanScene(8, 6), config,
                                       starts=[(0, 0, 0)], max_altitude_m=3)
        for reward in (-1, -0.5, True, "high", None, float("nan"), float("inf")):
            with self.assertRaises(ValueError, msg=repr(reward)):
                engine.add_order((0, 0, 0), (7, 0, 0), reward=reward)
        self.assertEqual(engine.session_log["inputs"], [])
        tid = engine.add_order((0, 0, 0), (7, 0, 0), reward=2.5)
        engine.add_order((1, 0, 0), (6, 0, 0), task_id=tid + 1)
        self.assertEqual([row["reward"] for row in engine.session_log["inputs"]], [2.5, 0.0])
        engine.step()
        orders = {order["task_id"]: order for order in engine.snapshot()["orders"]}
        self.assertEqual(orders[tid]["reward"], 2.5)
        self.assertEqual(orders[tid + 1]["reward"], 0.0)
        log = json.loads(json.dumps(engine.session_log))
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(engine.snapshot(), clone.snapshot())
        self.assertEqual(engine.event_log, clone.event_log)
        old = json.loads(json.dumps(log))
        for row in old["inputs"]:
            row.pop("reward", None)
        replayed = UrbanSimulationEngine.from_session_log(old)
        self.assertEqual({order["task_id"]: order["reward"]
                          for order in replayed.snapshot()["orders"]}, {tid: 0.0, tid + 1: 0.0})
        self.assertEqual(replayed.event_log, clone.event_log)

    def test_builtin_admission_policy_is_registered(self):
        self.assertIn("hysteresis", admission_policy_names())
        self.assertIsNotNone(get_admission_policy("hysteresis").decide)

    def test_custom_admission_policy_changes_behavior_and_logs_name(self):
        name = "test-always-reject-admission"
        policy = _AlwaysRejectAdmissionPolicy()
        register_admission_policy(name, policy)
        try:
            config = SimulationConfig(drone_count=1, arrival_rate=0, planning_horizon=24,
                                      queue_limit=2, max_wait=40)
            engine = UrbanSimulationEngine(UrbanScene(8, 6), config, starts=[(0, 0, 0)],
                                           max_altitude_m=3, admission_policy=name)
            for i in range(3):
                engine.add_order((1, i, 0), (7, i, 0))
            engine.step()
            self.assertEqual(engine.result()["rejected_tasks"], 3)
            self.assertEqual(engine.result()["admissions"], 0)
            self.assertEqual(len(policy.calls), 3)
            self.assertEqual(engine.session_log["options"]["admission_policy"], name)
            self.assertEqual(engine.snapshot()["planner"]["admission_policy"], name)
            clone = UrbanSimulationEngine.from_session_log(
                json.loads(json.dumps(engine.session_log)))
            self.assertEqual(engine.snapshot(), clone.snapshot())
            self.assertEqual(engine.event_log, clone.event_log)
        finally:
            unregister_admission_policy(name)
        self.assertNotIn(name, admission_policy_names())

    def test_default_admission_behavior_and_old_log_replay(self):
        config = SimulationConfig(drone_count=1, arrival_rate=0, planning_horizon=24,
                                  queue_limit=2, max_wait=40)
        engine = UrbanSimulationEngine(UrbanScene(8, 6), config, starts=[(0, 0, 0)],
                                       max_altitude_m=3)
        for i in range(3):
            engine.add_order((1, i, 0), (7, i, 0))
        engine.step()
        self.assertEqual(engine.result()["admissions"], 2)
        self.assertEqual(engine.result()["rejected_tasks"], 1)
        self.assertEqual(engine.session_log["options"]["admission_policy"], "hysteresis")
        log = json.loads(json.dumps(engine.session_log))
        del log["options"]["admission_policy"]
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(engine.snapshot(), clone.snapshot())
        self.assertEqual(engine.event_log, clone.event_log)

    def test_unknown_admission_policy_raises(self):
        with self.assertRaises(ValueError) as caught:
            get_admission_policy("no-such-admission")
        self.assertEqual(str(caught.exception), "Unknown admission policy")
        with self.assertRaises(ValueError) as caught:
            UrbanSimulationEngine(UrbanScene(8, 6),
                                  SimulationConfig(drone_count=1, arrival_rate=0),
                                  starts=[(0, 0, 0)], max_altitude_m=3,
                                  admission_policy="no-such-admission")
        self.assertEqual(str(caught.exception), "Unknown admission policy")
        with self.assertRaises(ValueError) as caught:
            unregister_admission_policy("no-such-admission")
        self.assertEqual(str(caught.exception), "Unknown admission policy")
        with self.assertRaises(TypeError):
            register_admission_policy("test-bad-admission", object())
        with self.assertRaises(ValueError):
            register_admission_policy("", _AlwaysRejectAdmissionPolicy())


if __name__ == "__main__":
    unittest.main()
