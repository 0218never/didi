import unittest
from unittest.mock import patch

from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import Drone, Task
from drone_swarm_sim.planner import plan_fleet, plan_path


class PlannerTests(unittest.TestCase):
    def test_idle_clears_only_entrance_to_goal(self):
        grid = Grid(3, 2, {(2, 1)})
        drones = [Drone(0, (0, 0), task_id=0), Drone(1, (1, 0))]
        tasks = {0: Task(0, 0, (2, 0), (0, 0))}
        failed, plans = plan_fleet(drones, tasks, grid, 0, 4)
        self.assertFalse(failed)
        self.assertEqual(plans[1][1], (1, 1))
        self.assertEqual(plans[0][2], (2, 0))
        failed, _ = plan_fleet(drones, tasks, grid, 0, 4, yield_idle=False)
        self.assertEqual(failed, {0})

    def test_nearest_contender_keeps_shared_goal(self):
        drones = [Drone(0, (0, 0), task_id=0, waiting_steps=5), Drone(1, (3, 0), task_id=1)]
        tasks = {i: Task(i, i, (2, 0), (0, 0)) for i in range(2)}
        failed, plans = plan_fleet(drones, tasks, Grid(4, 1), 0, 4)
        self.assertEqual(failed, {0})
        self.assertEqual(plans[1][1], (2, 0))

    def test_only_open_entrance_early_or_at_horizon(self):
        for arrival in (2, 3, 6):
            with self.subTest(arrival=arrival):
                vertices = {(t, (1, 0)): 1 for t in range(7) if t != arrival - 1}
                route = plan_path(Grid(3, 1), (0, 0), (2, 0), 6, vertices, {}, 0)
                self.assertEqual(route.index((2, 0)), arrival)

    def test_blocked_entrance_or_reverse_edge_rejected_before_heap(self):
        for opening in (None, 4):
            vertices = {(t, (1, 0)): 1 for t in range(7) if t != opening}
            edges = {(5, (2, 0), (1, 0)): 1}
            stats = {}
            with patch("drone_swarm_sim.planner.heapq.heappop", side_effect=AssertionError):
                self.assertIsNone(plan_path(Grid(3, 1), (0, 0), (2, 0), 6, vertices, edges, 0, stats=stats))
            self.assertEqual(stats["precheck_rejections"], 1)

    def test_isolated_goal_expands_each_reachable_cell_once(self):
        stats = {}
        drones = [Drone(0, (0, 0), task_id=0), Drone(1, (3, 0))]
        tasks = {0: Task(0, 0, (5, 0), (0, 0))}
        failed, _ = plan_fleet(drones, tasks, Grid(6, 1), 0, 300, stats=stats)
        self.assertEqual(failed, {0})
        self.assertEqual(stats["search_expansions"], 3)

    def test_can_wait_until_last_move_clears_passage(self):
        grid = Grid(3, 2, {(0, 1), (2, 1)})
        vertices = {(t, (1, int(t >= 4))): 1 for t in range(8)}
        edges = {(4, (1, 0), (1, 1)): 1}
        args = grid, (0, 0), (2, 0), 7, vertices, edges, 0
        route = plan_path(*args, static_from=4)
        self.assertEqual(route, plan_path(*args))
        self.assertEqual(route[5], (2, 0))

    def test_blocked_goal_rejected_before_heap(self):
        stats = {}
        with patch("drone_swarm_sim.planner.heapq.heappop", side_effect=AssertionError):
            self.assertIsNone(plan_path(Grid(2, 1), (0, 0), (1, 0), 3,
                                        {(3, (1, 0)): 2}, {}, 1, stats=stats))
        self.assertEqual(stats["precheck_rejections"], 1)
        self.assertEqual(stats["astar_searches"], 0)

    def test_arrival_waits_out_future_reservation(self):
        goal = (1, 0)
        route = plan_path(Grid(3, 1), (0, 0), goal, 5, {(3, goal): 2}, {}, 1)
        self.assertEqual(route, [(0, 0)] * 4 + [goal] * 2)

    def test_start_at_goal_cannot_hold_through_reservation(self):
        goal = (0, 0)
        route = plan_path(Grid(2, 1), goal, goal, 4, {(2, goal): 1}, {}, 0)
        self.assertEqual(route[2], (1, 0))
        self.assertEqual(route[-1], goal)
        self.assertIsNone(plan_path(Grid(1, 1), goal, goal, 4, {(2, goal): 1}, {}, 0))

    def test_idle_yields_only_to_free_neighbor(self):
        drones = [Drone(0, (0, 0), task_id=0), Drone(1, (1, 0))]
        tasks = {0: Task(0, 0, (1, 0), (2, 0))}
        failed, plans = plan_fleet(drones, tasks, Grid(3, 1), 0, 3)
        self.assertFalse(failed)
        self.assertEqual(plans[1], [(1, 0)] + [(2, 0)] * 3)
        self.assertEqual(plans[0][1], (1, 0))
        failed, plans = plan_fleet(drones, tasks, Grid(3, 1), 0, 3, yield_idle=False)
        self.assertEqual(failed, {0})
        self.assertNotIn(1, plans)

    def test_reuse_checks_intermediate_cells_and_padding(self):
        drones = [Drone(0, (0, 0), task_id=0, path=[(0, 0), (1, 0), (2, 0)])]
        tasks = {0: Task(0, 0, (2, 0), (0, 1))}
        stats = {}
        _, plans = plan_fleet(drones, tasks, Grid(3, 2), 0, 4, stats=stats)
        self.assertEqual(stats["routes_reused"], 1)
        self.assertEqual(len(plans[0]), 5)
        drones.append(Drone(1, (1, 0)))
        _, plans = plan_fleet(drones, tasks, Grid(3, 2), 0, 4, stats=stats)
        self.assertNotIn((1, 0), plans[0])
        self.assertEqual(stats["astar_searches"], 1)

    def test_retry_keeps_unaffected_plan(self):
        drones = [Drone(0, (0, 0), task_id=0), Drone(1, (2, 0), task_id=1)]
        tasks = {i: Task(i, 0, (1, 0), (0, 1)) for i in range(2)}
        stats = {}
        failed, plans = plan_fleet(drones, tasks, Grid(3, 2), 0, 4, stats=stats)
        self.assertEqual(failed, {1})
        self.assertEqual(plans[1], [(2, 0)] * 5)
        self.assertEqual(stats["routes_reused"], 1)
        self.assertEqual(stats["astar_searches"], 1)
