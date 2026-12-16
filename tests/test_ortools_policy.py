import unittest
from importlib.util import find_spec

from drone_swarm_sim.dispatch import _hungarian
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban import UrbanScene

_HAS_ORTOOLS = find_spec("ortools") is not None
if _HAS_ORTOOLS:
    from drone_swarm_sim.ortools_policy import OrToolsAssignmentPolicy
    from drone_swarm_sim.urban_session import UrbanSimulationEngine


def _objective(costs, pairs):
    return sum(costs[i][j] for i, j in pairs)


@unittest.skipUnless(_HAS_ORTOOLS, "OR-Tools is not installed")
class OrToolsAssignmentPolicyTests(unittest.TestCase):
    MATRICES = (
        [[4, 1, 3], [2, 0, 5]],                   # cols > rows
        [[4, 1], [3, 2], [0, 5]],                 # rows > cols
        [[-5, -1], [-3, -4]],                     # square, negative
        [[-2, 4, -1, 0], [3, -3, 2, 1]],          # cols > rows, mixed signs
        [[7, -2], [-4, 6], [1, -8]],              # rows > cols, mixed signs
        [[5]],                                    # 1x1
        [[-7]],                                   # negative 1x1
        [[1, 2, 3]],                              # single row
        [[2], [1], [3]],                          # single column
    )

    def setUp(self):
        self.policy = OrToolsAssignmentPolicy()

    def test_matches_hungarian_objective_on_rectangular_matrices(self):
        for costs in self.MATRICES:
            with self.subTest(costs=costs):
                pairs = self.policy.solve(costs)
                expected = _hungarian(costs)
                rows, cols = len(costs), len(costs[0])
                self.assertEqual(len(pairs), min(rows, cols))
                self.assertEqual(len({i for i, _ in pairs}), len(pairs))
                self.assertEqual(len({j for _, j in pairs}), len(pairs))
                for i, j in pairs:
                    self.assertGreaterEqual(i, 0)
                    self.assertLess(i, rows)
                    self.assertGreaterEqual(j, 0)
                    self.assertLess(j, cols)
                self.assertEqual(_objective(costs, pairs),
                                 _objective(costs, expected))

    def test_empty_input_returns_no_pairs(self):
        self.assertEqual(self.policy.solve([]), [])
        self.assertEqual(self.policy.solve([[], []]), [])

    def test_malformed_input_raises_value_error(self):
        malformed = (
            [[1, 2], [3]],          # ragged rows
            [[1, 2], [3, 4, 5]],    # ragged rows
            [[1.5, 2]],             # non-integer
            [[True, 2]],            # bool is not accepted as an integer cost
            ["not a row"],
            "not a matrix",
        )
        for costs in malformed:
            with self.subTest(costs=costs):
                with self.assertRaises(ValueError):
                    self.policy.solve(costs)

    def test_same_input_is_deterministic(self):
        costs = [[5, 1, 4, 2], [3, 9, 0, 6], [-2, 7, 1, 3]]
        first = self.policy.solve(costs)
        second = self.policy.solve(costs)
        self.assertEqual(first, second)
        self.assertEqual(_objective(costs, first),
                         _objective(costs, _hungarian(costs)))

    def test_engine_integration(self):
        config = SimulationConfig(
            drone_count=2, arrival_rate=0, planning_horizon=24,
            queue_limit=4, max_wait=40, solver="ortools")
        engine = UrbanSimulationEngine(
            UrbanScene(8, 6), config, starts=[(0, 0, 0), (0, 2, 0)],
            max_altitude_m=3)
        engine.add_order((0, 0, 0), (7, 0, 0))
        for i in range(2):
            engine.add_order((1, i + 1, 0), (6, i + 1, 0))
        for _ in range(30):
            engine.step()
        self.assertEqual(engine.result()["completed_tasks"], 3)
        self.assertEqual(engine.result()["trajectory_conflicts"], 0)
        self.assertEqual(engine.session_log["config"]["solver"], "ortools")


if __name__ == "__main__":
    unittest.main()
