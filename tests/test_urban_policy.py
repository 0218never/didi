import json
import unittest
from importlib.util import find_spec

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


class UrbanPolicyTests(unittest.TestCase):
    def engine(self, solver="python", count=2):
        config = SimulationConfig(drone_count=count, arrival_rate=0, planning_horizon=24,
                                  queue_limit=4, max_wait=40, solver=solver)
        return UrbanSimulationEngine(UrbanScene(8,6),config,
                                     starts=[(0,i*2,0) for i in range(count)],
                                     max_altitude_m=3)

    def trace(self, e):
        e.add_order((0,0,0),(7,0,0))
        for i in range(2):
            e.add_order((1,i+1,0),(6,i+1,0))
        for _ in range(30):
            e.step()

    def test_default_python_policy_and_config_record(self):
        e = self.engine()
        self.trace(e)
        self.assertEqual(e.result()['completed_tasks'],3)
        self.assertEqual(e.session_log['config']['solver'],'python')
        clone = UrbanSimulationEngine.from_session_log(json.loads(json.dumps(e.session_log)))
        self.assertEqual(e.snapshot(),clone.snapshot())
        self.assertEqual(e.event_log,clone.event_log)

    def test_greedy_policy_is_deterministic_and_conflict_free(self):
        first, second = self.engine(solver='greedy'), self.engine(solver='greedy')
        for e in (first, second):
            self.trace(e)
        self.assertEqual(first.result()['completed_tasks'],3)
        self.assertEqual(first.result()['trajectory_conflicts'],0)
        self.assertEqual(first.result(),second.result())
        self.assertEqual(first.snapshot(),second.snapshot())
        self.assertEqual(first.event_log,second.event_log)

    def test_invalid_solver_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'Unknown assignment solver'):
            self.engine(solver='nope')

    @unittest.skipUnless(find_spec("scipy"),"SciPy is not installed")
    def test_scipy_policy_completes_without_conflicts(self):
        e = self.engine(solver='scipy')
        self.trace(e)
        self.assertEqual(e.result()['completed_tasks'],3)
        self.assertEqual(e.result()['trajectory_conflicts'],0)


if __name__ == '__main__':
    unittest.main()
