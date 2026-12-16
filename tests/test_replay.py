from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from drone_swarm_sim.main import main


class ReplayTests(unittest.TestCase):
    def test_round_trip(self):
        with TemporaryDirectory() as root, redirect_stdout(StringIO()):
            folder = Path(root)
            scenario = folder / "scenario.json"
            main(["--ticks", "32", "--queue-limit", "3", "--max-wait", "6",
                  "--arrival-rate", "1", "--no-reuse-routes", "--solver", "greedy",
                  "--export-scenario", str(scenario), "--output", root])
            main(["--scenario", str(scenario), "--output", str(folder / "replay")])
            first = json.loads((folder / "simulation_result.json").read_text())
            second = json.loads((folder / "replay" / "simulation_result.json").read_text())
            self.assertEqual(first, second)
            self.assertEqual(len(second["tasks"]), 32)
            self.assertFalse(second["config"]["reuse_routes"])
