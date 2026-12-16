from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest
import xml.etree.ElementTree as ET

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.simulation import run_simulation
from drone_swarm_sim.visualize import render_html, render_svg


class VisualizationTests(unittest.TestCase):
    def test_replay_contains_self_contained_results(self):
        result = run_simulation(SimulationConfig(ticks=7, arrival_rate=0))
        result["config"]["label"] = "</script><script>bad()</script>"
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "nested" / "replay.html"
            render_html(result, path)
            html = path.read_text(encoding="utf-8")
        payload = html.split('<script id="data" type="application/json">')[1].split("</script>")[0]
        self.assertEqual(json.loads(payload)["config"], result["config"])
        self.assertEqual(json.loads(payload)["timeline"], result["timeline"])
        self.assertIn('type="range"', html)
        self.assertNotIn("<script src=", html)

    def test_large_map_does_not_overlap_chart_or_overflow_canvas(self):
        result = run_simulation(SimulationConfig(width=40, height=30, ticks=3))
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "large.svg"
            render_svg(result, path)
            root = ET.parse(path).getroot()
        w, h = int(root.attrib["width"]), int(root.attrib["height"])
        for rect in root.findall("{*}rect")[1:]:
            self.assertGreater(float(rect.get("width")), 0)
            self.assertLessEqual(float(rect.get("x")) + float(rect.get("width")), w)
            self.assertLessEqual(float(rect.get("y")) + float(rect.get("height")), h)
        self.assertIn("completed tasks only", "".join(root.itertext()))
