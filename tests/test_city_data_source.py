from pathlib import Path
import hashlib
import json
import unittest

from scripts.prepare_city_data import prepare
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban_session import UrbanSimulationEngine

ROOT = Path(__file__).resolve().parents[1]


class CityDataSourceTests(unittest.TestCase):
    def test_original_checksum_and_embedded_license(self):
        folder = ROOT / 'scenarios'
        meta = json.loads((folder / 'source_city_provenance.json').read_text(encoding='utf-8'))
        raw = (folder / meta['raw_file']).read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(), meta['raw_sha256'])
        self.assertIn('ODbL', json.loads(raw)['osm3s']['copyright'])
        self.assertIn(meta['revision'], meta['source_url'])

    def test_reproducible_footprints_and_explicit_assumptions(self):
        collection, scene, meta = prepare()
        self.assertEqual(len(collection['features']), 3)
        self.assertEqual(len(meta['excluded_incomplete_way_ids']), 6)
        self.assertEqual([b['height'] for b in scene.buildings], [9, 9, 9])
        for feature in collection['features']:
            self.assertIn('not_measured', feature['properties']['height_model'])
        self.assertEqual(scene.to_dict(), json.loads((ROOT / 'scenarios/source_city.json').read_text(encoding='utf-8')))
        self.assertEqual(collection, json.loads((ROOT / 'scenarios/source_city.geojson').read_text(encoding='utf-8')))
        self.assertEqual(meta, json.loads((ROOT / 'scenarios/source_city_import.json').read_text(encoding='utf-8')))

    def test_five_drones_start_on_small_source_scene(self):
        _, scene, _ = prepare()
        engine = UrbanSimulationEngine(scene, SimulationConfig(drone_count=5, arrival_rate=0, planning_horizon=32),
                                       starts=[(1, 1+2*i, 0) for i in range(5)], voxel_size_m=5, max_altitude_m=150)
        self.assertEqual(len(engine.drones), 5)
        self.assertLess(engine.planner.nx*engine.planner.ny*engine.planner.nz, 20000)
        engine.step()
        self.assertEqual(engine.tick, 1)


if __name__ == '__main__':
    unittest.main()
