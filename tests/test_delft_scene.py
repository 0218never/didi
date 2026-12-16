from pathlib import Path
import hashlib
import json
import unittest

from scripts.prepare_delft import prepare, RAW_SHA256
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban_session import UrbanSimulationEngine

ROOT = Path(__file__).resolve().parents[1]


class DelftSceneTests(unittest.TestCase):
    def test_pinned_source_and_reproducible_offline_output(self):
        raw = (ROOT/'scenarios/delft_raw.json').read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(), RAW_SHA256)
        scene, provenance = prepare()
        self.assertEqual(scene, (ROOT/'scenarios/delft.json').read_bytes())
        self.assertEqual(provenance, (ROOT/'scenarios/delft_provenance.json').read_bytes())
        source = json.loads(raw)
        self.assertFalse(any(link['rel']=='next' for link in source['links']))
        meta = json.loads(provenance)
        self.assertEqual(meta['source_crs'], 'EPSG:7415')
        self.assertEqual(meta['license'], 'CC BY 4.0')
        self.assertEqual(meta['scene_sha256'],hashlib.sha256(scene).hexdigest())

    def test_building_mesh_and_collision_extents(self):
        data = json.loads(prepare()[0])
        scene = UrbanScene.from_dict(data)
        self.assertEqual(len(scene.buildings), 23)
        self.assertEqual(data['provenance']['building_part_count'], 23)
        self.assertEqual(len({b['source_id'] for b in scene.buildings}), 23)
        for b in scene.buildings:
            self.assertTrue(b['source_id'].startswith('NL.IMBAG.Pand.'))
            self.assertTrue(b['footprint'])
            self.assertTrue(b['roof_faces'])
            self.assertGreaterEqual(b['height'], b['estimated_height_m'])
            self.assertGreaterEqual(b['height'], b['mesh_height_m'])
            for face in b['roof_faces']:
                for ring in face:
                    self.assertGreaterEqual(len(ring), 3)
                    for x,y,z in ring:
                        self.assertLessEqual(b['x']-1e-6,x)
                        self.assertLessEqual(x,b['x']+b['width']+1e-6)
                        self.assertLessEqual(b['y']-1e-6,y)
                        self.assertLessEqual(y,b['y']+b['depth']+1e-6)
                        self.assertGreaterEqual(z,0)
                        self.assertLessEqual(z,b['height'])

    def test_five_drone_delivery_and_replay(self):
        scene = UrbanScene.from_dict(json.loads(prepare()[0]))
        config = SimulationConfig(drone_count=5,arrival_rate=0,planning_horizon=32,max_wait=100)
        engine = UrbanSimulationEngine(scene,config,starts=[(1,1+2*i,0) for i in range(5)],
                                       voxel_size_m=5,max_altitude_m=50)
        self.assertLess(engine.planner.nx*engine.planner.ny*engine.planner.nz,10000)
        for i in range(5):
            engine.add_order((1,1+2*i,0),(1,1+2*i,1))
        for _ in range(5):
            engine.step()
        self.assertEqual(engine.result()['completed_tasks'],5)
        self.assertEqual(engine.result()['collisions'],0)
        self.assertEqual(engine.snapshot(),UrbanSimulationEngine.from_session_log(engine.session_log).snapshot())


if __name__ == '__main__':
    unittest.main()
