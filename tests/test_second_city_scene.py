from pathlib import Path
import hashlib
import json
import unittest

from scripts.prepare_delft_84300 import (
    EXPECTED_BUILDING_COUNT,
    RAW_SHA256,
    prepare,
    source_url_from_raw,
)
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban_session import UrbanSimulationEngine
import run_launcher

ROOT = Path(__file__).resolve().parents[1]


class SecondCitySceneTests(unittest.TestCase):
    def test_pinned_raw_checksum_and_byte_reproduction(self):
        raw = (ROOT / 'scenarios/delft_84300_raw.json').read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(), RAW_SHA256)
        scene, provenance = prepare()
        self.assertEqual(scene, (ROOT / 'scenarios/delft_84300.json').read_bytes())
        self.assertEqual(provenance, (ROOT / 'scenarios/delft_84300_provenance.json').read_bytes())
        meta = json.loads(provenance)
        self.assertEqual(meta['raw_sha256'], RAW_SHA256)
        self.assertEqual(meta['raw_file'], 'delft_84300_raw.json')
        self.assertEqual(meta['scene_file'], 'delft_84300.json')
        self.assertEqual(meta['scene_sha256'], hashlib.sha256(scene).hexdigest())

    def test_buildings_geometry_provenance_and_dimensions(self):
        raw = (ROOT / 'scenarios/delft_84300_raw.json').read_bytes()
        source = json.loads(raw)
        self.assertEqual(source['numberReturned'], EXPECTED_BUILDING_COUNT)
        self.assertFalse(any(link.get('rel') == 'next' for link in source['links']))
        source_url = source_url_from_raw(source)
        self.assertIn('api.3dbag.nl', source_url)

        data = json.loads(prepare()[0])
        scene = UrbanScene.from_dict(data)
        self.assertEqual(len(scene.buildings), EXPECTED_BUILDING_COUNT)
        self.assertEqual(data['provenance']['building_count'], EXPECTED_BUILDING_COUNT)
        self.assertEqual(data['provenance']['building_part_count'], EXPECTED_BUILDING_COUNT)
        self.assertEqual(len({b['source_id'] for b in scene.buildings}), EXPECTED_BUILDING_COUNT)
        self.assertEqual((data['width'], data['height']), (106.28, 160.207))
        self.assertEqual(len(data['pads']), 5)
        for pad in data['pads']:
            self.assertTrue(0 <= pad['x'] <= data['width'])
            self.assertTrue(0 <= pad['y'] <= data['height'])
        for building in scene.buildings:
            self.assertTrue(building['source_id'].startswith('NL.IMBAG.Pand.'))
            self.assertTrue(building['footprint'])
            self.assertTrue(building['footprint_polygons'])
            self.assertTrue(building['roof_faces'])
            self.assertGreaterEqual(building['height'], building['estimated_height_m'])
            self.assertGreaterEqual(building['height'], building['mesh_height_m'])
            self.assertLessEqual(building['x'] + building['width'], data['width'] + 1e-6)
            self.assertLessEqual(building['y'] + building['depth'], data['height'] + 1e-6)
            for face in building['roof_faces']:
                for ring in face:
                    self.assertGreaterEqual(len(ring), 3)
                    for x, y, z in ring:
                        self.assertGreaterEqual(z, 0)
                        self.assertLessEqual(z, building['height'])

        provenance = data['provenance']
        self.assertEqual(provenance['attribution'], '3DBAG by the 3D geoinformation research group and 3DGI')
        self.assertEqual(provenance['license'], 'CC BY 4.0')
        self.assertEqual(provenance['license_url'], 'https://creativecommons.org/licenses/by/4.0/')
        self.assertEqual(provenance['source_crs'], 'EPSG:7415')
        self.assertEqual(provenance['source_url'], source_url)
        self.assertEqual(provenance['recommended_options'], {'voxel_size_m': 5, 'max_altitude_m': 50})
        self.assertEqual(provenance['retrieved'], '2026-12-15')
        self.assertEqual(provenance['retrieval_timezone'], 'Asia/Shanghai')
        self.assertTrue(any('not a complete city survey' in item for item in provenance['limitations']))
        self.assertIn('Synthetic launch pads added', provenance['modifications'])

    def test_launcher_discovers_scene_with_recommendations(self):
        scenes = run_launcher.discover_scenes()
        self.assertIn('scenarios/delft_84300.json', scenes)
        data = json.loads((ROOT / 'scenarios/delft_84300.json').read_text(encoding='utf-8'))
        self.assertTrue(run_launcher.is_urban_scene_data(data))
        recommendation = run_launcher.scene_recommendations('scenarios/delft_84300.json')
        self.assertEqual(recommendation.get('voxel_size'), 5)
        self.assertEqual(recommendation.get('max_altitude'), 50)
        command = run_launcher.build_command({
            'scene': 'scenarios/delft_84300.json',
            'voxel_size': 5,
            'max_altitude': 50,
        })
        self.assertEqual(command[command.index('--scene') + 1], 'scenarios/delft_84300.json')
        self.assertEqual(command[command.index('--voxel-size') + 1], '5')
        self.assertEqual(command[command.index('--max-altitude') + 1], '50')
        page = run_launcher.render_page()
        self.assertIn(
            '<option value="scenarios/delft_84300.json" data-voxel-size="5" '
            'data-max-altitude="50">scenarios/delft_84300.json'
            '（推荐 体素 5 m / 高度 50 m）</option>',
            page,
        )

    def test_small_3d_engine_completes_without_safety_conflicts(self):
        scene = UrbanScene.from_dict(json.loads(prepare()[0]))
        config = SimulationConfig(drone_count=3, arrival_rate=0, planning_horizon=32, max_wait=100)
        starts = [(1, 1 + 2 * i, 0) for i in range(3)]
        engine = UrbanSimulationEngine(
            scene, config, starts=starts, voxel_size_m=5, max_altitude_m=50,
        )
        self.assertLess(engine.planner.nx * engine.planner.ny * engine.planner.nz, 200000)
        for i in range(3):
            engine.add_order((1, 1 + 2 * i, 0), (1, 1 + 2 * i, 1))
        for _ in range(10):
            engine.step()
        result = engine.result()
        self.assertEqual(result['completed_tasks'], 3)
        for key in ('collisions', 'separation_conflicts', 'safety_holds', 'route_failures'):
            self.assertEqual(result[key], 0, key)
        self.assertEqual(
            engine.snapshot(),
            UrbanSimulationEngine.from_session_log(engine.session_log).snapshot(),
        )


if __name__ == '__main__':
    unittest.main()
