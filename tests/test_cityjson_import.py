from pathlib import Path
import hashlib
import json
import unittest

from scripts.prepare_delft import prepare
from drone_swarm_sim.cityjson import (
    cityjson_to_scene,
    encode,
    is_cityjson_data,
    scene_from_cityjson,
)
from drone_swarm_sim.urban import UrbanScene
import run_session_server

ROOT = Path(__file__).resolve().parents[1]


def _mesh_document(*, attributes=None):
    # One 4 m x 3 m x 9 m box: LoD0 footprint plus a LoD2.2 Solid on a child.
    return {
        'type': 'CityJSON',
        'version': '2.0',
        'CityObjects': {
            'b1': {
                'type': 'Building',
                'attributes': attributes if attributes is not None else {
                    'b3_h_dak_max': 10.0, 'b3_h_maaiveld': 0.0, 'b3_dak_type': 'flat',
                },
                'geometry': [{
                    'type': 'MultiSurface', 'lod': '0',
                    'boundaries': [[[0, 1, 2, 3]]],
                }],
                'children': ['b1-0'],
            },
            'b1-0': {
                'type': 'BuildingPart',
                'geometry': [{
                    'type': 'Solid', 'lod': '2.2',
                    'boundaries': [[
                        [[0, 3, 2, 1]],
                        [[4, 5, 6, 7]],
                        [[0, 1, 5, 4]],
                        [[1, 2, 6, 5]],
                        [[2, 3, 7, 6]],
                        [[3, 0, 4, 7]],
                    ]],
                }],
            },
        },
        'vertices': [
            [0, 0, 0], [4, 0, 0], [4, 3, 0], [0, 3, 0],
            [0, 0, 9], [4, 0, 9], [4, 3, 9], [0, 3, 9],
        ],
    }


def _footprint_only_document(attributes=None):
    return {
        'type': 'CityJSON',
        'version': '2.0',
        'CityObjects': {
            'b1': {
                'type': 'Building',
                'attributes': attributes if attributes is not None else {'height': 8},
                'geometry': [{
                    'type': 'MultiSurface', 'lod': '0',
                    'boundaries': [[[0, 1, 2, 3]]],
                }],
            },
        },
        'vertices': [[0, 0, 0], [4, 0, 0], [4, 3, 0], [0, 3, 0]],
    }


class CityJSONFixtureTests(unittest.TestCase):
    def test_delft_raw_converts_with_footprints_roofs_and_provenance(self):
        raw = json.loads((ROOT / 'scenarios/delft_raw.json').read_text(encoding='utf-8'))
        self.assertTrue(is_cityjson_data(raw))
        scene, provenance = cityjson_to_scene(raw, margin=12)
        self.assertEqual(len(scene['buildings']), 23)
        self.assertEqual(provenance['building_count'], 23)
        self.assertEqual(provenance['building_part_count'], 23)
        self.assertEqual(provenance['license'], 'CC BY 4.0')
        self.assertEqual(provenance['attribution'], '3DBAG by the 3D geoinformation research group and 3DGI')
        self.assertEqual(provenance['source_crs'], 'EPSG:7415')
        self.assertEqual(provenance['source_reference_system'], 'https://www.opengis.net/def/crs/EPSG/0/7415')
        self.assertEqual(provenance['local_xy_origin_m'], [84278.5105, 446806.278])
        for building in scene['buildings']:
            self.assertTrue(building['footprint'])
            self.assertTrue(building['footprint_polygons'])
            self.assertTrue(building['roof_faces'])
        validated = UrbanScene.from_dict(scene)
        self.assertEqual(len(validated.buildings), 23)

    def test_tiny_synthetic_cityjson_is_deterministic(self):
        document = _mesh_document()
        scene_a, provenance_a = cityjson_to_scene(document)
        scene_b, provenance_b = cityjson_to_scene(document)
        self.assertEqual(scene_a, scene_b)
        self.assertEqual(provenance_a, provenance_b)
        self.assertEqual(encode(scene_a), encode(scene_b))
        building = scene_a['buildings'][0]
        self.assertEqual(building['id'], 'b1')
        self.assertEqual(building['source_parts'], ['b1-0'])
        self.assertEqual((building['x'], building['y'], building['width'], building['depth']), (12, 12, 4, 3))
        # Height is the greater of the 9 m mesh span and the 10 m attribute estimate.
        self.assertEqual(building['height'], 10.000001)
        self.assertEqual(building['mesh_height_m'], 9.0)
        self.assertEqual(building['estimated_height_m'], 10.0)
        self.assertEqual(building['footprint'], [[[12, 12], [16, 12], [16, 15], [12, 15]]])
        self.assertEqual(len(building['roof_faces']), 6)
        self.assertEqual(scene_a['width'], 28.0)
        self.assertEqual(scene_a['height'], 27.0)
        self.assertEqual(len(scene_a['pads']), 5)
        self.assertTrue(isinstance(scene_from_cityjson(document), UrbanScene))

    def test_footprint_only_building_uses_height_attribute(self):
        scene, _ = cityjson_to_scene(_footprint_only_document())
        building = scene['buildings'][0]
        self.assertEqual(building['roof_faces'], [])
        self.assertEqual(building['mesh_height_m'], 0.0)
        self.assertIsNone(building['source_ground_z_m'])
        self.assertEqual(building['height'], 8.000001)
        self.assertEqual(building['estimated_height_m'], 8)
        self.assertIn('height', building['source_attributes'])
        self.assertTrue(UrbanScene.from_dict(scene).buildings)

    def test_malformed_or_unsupported_data_raises_clear_value_error(self):
        cases = [
            ({'type': 'CityJSON', 'version': '2.0', 'CityObjects': {}, 'vertices': []},
             'no Building'),
            ({'type': 'CityJSON', 'version': '2.0',
              'CityObjects': {'b1': {'type': 'Building', 'attributes': {'height': 5}, 'geometry': []}},
              'vertices': []}, 'Missing LoD0 footprint'),
            ({'type': 'CityJSON', 'version': '2.0',
              'CityObjects': {'b1': {'type': 'Building', 'attributes': {},
                                    'geometry': [{'type': 'MultiSurface', 'lod': '0',
                                                  'boundaries': [[[0, 1, 2, 3]]]}]}},
              'vertices': [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]},
             'Missing LoD2.2 mesh faces'),
            ({'type': 'CityJSON', 'version': '2.0',
              'CityObjects': {'b1': {'type': 'Building', 'attributes': {'height': 5},
                                    'geometry': [{'type': 'MultiSurface', 'lod': '0',
                                                  'boundaries': [[[0, 1, 2, 99]]]}]}},
              'vertices': [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]},
             'invalid vertex index'),
            ({'type': 'FeatureCollection',
              'features': [{'type': 'Feature', 'properties': {}, 'geometry': None}]},
             'CityJSON'),
            ({'width': 10, 'height': 10, 'buildings': []}, 'CityJSON'),
        ]
        for document, message in cases:
            with self.subTest(message=message):
                with self.assertRaisesRegex(ValueError, message):
                    cityjson_to_scene(document)

    def test_server_direct_loader_returns_urban_scene(self):
        raw = json.loads((ROOT / 'scenarios/delft_raw.json').read_text(encoding='utf-8'))
        self.assertTrue(is_cityjson_data(raw))
        scene = run_session_server.load_scene_data(raw)
        self.assertIsInstance(scene, UrbanScene)
        self.assertEqual(len(scene.buildings), 23)
        # Plain GeoJSON is not mistaken for CityJSON family data.
        geojson = json.loads((ROOT / 'scenarios/urban_sample.geojson').read_text(encoding='utf-8'))
        self.assertFalse(is_cityjson_data(geojson))
        self.assertIsInstance(run_session_server.load_scene_data(geojson), UrbanScene)
        cityjson_scene = run_session_server.load_scene_data(_mesh_document())
        self.assertIsInstance(cityjson_scene, UrbanScene)

    def test_prepare_delft_bytes_remain_pinned(self):
        scene, provenance = prepare()
        self.assertEqual(scene, (ROOT / 'scenarios/delft.json').read_bytes())
        self.assertEqual(provenance, (ROOT / 'scenarios/delft_provenance.json').read_bytes())
        self.assertEqual(hashlib.sha256(scene).hexdigest(), json.loads(provenance)['scene_sha256'])


if __name__ == '__main__':
    unittest.main()
