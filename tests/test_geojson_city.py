from pathlib import Path
import unittest
from drone_swarm_sim.geojson_city import load_geojson_city, scene_from_geojson


def collection(ring=None, properties=None, geometry_type='Polygon'):
    ring = ring if ring is not None else [[-5,-10],[5,-10],[5,10],[-5,10],[-5,-10]]
    coordinates = [ring] if geometry_type == 'Polygon' else [[ring],[ [[20,0],[25,0],[25,5],[20,5],[20,0]] ]]
    return {'type':'FeatureCollection','features':[{'type':'Feature','properties':properties or {},'geometry':{'type':geometry_type,'coordinates':coordinates}}]}


class GeoJSONCityTests(unittest.TestCase):
    def test_local_normalization_and_determinism(self):
        data = collection(properties={'height':'15 m'})
        scene, meta = scene_from_geojson(data, coordinate_system='local', margin=2)
        self.assertEqual((scene.width,scene.height),(14,24))
        self.assertEqual((scene.buildings[0]['x'],scene.buildings[0]['y'],scene.buildings[0]['height']),(2,2,15))
        self.assertEqual(meta['translation_m'],[7,12])
        self.assertEqual(scene.to_json(),scene_from_geojson(data, coordinate_system='local',margin=2)[0].to_json())
        self.assertEqual(data, collection(properties={'height':'15 m'}))

    def test_levels_default_and_multipolygon(self):
        scene, meta = scene_from_geojson(collection(properties={'building:levels':'4'},geometry_type='MultiPolygon'),coordinate_system='local')
        self.assertEqual(len(scene.buildings),2)
        self.assertEqual(scene.buildings[1]['height'],12)
        self.assertEqual(meta['building_count'],2)
        self.assertEqual(scene_from_geojson(collection(),coordinate_system='local')[0].buildings[0]['height'],9)

    def test_wgs84_projection(self):
        ring = [[116,40],[116.001,40],[116.001,40.001],[116,40.001],[116,40]]
        scene,meta=scene_from_geojson(collection(ring),margin=0)
        self.assertAlmostEqual(scene.width,85.18,delta=.1)
        self.assertAlmostEqual(scene.height,111.20,delta=.1)
        self.assertEqual(meta['origin_lon_lat'],[116,40])

    def test_holes_retained_conservative_bounds(self):
        data=collection([[0,0],[10,0],[10,10],[0,10],[0,0]])
        data['features'][0]['geometry']['coordinates'].append([[2,2],[2,4],[4,4],[4,2],[2,2]])
        scene,_=scene_from_geojson(data,coordinate_system='local')
        self.assertEqual(len(scene.buildings[0]['footprint']),2)
        self.assertEqual(scene.buildings[0]['width'],10)

    def test_invalid_geometry(self):
        invalid_rings = [ [[0,0],[1,0],[1,1],[0,1]], [[0,0],[1,1],[2,2],[0,0]], [[0,0],[2,2],[0,2],[2,0],[0,0]], [[0,0],[float('nan'),0],[1,1],[0,0]], [[0,0],[True,0],[1,1],[0,0]] ]
        for ring in invalid_rings:
            with self.subTest(ring=ring),self.assertRaises(ValueError):
                scene_from_geojson(collection(ring),coordinate_system='local')
        for value in [0,-1,'bad',True,float('inf')]:
            with self.subTest(height=value),self.assertRaises(ValueError):
                scene_from_geojson(collection(properties={'height':value}),coordinate_system='local')
        with self.assertRaises(ValueError):
            scene_from_geojson({'type':'FeatureCollection','features':[]})
        with self.assertRaises(ValueError):
            scene_from_geojson(collection(), coordinate_system='unknown')

    def test_synthetic_file(self):
        path=Path(__file__).resolve().parents[1]/'scenarios'/'urban_sample.geojson'
        scene,meta=load_geojson_city(path,coordinate_system='local')
        self.assertEqual(meta['feature_count'],2)
        self.assertEqual([b['height'] for b in scene.buildings],[12,18])


if __name__ == '__main__':
    unittest.main()
