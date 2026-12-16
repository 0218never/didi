import unittest
from drone_swarm_sim.urban import UrbanScene, demo_urban_scene, interpolate_polyline, scene_from_grid


class UrbanTests(unittest.TestCase):
    def test_demo_bounds_and_determinism(self):
        a = demo_urban_scene()
        self.assertEqual(a.to_json(), demo_urban_scene().to_json())
        self.assertEqual(UrbanScene.from_dict(a.to_dict()).to_dict(), a.to_dict())

    def test_custom_demo_scaling(self):
        a, b = demo_urban_scene(), demo_urban_scene(10, 7)
        self.assertEqual(b.buildings[0]['width'], a.buildings[0]['width']/2)
        self.assertEqual(b.buildings[0]['height'], a.buildings[0]['height'])
        self.assertEqual(b.pads[1]['x'], 9.75)
        self.assertEqual(b.corridors[0]['points'][1], [10,3,5])
        demo_urban_scene(0.1,0.2)
        for dimensions in [(0,1),(-1,1),(True,1),(float('nan'),1)]:
            with self.assertRaises(ValueError):
                demo_urban_scene(*dimensions)

    def test_interpolation_clamped_no_overshoot(self):
        pts = [[0,0,0],[2,0,1],[2,2,2]]
        self.assertEqual(interpolate_polyline(pts,-1), [0.0,0.0,0.0])
        self.assertEqual(interpolate_polyline(pts,2), [2.0,2.0,2.0])
        self.assertEqual(interpolate_polyline(pts,.5), [2.0,0.0,1.0])

    def test_grid_scene(self):
        scene = scene_from_grid([[1,0],[0,2]])
        self.assertEqual(len(scene.buildings),2)
        self.assertEqual(scene.width,2)


if __name__ == '__main__':
    unittest.main()
