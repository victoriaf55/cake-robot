"""Scene placement checks independent of ROS/Gazebo runtime."""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml

from cake_dispenser_control.scene_geometry import (
    MODEL_NAME, SCENE_DEFAULTS, scene_objects, scene_sdf,
)

ROOT = Path(__file__).resolve().parents[1]


class SceneGeometryTests(unittest.TestCase):
    def test_saved_preset_cake_fits_platform(self):
        p = yaml.safe_load((ROOT/'config/scene.yaml').read_text())['/**']['ros__parameters']
        table, cake = scene_objects(p)
        radius = cake.dimensions[1]
        self.assertLessEqual(abs(cake.position[0]-table.position[0])+radius,
                             table.dimensions[0]/2)
        self.assertLessEqual(abs(cake.position[1]-table.position[1])+radius,
                             table.dimensions[1]/2)
        self.assertAlmostEqual(table.position[2]+table.dimensions[2]/2, -0.0001)
        self.assertAlmostEqual(cake.position[2]-cake.dimensions[0]/2, -0.0001)
        self.assertAlmostEqual(cake.position[2]+cake.dimensions[0]/2, 0.0199)

    def test_sdf_world_offset_and_shared_geometry(self):
        objects = scene_objects({})
        root = ET.fromstring(scene_sdf({}))
        model = root.find('model')
        self.assertEqual(model.get('name'), MODEL_NAME)
        self.assertEqual(model.findtext('static'), 'true')
        offset = list(map(float, model.findtext('pose').split()))
        self.assertAlmostEqual(offset[2], .3)
        for obj in objects:
            self.assertEqual(len(model.findall("link")), 1)
            link = model.find("link[@name='scene_visuals']")
            visual_item = link.find(f"visual[@name='{obj.name}_visual']")
            pos = list(map(float, visual_item.findtext('pose').split()))
            for expected, actual in zip(obj.position, pos[:3]):
                self.assertAlmostEqual(expected, actual)
            self.assertIsNone(link.find('collision'))
            visual = visual_item.find('geometry')
            if obj.kind == 'box':
                actual = list(map(float, visual.findtext('box/size').split()))
                self.assertEqual(tuple(actual), obj.dimensions)
            else:
                self.assertAlmostEqual(float(visual.findtext('cylinder/radius')), obj.dimensions[1])
                self.assertAlmostEqual(float(visual.findtext('cylinder/length')), obj.dimensions[0])
                world_top = offset[2]+pos[2]+obj.dimensions[0]/2
                self.assertAlmostEqual(world_top, .3199)

    def test_nonzero_table_center_is_not_cake_center(self):
        table, cake = scene_objects({'table_center_x': .1, 'center_x': .6})
        self.assertEqual(table.position[0], .1)
        self.assertEqual(cake.position[0], .6)

    def test_scene_rejects_invalid_geometry(self):
        for bad in ({'cake_diameter_m': -1}, {'table_size_m': [1, 2]},
                    {'center_x': math.nan}, {'gazebo_base_height_m': math.inf}):
            with self.subTest(parameters=bad), self.assertRaises(ValueError):
                scene_objects(bad)
        with self.assertRaises(ValueError):
            scene_sdf({'reference_frame': 'unmapped_frame'})
        with self.assertRaises(ValueError):
            scene_sdf({'gazebo_world': 'invalid/world'})

    def test_demo_surface_gap_and_initial_hover(self):
        demo = yaml.safe_load((ROOT/'config/demo.yaml').read_text())
        draw = demo['dispenser_design_simulation']['ros__parameters']
        prepare = demo['dispenser_drawing_pose_test']['ros__parameters']
        p = yaml.safe_load((ROOT/'config/scene.yaml').read_text())['/**']['ros__parameters']
        self.assertAlmostEqual(draw['cake_top_z'], p['tabletop_z']+p['cake_height_m'])
        self.assertAlmostEqual(draw['center_x'], p['center_x'])
        self.assertAlmostEqual(prepare['target_x'], draw['center_x']-draw['drawing_radius_m'])
        self.assertGreater(prepare['target_z'], draw['cake_top_z']+draw['clearance_m'])
        self.assertFalse(draw['execute'])
        self.assertFalse(draw['dispense'])
        self.assertFalse(prepare['execute'])
        # One configured full circle must fit the assumed full virtual stroke.
        gain = .0001
        length = 2*math.pi*draw['drawing_radius_m']
        volume = length*math.pi*(draw['bead_diameter_m']/2)**2
        self.assertLess(volume/gain+.001, .057)


if __name__ == '__main__':
    unittest.main()
