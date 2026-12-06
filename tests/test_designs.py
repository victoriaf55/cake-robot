"""Geometry and failure sequencing checks, runnable without ROS."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/cake_moveit'))
from cake_moveit.scripts.designs import (
    DrawingArea, execute_strokes, parse_design_choice, strokes,
)


class DesignsTest(unittest.TestCase):
    def test_design_choice(self):
        self.assertEqual(parse_design_choice(' 1 '), '1')
        self.assertEqual(parse_design_choice('STAR'), '2')
        self.assertEqual(parse_design_choice('smiley'), '3')
        for value in ('n', 'quit', 'EXIT'):
            self.assertIsNone(parse_design_choice(value))
        with self.assertRaises(ValueError):
            parse_design_choice('4')

    def detection(self):
        return dict(frame_id='base_link', units='m', shape='circle',
                    center_base_m=[0.3, 0.0, 0.02], boundary_sample_count=32,
                    boundary_base_m=[[0.3 + 0.15*math.cos(i*math.pi/16),
                                      0.15*math.sin(i*math.pi/16), 0.02]
                                     for i in range(32)])

    def test_inscribed_fit_and_design_bounds(self):
        area = DrawingArea.detected(self.detection(), 0.01)
        self.assertAlmostEqual(area.radius, 0.15*math.cos(math.pi/32) - 0.01)
        for key, count in [('1', 1), ('2', 1), ('3', 4)]:
            paths = strokes(key, area)
            self.assertEqual(len(paths), count)
            for path in paths:
                for x, y, z in path:
                    self.assertLessEqual(math.hypot(x-area.x, y-area.y), area.radius+1e-12)
                    self.assertAlmostEqual(z, 0.022)

    def test_current_cv_schema(self):
        data = dict(frame_id='base_link', units='m', geometry_valid=True,
                    shape='circle', center_base_m=[0.3, 0, 0.02], radius_m=0.15)
        self.assertAlmostEqual(DrawingArea.detected(data, 0.01).radius, 0.14)
        for radius in (None, -1, float('nan')):
            with self.assertRaises(ValueError):
                DrawingArea.detected(dict(data, radius_m=radius), 0.01)
        with self.assertRaises(ValueError):
            DrawingArea.detected(dict(data, geometry_valid=False), 0.01)
        data.update(shape='rectangle', corners_base_m=[
            [0.1, -0.1, 0.02], [0.5, -0.1, 0.02],
            [0.5, 0.1, 0.02], [0.1, 0.1, 0.02]])
        self.assertAlmostEqual(DrawingArea.detected(data, 0.01).radius, 0.09)
        data['corners_base_m'][0][2] = 0.1
        with self.assertRaises(ValueError):
            DrawingArea.detected(data, 0.01)

    def test_invalid_detection(self):
        for field, value in [('frame_id', 'camera'), ('units', 'px'),
                             ('shape', 'unknown'), ('boundary_sample_count', 33),
                             ('center_base_m', [float('nan'), 0, 0]),
                             ('center_base_m', [0.3, 0, 1]),
                             ('center_base_m', [5, 0, 0.02])]:
            data = self.detection()
            data[field] = value
            with self.assertRaises(ValueError):
                DrawingArea.detected(data, 0.01)

    def test_failed_motion_stops_icing_without_lift(self):
        events = []

        def move(point, cartesian):
            events.append(('move', point))
            return point != (1, 0, 0)

        def icing(enabled):
            events.append(('icing', enabled))
            return True

        self.assertFalse(execute_strokes([[(0, 0, 0), (1, 0, 0)]], 1, move, icing))
        self.assertEqual(events[-2:], [('move', (1, 0, 0)), ('icing', False)])

    def test_lift_and_transfer_with_icing_off(self):
        enabled = False
        transfers = []

        def icing(value):
            nonlocal enabled
            enabled = value
            return True

        def move(point, cartesian):
            if point[2] == 1:
                self.assertFalse(enabled)
                transfers.append(point)
            return True

        self.assertTrue(execute_strokes(
            [[(0, 0, 0), (1, 0, 0)], [(2, 0, 0), (3, 0, 0)]], 1, move, icing))
        self.assertEqual(transfers, [(0, 0, 1), (1, 0, 1), (2, 0, 1), (3, 0, 1)])
        self.assertFalse(enabled)

    def test_failed_start_and_stop(self):
        for fail_on in (True, False):
            events = []
            calls = []

            def icing(value):
                calls.append(value)
                return len(calls) == 1 or value != fail_on

            def move(point, cartesian):
                events.append(point)
                return True

            self.assertFalse(execute_strokes([[(0, 0, 0), (1, 0, 0)]], 1, move, icing))
            self.assertEqual(calls[-1], False)
            self.assertEqual(len(events), 2 if fail_on else 3)


if __name__ == '__main__':
    unittest.main()
