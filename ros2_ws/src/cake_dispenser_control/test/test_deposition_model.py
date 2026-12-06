"""Numerical tests runnable with the Python standard library, without ROS."""
import math
import unittest
from cake_dispenser_control.deposition_model import (
    FlowEstimator, bead_triangles, blob_diameters, profile, dot, cross, sub,
    nozzle_axes,
)


def signed_volume(points):
    origin = points[0]
    return sum(dot(sub(points[i], origin),
                   cross(sub(points[i+1], origin), sub(points[i+2], origin)))/6
               for i in range(0, len(points), 3))


class DepositionTests(unittest.TestCase):
    def test_flow_units_and_retraction(self):
        f = FlowEstimator(0.0001, 0.057, 0.005, 0.5)
        self.assertEqual(f.update(0, 1), (0, 0))
        volume, rate = f.update(0.0004, 1.1)
        self.assertAlmostEqual(volume, 4e-8, delta=1e-15)
        self.assertAlmostEqual(rate, 4e-7, delta=1e-15)
        self.assertEqual(f.update(0.0002, 1.2), (0, 0))
        self.assertAlmostEqual(f.total, 4e-8, delta=1e-15)

    def test_clock_and_gap_resets(self):
        for bad_stamp in (1.0, 0.5, 2.0):
            with self.subTest(stamp=bad_stamp):
                f = FlowEstimator(0.0001, 0.057, 0.005, 0.5)
                f.update(0, 1)
                self.assertEqual(f.update(0.001, bad_stamp), (0, 0))
                self.assertEqual(f.total, 0)

    def test_restart_and_impossible_jump(self):
        f = FlowEstimator(0.0001, 0.057, 0.005, 0.5)
        f.update(0.04, 1)
        self.assertEqual(f.update(0, 1.02), (0, 0))
        self.assertAlmostEqual(f.update(0.00008, 1.04)[0], 8e-9, delta=1e-15)
        self.assertEqual(f.rejected, 1)

    def test_invalid_positions(self):
        for bad in (math.nan, math.inf, -0.001, 0.06):
            with self.subTest(position=bad):
                f = FlowEstimator(0.0001, 0.057, 0.005, 0.5)
                f.update(0, 1)
                self.assertEqual(f.update(bad, 1.1), (0, 0))
                self.assertEqual(f.total, 0)

    def test_closed_mesh_volume_and_edges(self):
        for shape in ('round', 'star'):
            for delta in ((0.01, 0, 0), (0, 0, 0.02), (0.01, 0.02, 0.03)):
                with self.subTest(shape=shape, delta=delta):
                    start = (1, 2, 3)
                    end = tuple(start[i]+delta[i] for i in range(3))
                    triangles = bead_triangles(start, end, (0, 0, 0, 1),
                                               2e-8, profile(shape))
                    self.assertAlmostEqual(signed_volume(triangles), 2e-8, delta=1e-15)
                    edges = {}
                    for i in range(0, len(triangles), 3):
                        tri = triangles[i:i+3]
                        for a, b in zip(tri, tri[1:]+tri[:1]):
                            key = tuple(sorted((a, b)))
                            edges[key] = edges.get(key, 0)+1
                    self.assertEqual(set(edges.values()), {2})

    def test_thickness_scales_with_flow_and_speed(self):
        p = profile()
        args = ((0, 0, 0), (0, 0, 0.01), (0, 0, 0, 1))
        small = bead_triangles(*args, 1e-8, p)
        large = bead_triangles(*args, 4e-8, p)
        fast = bead_triangles((0, 0, 0), (0, 0, 0.04), (0, 0, 0, 1), 1e-8, p)
        extent = lambda mesh: max(v[0] for v in mesh)-min(v[0] for v in mesh)
        self.assertAlmostEqual(extent(large), 2*extent(small))
        self.assertAlmostEqual(extent(fast), extent(small)/2)

    def test_stationary_dot_volume(self):
        d = blob_diameters(3e-8)
        self.assertAlmostEqual(math.pi/6*d[0]*d[1]*d[2], 3e-8, delta=1e-15)

    def test_quaternion_rotates_profile_axes(self):
        nx, ny = nozzle_axes((0, 0, math.sqrt(0.5), math.sqrt(0.5)))
        for a, b in zip(nx+ny, (0, 1, 0, -1, 0, 0)):
            self.assertAlmostEqual(a, b)

    def test_zero_length_rejected(self):
        with self.assertRaises(ValueError):
            bead_triangles((0, 0, 0), (0, 0, 0), (0, 0, 0, 1), 1e-8, profile())

    def test_parameter_validation(self):
        with self.assertRaises(ValueError):
            FlowEstimator(-1, 0.057, 0.005, 0.5)
        with self.assertRaises(ValueError):
            profile('unknown')


if __name__ == '__main__':
    unittest.main()
