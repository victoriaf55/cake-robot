"""Timestamp alignment and volume accounting tests; no ROS required."""
import math
import unittest
from cake_dispenser_control.stamped_volume import StampedVolumeHistory


class StampedVolumeTests(unittest.TestCase):
    def test_interpolation(self):
        h = StampedVolumeHistory(0.0001, 0.057)
        h.append(1.0, 0.0)
        h.append(1.1, 0.0004)
        self.assertAlmostEqual(h.at(1.05), 2e-8, delta=1e-15)
        self.assertAlmostEqual(h.at(1.1), 4e-8, delta=1e-15)

    def test_no_extrapolation(self):
        h = StampedVolumeHistory(0.0001, 0.057)
        h.append(1.0, 0.0)
        h.append(1.1, 0.0004)
        self.assertIsNone(h.at(0.99))
        self.assertIsNone(h.at(1.11))

    def test_duplicate_timestamp_ignored(self):
        h = StampedVolumeHistory(0.0001, 0.057)
        h.append(1.0, 0.0)
        self.assertFalse(h.append(1.0, 0.00001))
        h.append(1.1, 0.0004)
        self.assertAlmostEqual(h.total, 4e-8, delta=1e-15)

    def test_retraction_does_not_remove_material(self):
        h = StampedVolumeHistory(0.0001, 0.057)
        h.append(1.0, 0.001)
        h.append(1.1, 0.0006)
        self.assertEqual(h.total, 0)
        h.append(1.2, 0.001)
        self.assertAlmostEqual(h.total, 4e-8, delta=1e-15)

    def test_discontinuity_breaks_history(self):
        h = StampedVolumeHistory(0.0001, 0.057)
        h.append(1.0, 0.0)
        h.append(1.1, 0.02)
        self.assertEqual(h.generation, 1)
        self.assertIsNone(h.at(1.05))
        self.assertEqual(h.total, 0)

    def test_clock_reset_and_gap(self):
        h = StampedVolumeHistory(0.0001, 0.057)
        h.append(3.0, 0.0)
        h.append(2.0, 0.001)
        h.append(4.0, 0.002)
        self.assertEqual(h.generation, 2)
        self.assertEqual(h.total, 0)

    def test_invalid_and_tiny_stop_error(self):
        h = StampedVolumeHistory(0.0001, 0.057)
        self.assertFalse(h.append(1.0, math.nan))
        self.assertTrue(h.append(1.1, -0.000001))
        self.assertEqual(h.total, 0)
        self.assertEqual(h.previous[1], 0)

    def test_constant_bead_with_asynchronous_arrival(self):
        h = StampedVolumeHistory(0.0001, 0.057)
        target_area = math.pi*(0.003/2)**2
        speed = 0.006
        # Plate input at 1 kHz. A rendering timer can receive the SAME 20 Hz
        # pose twice; sample each pose timestamp once, not at arrival time.
        for i in range(1001):
            t = i/1000
            h.append(t, target_area*speed*t/h.area)
        last_stamp = None
        previous_volume = None
        areas = []
        for t in [i/20 for i in range(21) for repeat in range(2)]:
            if t == last_stamp:
                continue
            v = h.at(t)
            if last_stamp is not None:
                areas.append((v-previous_volume)/(speed*(t-last_stamp)))
            last_stamp, previous_volume = t, v
        self.assertEqual(len(areas), 20)
        for area in areas:
            self.assertAlmostEqual(area, target_area, delta=1e-15)
        self.assertAlmostEqual(h.total, target_area*speed, delta=1e-15)


if __name__ == '__main__':
    unittest.main()
