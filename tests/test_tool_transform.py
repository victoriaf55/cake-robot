import math
import unittest

from cake_moveit.scripts.tool_transform import (
    compose, dispenser_transform, end_effector_target,
)


class ToolTransformTest(unittest.TestCase):
    def test_end_effector_target_reconstructs_tip_pose(self):
        fixed = dispenser_transform(
            (0.080, 0.0, 0.130), (0.0, -math.pi/2, 0.0),
            (0.00525, 0.0, 0.0))
        desired = ((0.55, -0.04, 0.022), (1.0, 0.0, 0.0, 0.0))
        actual = compose(end_effector_target(*desired, fixed), fixed)
        for got, expected in zip(actual[0], desired[0]):
            self.assertAlmostEqual(got, expected, places=12)
        # q and -q represent the same rotation.
        alignment = abs(sum(a*b for a, b in zip(actual[1], desired[1])))
        self.assertAlmostEqual(alignment, 1.0, places=12)

    def test_saved_mount_places_tip_135_25_mm_along_mount_z(self):
        translation, _ = dispenser_transform(
            (0.080, 0.0, 0.130), (0.0, -math.pi/2, 0.0),
            (0.00525, 0.0, 0.0))
        self.assertAlmostEqual(translation[0], 0.080)
        self.assertAlmostEqual(translation[1], 0.0)
        self.assertAlmostEqual(translation[2], 0.13525)


if __name__ == '__main__':
    unittest.main()
