import numpy as np

from cake_dispenser_control.synthetic_camera_model import render_overhead_rgbd


def test_round_cake_has_expected_color_depth_and_projected_radius():
    rgb, depth = render_overhead_rgbd(
        640, 480, 600.0, 600.0, 0.15, 0.80, 0.02, 0.0)
    assert rgb.shape == (480, 640, 3)
    assert depth.shape == (480, 640)
    assert rgb.dtype == np.uint8
    assert depth.dtype == np.uint16
    assert tuple(rgb[240, 320]) == (155, 82, 38)
    assert depth[240, 320] == 780
    assert tuple(rgb[0, 0]) == (210, 210, 210)
    assert depth[0, 0] == 800
    center_row = depth[240]
    cake_pixels = np.flatnonzero(center_row == 780)
    measured_radius = (cake_pixels[-1] - cake_pixels[0] + 1) / 2
    assert abs(measured_radius - 600.0 * 0.15 / 0.78) < 1.0
