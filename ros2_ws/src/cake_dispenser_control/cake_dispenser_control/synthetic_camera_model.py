"""ROS-independent overhead RGB-D cake image generator."""

import numpy as np


def render_overhead_rgbd(width, height, fx, fy, cake_radius, camera_z,
                         cake_top_z, tabletop_z, cx=None, cy=None):
    """Return RGB and millimetre-depth arrays for a centered round cake."""
    values = (width, height, fx, fy, cake_radius, camera_z,
              cake_top_z, tabletop_z)
    if (width <= 0 or height <= 0 or fx <= 0 or fy <= 0
            or cake_radius <= 0 or camera_z <= cake_top_z
            or cake_top_z < tabletop_z):
        raise ValueError(f"Invalid synthetic camera geometry: {values}")
    cx = (width - 1) / 2 if cx is None else float(cx)
    cy = (height - 1) / 2 if cy is None else float(cy)
    cake_depth = camera_z - cake_top_z
    table_depth = camera_z - tabletop_z
    radius_x = fx * cake_radius / cake_depth
    radius_y = fy * cake_radius / cake_depth
    yy, xx = np.ogrid[:height, :width]
    mask = ((xx - cx) / radius_x) ** 2 + ((yy - cy) / radius_y) ** 2 <= 1
    rgb = np.empty((height, width, 3), dtype=np.uint8)
    rgb[:] = (210, 210, 210)
    rgb[mask] = (155, 82, 38)
    depth = np.full((height, width), round(table_depth * 1000), dtype=np.uint16)
    depth[mask] = round(cake_depth * 1000)
    return rgb, depth
