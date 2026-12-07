"""Shared primitive scene geometry in base_link coordinates, in meters."""
from dataclasses import dataclass
import math
import re
import xml.etree.ElementTree as ET


SCENE_DEFAULTS = {
    'reference_frame': 'base_link',
    'center_x': 0.60,
    'center_y': 0.0,
    'camera_x': 0.60,
    'camera_y': 0.0,
    'cake_diameter_m': 0.3048,
    'cake_height_m': 0.020,
    'tabletop_z': -0.0001,
    'table_size_m': [1.60, 1.0, 0.05],
    'table_center_x': 0.0,
    'table_center_y': 0.0,
    'gazebo_base_height_m': 0.30,
    'gazebo_world': 'empty',
    'show_camera': False,
    'camera_z': 0.80,
}
MODEL_NAME = 'cake_demo_scene'


@dataclass(frozen=True)
class SceneObject:
    name: str
    kind: str
    dimensions: tuple
    position: tuple
    color: tuple

    @property
    def marker_scale(self):
        if self.kind == 'box':
            return self.dimensions
        height, radius = self.dimensions
        return (radius * 2, radius * 2, height)


def scene_objects(parameters):
    p = dict(SCENE_DEFAULTS, **parameters)
    table = tuple(float(v) for v in p['table_size_m'])
    if len(table) != 3:
        raise ValueError('table_size_m must have three dimensions')
    x, y = float(p['center_x']), float(p['center_y'])
    tx, ty = float(p['table_center_x']), float(p['table_center_y'])
    top = float(p['tabletop_z'])
    diameter, height = float(p['cake_diameter_m']), float(p['cake_height_m'])
    values = (x, y, tx, ty, top, diameter, height,
              float(p['gazebo_base_height_m'])) + table
    if not all(math.isfinite(v) for v in values):
        raise ValueError('Scene coordinates and dimensions must be finite')
    if min(diameter, height, *table) <= 0:
        raise ValueError('Scene dimensions must be positive')
    return [
        SceneObject('cake_demo_table', 'box', table,
                    (tx, ty, top-table[2]/2), (0.40, 0.25, 0.12)),
        SceneObject('cake_demo_cake', 'cylinder', (height, diameter/2),
                    (x, y, top+height/2), (0.35, 0.16, 0.07)),
    ]


def camera_visuals(parameters):
    """Visual-only body and downward lens, aligned with the overhead camera TF."""
    p = dict(SCENE_DEFAULTS, **parameters)
    x, y, z = (float(p[key]) for key in ('camera_x', 'camera_y', 'camera_z'))
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError('Camera visual position must be finite')
    return [
        SceneObject('synthetic_camera_body', 'box', (0.06, 0.10, 0.04),
                    (x, y, z + 0.035), (0.12, 0.15, 0.20)),
        SceneObject('synthetic_camera_lens', 'cylinder', (0.020, 0.015),
                    (x, y, z + 0.005), (0.10, 0.45, 0.95)),
    ]


def scene_sdf(parameters):
    """Visual mirror only: MoveIt retains collision checking authority.

    The arm model is spawned base_height meters above Gazebo ground, while
    base_link is at zero in ROS TF. Apply that same offset to this model.
    """
    p = dict(SCENE_DEFAULTS, **parameters)
    if p['reference_frame'] != 'base_link':
        raise ValueError('Gazebo mirror currently requires reference_frame=base_link')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', p['gazebo_world']):
        raise ValueError('Invalid Gazebo world name')
    objects = scene_objects(p)
    if p['show_camera']:
        objects += camera_visuals(p)
    sdf = ET.Element('sdf', version='1.8')
    model = ET.SubElement(sdf, 'model', name=MODEL_NAME)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f"0 0 {float(p['gazebo_base_height_m']):.12g} 0 0 0"
    link = ET.SubElement(model, 'link', name='scene_visuals')
    ET.SubElement(link, 'pose').text = '0 0 0 0 0 0'
    for obj in objects:
        visual = ET.SubElement(link, 'visual', name=obj.name+'_visual')
        ET.SubElement(visual, 'pose').text = ' '.join(
            f'{v:.12g}' for v in obj.position) + ' 0 0 0'
        geometry = ET.SubElement(visual, 'geometry')
        if obj.kind == 'box':
            box = ET.SubElement(geometry, 'box')
            ET.SubElement(box, 'size').text = ' '.join(str(v) for v in obj.dimensions)
        else:
            height, radius = obj.dimensions
            cylinder = ET.SubElement(geometry, 'cylinder')
            ET.SubElement(cylinder, 'radius').text = str(radius)
            ET.SubElement(cylinder, 'length').text = str(height)
        material = ET.SubElement(visual, 'material')
        color = ' '.join(str(v) for v in obj.color) + ' 1'
        ET.SubElement(material, 'ambient').text = color
        ET.SubElement(material, 'diffuse').text = color
    ET.indent(sdf)
    return ET.tostring(sdf, encoding='unicode')
