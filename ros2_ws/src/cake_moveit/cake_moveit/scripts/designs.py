"""ROS-independent cake fitting, design generation, and stroke execution."""

import argparse
import json
import math
from dataclasses import dataclass

from cake_moveit.scripts.cake_coordinates import CakeGeometry

DESIGNS = {'1': 'circle', '2': 'star', '3': 'smiley'}


def parse_design_choice(value):
    """Map a terminal choice to a design key, or None for an exit request."""
    value = value.strip().lower()
    if value in ('n', 'q', 'quit', 'exit'):
        return None
    if value in DESIGNS:
        return value
    if value in DESIGNS.values():
        return next(key for key, name in DESIGNS.items() if name == value)
    raise ValueError('Enter 1 (circle), 2 (star), 3 (smiley), or n (exit).')


@dataclass(frozen=True)
class DrawingArea:
    """A horizontal disk contained in the cake footprint, in base_link meters."""

    x: float
    y: float
    top_z: float
    radius: float

    # Validate the fitted disk before any design uses it for arm targets.
    def __post_init__(self):
        if not all(math.isfinite(v) for v in vars(self).values()):
            raise ValueError('Drawing area must be finite')
        if self.radius <= 0:
            raise ValueError('Cake has no usable drawing area after inset')

    @classmethod
    def configured(cls, geometry):
        """Use explicit simulation geometry without a camera."""
        return cls(geometry.center_x, geometry.center_y,
                   geometry.tabletop_z + geometry.cake_height,
                   geometry.diameter / 2 - geometry.inset)

    @classmethod
    def detected(cls, result, inset, flatness=0.01):
        """Fit an inscribed disk to a convex cake's measured boundary hull.

        Accept metric radius/corners and legacy sampled boundaries. Available
        boundary heights are checked; radius-only circles assume a level cake.
        """
        if not isinstance(result, dict):
            raise ValueError('Detection must be a JSON object')
        if result.get('frame_id') != 'base_link' or result.get('units') != 'm':
            raise ValueError('Detection must use base_link meters')
        if result.get('shape') not in ('circle', 'rectangle'):
            raise ValueError('Only convex circle/rectangle cakes are supported')
        if not math.isfinite(inset) or inset < 0:
            raise ValueError('Inset must be finite and nonnegative')
        center = result.get('center_base_m')
        if (not isinstance(center, (list, tuple)) or len(center) != 3
                or not all(isinstance(v, (int, float)) and math.isfinite(v)
                           for v in center)):
            raise ValueError('Need a finite metric center')
        if 'geometry_valid' in result:
            if result['geometry_valid'] is not True:
                raise ValueError(result.get('reason', 'CV geometry is invalid'))
            if result['shape'] == 'circle':
                radius = result.get('radius_m')
                if (not isinstance(radius, (int, float))
                        or not math.isfinite(radius) or radius <= 0):
                    raise ValueError('Need a finite positive metric radius')
                # This schema provides no rim heights; horizontal cake is assumed.
                return cls(*center, radius - inset)
            boundary = result.get('corners_base_m')
            if not isinstance(boundary, list) or len(boundary) != 4:
                raise ValueError('Need four metric rectangle corners')
        else:
            # Accept saved detections from the earlier boundary-sampling node.
            boundary = result.get('boundary_base_m', [])
            if len(boundary) < 8:
                raise ValueError('Need at least eight boundary points')
            if len(boundary) != result.get('boundary_sample_count'):
                raise ValueError('Incomplete boundary depth mapping')
        points = [center] + boundary
        if any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in points):
            raise ValueError('Invalid metric coordinates')
        if max(p[2] for p in points) - min(p[2] for p in points) > flatness:
            raise ValueError('Cake must be horizontal within 10 mm')
        # Monotone-chain convex hull in XY, counterclockwise.
        xy = sorted(set((p[0], p[1]) for p in boundary))

        # Return the signed 2-D area used by the convex-hull algorithm.
        def cross(a, b, c):
            return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])

        # Build one monotone half of the convex boundary.
        def half(vertices):
            hull = []
            # Remove inward turns so the retained vertices remain convex.
            for p in vertices:
                while len(hull) >= 2 and cross(hull[-2], hull[-1], p) <= 0:
                    hull.pop()
                hull.append(p)
            return hull[:-1]

        hull = half(xy) + half(list(reversed(xy)))
        if len(hull) < 3:
            raise ValueError('Degenerate boundary')
        distances = [cross(a, b, center) / math.dist(a, b)
                     for a, b in zip(hull, hull[1:] + hull[:1])]
        return cls(center[0], center[1], center[2], min(distances) - inset)


def strokes(design, area, gap=0.002, segments=180):
    """Return separate nozzle-tip strokes; all fit inside the drawing disk."""
    design = DESIGNS.get(design, design)
    if segments < 12 or not math.isfinite(gap) or gap < 0:
        raise ValueError('Need at least 12 segments and a finite nonnegative gap')

    # Sample a circular arc in normalized design coordinates.
    def arc(cx, cy, radius, start, sweep, count):
        return [(cx + radius * math.cos(start + sweep*i/count),
                 cy + radius * math.sin(start + sweep*i/count))
                for i in range(count + 1)]

    if design == 'circle':
        paths = [arc(0, 0, 1, math.pi, 2*math.pi, segments)]
        paths[0][-1] = paths[0][0]
    elif design == 'star':
        star = [((1 if i % 2 == 0 else 0.45) * math.cos(math.pi/2 + i*math.pi/5),
                 (1 if i % 2 == 0 else 0.45) * math.sin(math.pi/2 + i*math.pi/5))
                for i in range(10)]
        paths = [star + star[:1]]
    elif design == 'smiley':
        paths = [arc(0, 0, 1, math.pi, 2*math.pi, segments),
                 arc(-0.32, 0.30, 0.09, 0, 2*math.pi, max(12, segments//8)),
                 arc(0.32, 0.30, 0.09, 0, 2*math.pi, max(12, segments//8)),
                 arc(0, 0, 0.55, math.pi, math.pi, segments//2)]
    else:
        raise ValueError(f'Unknown design: {design}')
    # Scale and translate normalized points into base_link coordinates.
    return [[(area.x + area.radius*x, area.y + area.radius*y, area.top_z + gap)
             for x, y in path] for path in paths]


def execute_strokes(paths, hover_z, move, icing):
    """Execute tip targets; stop icing before every lift, transfer, or failure.

    move(point, cartesian) and icing(enabled) return success booleans.
    No recovery motion is attempted after a failed segment.
    """
    if not icing(False):
        return False
    # Execute each disconnected stroke with icing-off transfers between them.
    for index, path in enumerate(paths):
        start = path[0]
        if not move((start[0], start[1], hover_z), index != 0):
            return False
        if not move(start, True):
            return False
        success = False
        stopped = False
        try:
            if icing(True):
                success = all(move(point, True) for point in path[1:])
        finally:
            stopped = icing(False)
        if not success or not stopped:
            return False
        end = path[-1]
        if not move((end[0], end[1], hover_z), True):
            return False
    return True


def main():
    """Preview any design as JSON without ROS."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('design', choices=list(DESIGNS) + list(DESIGNS.values()))
    parser.add_argument('--detection', help='Saved metric /cake_detection/result JSON')
    # Expose each geometry field as a command-line preview option.
    for name, value in vars(CakeGeometry()).items():
        parser.add_argument('--' + name.replace('_', '-'), default=value,
                            type=int if name == 'segments' else float)
    args = vars(parser.parse_args())
    design, detection = args.pop('design'), args.pop('detection')
    # Use CV geometry when supplied; otherwise preview configured geometry.
    try:
        geometry = CakeGeometry(**args)
        if detection:
            with open(detection) as stream:
                area = DrawingArea.detected(json.load(stream), geometry.inset)
        else:
            area = DrawingArea.configured(geometry)
        print(json.dumps({'frame_id': 'base_link', 'units': 'm',
                          'area': vars(area), 'tip_strokes': strokes(
                              design, area, geometry.nozzle_gap, geometry.segments)}, indent=2))
    except (ValueError, TypeError, OSError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
