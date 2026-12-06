"""ROS-independent displacement-to-volume and closed bead geometry, in SI units."""
import math


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def mul(a, k):
    return tuple(x * k for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2],
            a[0]*b[1]-a[1]*b[0])


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    length = norm(a)
    if length < 1e-12:
        raise ValueError('Cannot normalize a zero vector')
    return mul(a, 1.0 / length)


def nozzle_axes(q):
    """World directions of nozzle-local X and Y; quaternion order XYZW."""
    x, y, z, w = q
    size = math.sqrt(sum(t*t for t in q))
    if size < 1e-12:
        raise ValueError('Zero quaternion')
    x, y, z, w = (t/size for t in q)
    return ((1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)),
            (2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x)))


class FlowEstimator:
    """Count positive plate travel; retraction and stream resets produce no flow.

    effective_area is volume per displacement, m3/m. It is an empirical gain,
    not a claim that the bag behaves like a rigid piston.
    """
    def __init__(self, effective_area, stroke, max_speed, timeout):
        values = (effective_area, stroke, max_speed, timeout)
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('Flow model parameters must be finite and positive')
        self.area, self.stroke, self.max_speed, self.timeout = values
        self.previous = None
        self.total = 0.0
        self.rejected = 0

    def update(self, position, stamp, enabled=True):
        if not (math.isfinite(position) and math.isfinite(stamp)
                and 0 <= position <= self.stroke):
            self.rejected += 1
            self.previous = None
            return 0.0, 0.0
        previous = self.previous
        self.previous = (position, stamp)
        if previous is None:
            return 0.0, 0.0
        dx, dt = position-previous[0], stamp-previous[1]
        if dt <= 0 or dt > self.timeout:
            self.rejected += 1
            return 0.0, 0.0
        if abs(dx) > self.max_speed * dt * 1.1 + 1e-8:
            self.rejected += 1
            return 0.0, 0.0
        volume = max(0.0, dx) * self.area if enabled else 0.0
        self.total += volume
        return volume, volume / dt


def profile(shape='round', samples=24, star_points=6, inner_ratio=0.6):
    """Return a CCW polygon normalized to area 1."""
    if shape not in ('round', 'star'):
        raise ValueError('Profile must be round or star')
    if samples < 8 or star_points < 3 or not 0 < inner_ratio <= 1:
        raise ValueError('Invalid profile parameters')
    count = samples if shape == 'round' else star_points * 2
    result = []
    for i in range(count):
        angle = 2 * math.pi * i / count
        radius = inner_ratio if shape == 'star' and i % 2 else 1.0
        result.append((radius * math.cos(angle), radius * math.sin(angle)))
    area = 0.5 * sum(result[i][0]*result[(i+1) % count][1]
                     - result[(i+1) % count][0]*result[i][1]
                     for i in range(count))
    return [(x/math.sqrt(area), y/math.sqrt(area)) for x, y in result]


def bead_triangles(start, end, quaternion, volume, polygon):
    """Closed straight prism, exact volume, profile normal to travel tangent.

    Nozzle X projected onto the normal plane sets the profile roll; nozzle Y
    is used when X is parallel to travel. This is a geometric deposition proxy,
    not a fluid prediction. Separate capped prisms may overlap at bends.
    """
    distance = norm(sub(end, start))
    if distance < 1e-9 or not math.isfinite(volume) or volume <= 0:
        raise ValueError('Bead needs positive length and volume')
    tangent = unit(sub(end, start))
    nx, ny = nozzle_axes(quaternion)
    u = sub(nx, mul(tangent, dot(nx, tangent)))
    if norm(u) < 1e-6:
        u = sub(ny, mul(tangent, dot(ny, tangent)))
    u = unit(u)
    v = unit(cross(tangent, u))
    scale = math.sqrt(volume / distance)
    offsets = [mul(add(mul(u, x), mul(v, y)), scale) for x, y in polygon]
    a = [add(start, o) for o in offsets]
    b = [add(end, o) for o in offsets]
    triangles = []
    for i in range(len(a)):
        j = (i + 1) % len(a)
        triangles.extend((a[i], a[j], b[j], a[i], b[j], b[i]))
        triangles.extend((start, a[j], a[i], end, b[i], b[j]))
    return triangles


def blob_diameters(volume, aspect=0.5):
    """Volume-matched ellipsoid; aspect is height/width, no surface physics."""
    if volume <= 0 or aspect <= 0:
        raise ValueError('Positive volume and aspect required')
    radius = (3*volume/(4*math.pi*aspect)) ** (1/3)
    return (2*radius, 2*radius, 2*radius*aspect)
