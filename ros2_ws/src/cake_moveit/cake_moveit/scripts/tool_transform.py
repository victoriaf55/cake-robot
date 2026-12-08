"""Rigid-transform helpers for commanding a nozzle absent from MoveIt's URDF."""

import math


# Normalize a quaternion so subsequent rotations preserve lengths.
def normalize_quaternion(q):
    norm = math.sqrt(sum(value * value for value in q))
    if not math.isfinite(norm) or norm <= 0:
        raise ValueError('Quaternion must be finite and nonzero')
    return tuple(value / norm for value in q)


# Compose two quaternions using the Hamilton product.
def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz,
    )


# Invert a unit quaternion to reverse a rotation.
def quaternion_conjugate(q):
    x, y, z, w = normalize_quaternion(q)
    return (-x, -y, -z, w)


# Rotate a three-dimensional vector by a quaternion.
def rotate(q, vector):
    q = normalize_quaternion(q)
    pure = (float(vector[0]), float(vector[1]), float(vector[2]), 0.0)
    result = quaternion_multiply(
        quaternion_multiply(q, pure), quaternion_conjugate(q))
    return result[:3]


# Convert roll, pitch, and yaw angles into an XYZW quaternion.
def quaternion_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return normalize_quaternion((
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy,
        cr*cp*cy + sr*sp*sy,
    ))


def compose(first, second):
    """Compose (translation, quaternion) transforms: first * second."""
    first_t, first_q = first
    second_t, second_q = second
    offset = rotate(first_q, second_t)
    return (
        tuple(a + b for a, b in zip(first_t, offset)),
        normalize_quaternion(quaternion_multiply(first_q, second_q)),
    )


# Invert a rigid transform expressed as translation plus quaternion.
def inverse(transform):
    translation, quaternion = transform
    inverse_q = quaternion_conjugate(quaternion)
    return tuple(-v for v in rotate(inverse_q, translation)), inverse_q


def dispenser_transform(dispenser_xyz, dispenser_rpy, nozzle_xyz):
    """Return end_effector_link -> dispenser_nozzle_tip."""
    mount = (tuple(map(float, dispenser_xyz)),
             quaternion_from_rpy(*map(float, dispenser_rpy)))
    nozzle = (tuple(map(float, nozzle_xyz)),
              quaternion_from_rpy(math.pi, 0.0, 0.0))
    return compose(mount, nozzle)


def end_effector_target(tip_position, tip_orientation, ee_to_tip):
    """Convert a desired base->tip pose into a base->end-effector pose."""
    return compose(
        (tuple(map(float, tip_position)),
         normalize_quaternion(tuple(map(float, tip_orientation)))),
        inverse(ee_to_tip),
    )
