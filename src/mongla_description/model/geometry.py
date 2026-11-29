"""Geometry primitives for the description generator (SI, right-handed frames).

A shaft axis is a geometric line. Its positive-force direction and position
along that line are separate inputs, never inferred by these functions.
"""

from math import hypot, isfinite


def _vector(values, size):
    result = tuple(float(v) for v in values)
    if len(result) != size or not all(isfinite(v) for v in result):
        raise ValueError(f"expected {size} finite entries")
    return result


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    x, y, z = a
    u, v, w = b
    return (y*w - z*v, z*u - x*w, x*v - y*u)


def unit_axis(direction):
    d = _vector(direction, 3)
    length = hypot(*d)
    if length == 0.0 or not isfinite(length):
        raise ValueError("shaft direction must have finite nonzero length")
    return tuple(v / length for v in d)


def transform_shaft(transform, point_m, axis):
    """Map a part-local shaft into assembly space using one row-major pose."""
    t = _vector(transform, 16)
    p = _vector(point_m, 3)
    d = unit_axis(axis)
    r = (t[0:3], t[4:7], t[8:11])
    tolerance = 1e-8
    if max(abs(a - b) for a, b in zip(t[12:], (0, 0, 0, 1))) > tolerance:
        raise ValueError("expected homogeneous transform, row-major")
    if (any(abs(_dot(r[i], r[j]) - (i == j)) > tolerance
            for i in range(3) for j in range(3))
            or abs(_dot(_cross(r[0], r[1]), r[2]) - 1) > tolerance):
        raise ValueError("expected a proper rotation; reflect the part geometry first")
    return (tuple(_dot(row, p) + t[4*i+3] for i, row in enumerate(r)),
            unit_axis(tuple(_dot(row, d) for row in r)))


def unit_wrench(shaft_point_m, positive_force_axis, reference_m=(0, 0, 0)):
    """Return (N, N·m) for +1 N thrust at the specified line of action."""
    p = _vector(shaft_point_m, 3)
    origin = _vector(reference_m, 3)
    d = unit_axis(positive_force_axis)
    arm = tuple(pi - oi for pi, oi in zip(p, origin))
    return d + _cross(arm, d)
