"""Synchronized rest-to-rest motion for simulation grid ticks.

Limits describe this idealized simulation only and imply no physical flight
safety guarantee. Every drone uses the same normalized tick time. Grid moves
are axis aligned, although the geometry helpers also accept general segments.
"""
from __future__ import annotations

import math
from numbers import Real


MAX_EASING_SPEED = 1.875
MAX_EASING_ACCELERATION = 10 * math.sqrt(3) / 3


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{name} must be a finite real number")
    try:
        value = float(value)
    except (OverflowError, ValueError):
        raise ValueError(f"{name} must be a finite real number") from None
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite real number")
    return value


def _points(*points):
    result = []
    for point in points:
        try:
            values = []
            for x in point:
                kind = type(x)
                if kind is float:
                    if not math.isfinite(x):
                        raise ValueError("coordinate must be a finite real number")
                    values.append(x)
                elif kind is int:
                    try:
                        x = float(x)
                    except OverflowError:
                        raise ValueError("coordinate must be a finite real number") from None
                    if not math.isfinite(x):
                        raise ValueError("coordinate must be a finite real number")
                    values.append(x)
                else:
                    values.append(_finite(x, "coordinate"))
            converted = tuple(values)
        except TypeError:
            raise ValueError("points must be nonempty coordinate sequences") from None
        if not converted or (result and len(converted) != len(result[0])):
            raise ValueError("points must have equal nonzero dimensions")
        result.append(converted)
    return result


def eased_position(a, b, u):
    """Interpolate a tick with quintic easing, with u in the closed unit interval.

    Velocity and acceleration vanish at both endpoints. Concatenated ticks
    therefore have C2 continuity, including waits and right-angle turns.
    """
    a, b = _points(a, b)
    u = _finite(u, "u")
    if not 0 <= u <= 1:
        raise ValueError("u must lie in [0, 1]")
    if u == 0:
        return a
    if u == 1:
        return b
    s = u ** 3 * (10 + u * (-15 + 6 * u))
    return tuple(x if x == y else (1 - s) * x + s * y
                 for x, y in zip(a, b))


def minimum_segment_separation(a0, a1, b0, b1):
    """Return minimum synchronous Euclidean separation during a whole tick.

    Common monotone easing sweeps s through [0, 1]. Relative position is
    r(s) = r0 + s * delta, so projecting the origin onto that segment gives
    an analytical minimum, including both endpoints.
    """
    a0, a1, b0, b1 = _points(a0, a1, b0, b1)
    relative = tuple(a - b for a, b in zip(a0, b0))
    end_relative = tuple(a - b for a, b in zip(a1, b1))
    delta = tuple(b - a for a, b in zip(relative, end_relative))
    length = math.hypot(*delta)
    if length == 0:
        return math.hypot(*relative)
    direction = tuple(d / length for d in delta)
    projection = -math.fsum(r * d for r, d in zip(relative, direction))
    s = min(1.0, max(0.0, projection / length))
    return math.hypot(*((1 - s) * a + s * b
                        for a, b in zip(relative, end_relative)))


def fleet_segment_separation(starts, ends):
    """Return the minimum pair separation, or infinity for fewer than two.

    Starts and ends are corresponding ordered collections of positions.
    """
    starts, ends = list(starts), list(ends)
    if len(starts) != len(ends):
        raise ValueError("starts and ends must have equal length")
    points = _points(*(starts + ends))
    starts, ends = points[:len(starts)], points[len(starts):]
    return min((minimum_segment_separation(starts[i], ends[i], starts[j], ends[j])
                for i in range(len(starts)) for j in range(i + 1, len(starts))),
               default=math.inf)


def duration_for_limits(distance_m, max_speed_m_s, max_acceleration_m_s2):
    """Return minimum tick seconds satisfying idealized speed/acceleration limits.

    Peak speed is 1.875 * distance / duration. Peak acceleration is
    (10*sqrt(3)/3) * distance / duration**2. Zero distance needs zero time.
    """
    distance = _finite(distance_m, "distance_m")
    speed = _finite(max_speed_m_s, "max_speed_m_s")
    acceleration = _finite(max_acceleration_m_s2, "max_acceleration_m_s2")
    if distance < 0 or speed <= 0 or acceleration <= 0:
        raise ValueError("distance must be nonnegative and limits positive")
    return max(MAX_EASING_SPEED * (distance / speed),
               math.sqrt(MAX_EASING_ACCELERATION) * math.sqrt(distance) /
               math.sqrt(acceleration))
