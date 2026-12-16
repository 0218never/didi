"""Optional smooth per-tick trajectory representations for the 3D session.

Smoothed curves are only an alternative continuous-motion representation between
the authoritative tick endpoints. Positions, scheduling, admission, dispatch
and path planning remain unchanged. Coordinates are voxel indices with each
voxel centre at its integer triple; the engine converts accepted curves to
world coordinates and validates them before use.

The module depends only on the standard library. Additional smoothers may be
registered by name and selected with ``--trajectory``; replay requires the same
named smoother to be registered again.
"""
from __future__ import annotations

import math
from typing import Protocol, runtime_checkable


@runtime_checkable
class TrajectorySmoother(Protocol):
    """Produces sampled continuous positions between two tick endpoints.

    ``sample`` returns ``samples`` voxel-index points ordered by tick fraction
    from ``start`` to ``end``. The first and last points must equal the tick
    endpoints exactly; a wait (``start == end``) is a constant point.
    """

    def sample(self, previous, start, end, following, *, samples: int = 16) -> list[tuple[float, float, float]]:
        ...


_trajectory_smoothers: dict[str, TrajectorySmoother] = {}


def _validate_name(name: object, kind: str) -> None:
    if not isinstance(name, str) or not name:
        raise ValueError(f"{kind} name must be a nonempty string")


def register_trajectory_smoother(name: str, smoother: TrajectorySmoother) -> None:
    """Register a trajectory smoother under a nonempty name."""
    _validate_name(name, "trajectory smoother")
    if not callable(getattr(smoother, "sample", None)):
        raise TypeError("trajectory smoother must provide a callable sample() method")
    _trajectory_smoothers[name] = smoother


def unregister_trajectory_smoother(name: str) -> None:
    if not isinstance(name, str):
        raise ValueError("Unknown trajectory smoother")
    try:
        del _trajectory_smoothers[name]
    except KeyError:
        raise ValueError("Unknown trajectory smoother") from None


def get_trajectory_smoother(name: str) -> TrajectorySmoother:
    if not isinstance(name, str) or name not in _trajectory_smoothers:
        raise ValueError("Unknown trajectory smoother")
    return _trajectory_smoothers[name]


def trajectory_smoother_names() -> list[str]:
    return list(_trajectory_smoothers)


def _sample_count(samples: object) -> int:
    if type(samples) is not int or samples < 2:
        raise ValueError("samples must be an integer of at least 2")
    return samples


def _point(point) -> tuple[float, float, float]:
    try:
        values = tuple(float(v) for v in point)
    except (TypeError, ValueError):
        raise ValueError("points must be coordinate sequences") from None
    if len(values) != 3 or any(not math.isfinite(v) for v in values):
        raise ValueError("points must be finite three-dimensional coordinates")
    return values


def _linear_sample(previous, start, end, following, *, samples=16):
    count = _sample_count(samples)
    start, end = _point(start), _point(end)
    if start == end:
        return [start] * count
    result = [start]
    for i in range(1, count - 1):
        u = i / (count - 1)
        result.append(tuple(start[k] + (end[k] - start[k]) * u for k in range(3)))
    result.append(end)
    return result


def _catmull_rom_sample(previous, start, end, following, *, samples=16):
    count = _sample_count(samples)
    start, end = _point(start), _point(end)
    if start == end:
        return [start] * count
    p0 = None if previous is None else _point(previous)
    p3 = None if following is None else _point(following)
    # Reflected phantom endpoints keep one-sided tangents in the direction of
    # travel when there is no real previous/next route point.
    if p0 is None or p0 == start:
        p0 = tuple(2 * start[k] - end[k] for k in range(3))
    if p3 is None or p3 == end:
        p3 = tuple(2 * end[k] - start[k] for k in range(3))
    p1, p2 = start, end
    # Centripetal (alpha = 0.5) knot spacing avoids cusps and overshoot better
    # than the uniform parameterization for unevenly spaced route corners.
    t0 = 0.
    t1 = t0 + math.sqrt(math.sqrt(sum((p1[k] - p0[k]) ** 2 for k in range(3))))
    t2 = t1 + math.sqrt(math.sqrt(sum((p2[k] - p1[k]) ** 2 for k in range(3))))
    t3 = t2 + math.sqrt(math.sqrt(sum((p3[k] - p2[k]) ** 2 for k in range(3))))
    result = [start]
    for i in range(1, count - 1):
        u = i / (count - 1)
        t = t1 + u * (t2 - t1)
        a1 = tuple((t1 - t) / (t1 - t0) * p0[k] + (t - t0) / (t1 - t0) * p1[k] for k in range(3))
        a2 = tuple((t2 - t) / (t2 - t1) * p1[k] + (t - t1) / (t2 - t1) * p2[k] for k in range(3))
        a3 = tuple((t3 - t) / (t3 - t2) * p2[k] + (t - t2) / (t3 - t2) * p3[k] for k in range(3))
        b1 = tuple((t2 - t) / (t2 - t0) * a1[k] + (t - t0) / (t2 - t0) * a2[k] for k in range(3))
        b2 = tuple((t3 - t) / (t3 - t1) * a2[k] + (t - t1) / (t3 - t1) * a3[k] for k in range(3))
        result.append(tuple((t2 - t) / (t2 - t1) * b1[k] + (t - t1) / (t2 - t1) * b2[k]
                            for k in range(3)))
    result.append(end)
    return result


class _LinearTrajectorySmoother:
    def sample(self, previous, start, end, following, *, samples=16):
        return _linear_sample(previous, start, end, following, samples=samples)


class _CatmullRomTrajectorySmoother:
    def sample(self, previous, start, end, following, *, samples=16):
        return _catmull_rom_sample(previous, start, end, following, samples=samples)


register_trajectory_smoother("linear", _LinearTrajectorySmoother())
register_trajectory_smoother("catmull_rom", _CatmullRomTrajectorySmoother())
