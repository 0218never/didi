"""Optional modular kinematics/dynamics-limit guards for the 3D session.

Models are selected by name from a small registry; the default ``"none"`` model
adds no checks and leaves every existing behavior unchanged. The built-in
``"limits"`` model is a lightweight, conservative *tangential* guard over a
world-space path polyline: it computes the polyline length and verifies that the
quintic rest-to-rest profile implied by ``motion.duration_for_limits`` fits in
the available tick duration. It is not a full rigid-body dynamics model:
curvature, attitude, thrust, drag, payload and energy effects are future work.

The module depends only on the standard library, plus the shared motion math.
"""
from __future__ import annotations

import math
from typing import Protocol, runtime_checkable

from .motion import duration_for_limits


@runtime_checkable
class DynamicsModel(Protocol):
    """Checks whether a tick's world-space motion path respects the limits.

    ``check`` receives the world-coordinate path polyline (sampled points,
    including single-point stationary paths) and the available tick duration in
    seconds. It returns ``True`` when the path is acceptable under the given
    speed/acceleration limits. Malformed paths should raise ``ValueError``.
    """

    def check(self, path, *, duration_s, max_speed_m_s, max_acceleration_m_s2) -> bool:
        ...


_dynamics_models: dict[str, DynamicsModel] = {}

# Required duration is compared to the available tick with a small tolerance so
# an exactly nominal configuration is never rejected by floating-point noise.
_DURATION_TOLERANCE_S = 1e-9


def _validate_name(name: object, kind: str) -> None:
    if not isinstance(name, str) or not name:
        raise ValueError(f"{kind} name must be a nonempty string")


def register_dynamics_model(name: str, model: DynamicsModel) -> None:
    """Register a dynamics model under a nonempty name."""
    _validate_name(name, "dynamics model")
    if not callable(getattr(model, "check", None)):
        raise TypeError("dynamics model must provide a callable check() method")
    _dynamics_models[name] = model


def unregister_dynamics_model(name: str) -> None:
    if not isinstance(name, str):
        raise ValueError("Unknown dynamics model")
    try:
        del _dynamics_models[name]
    except KeyError:
        raise ValueError("Unknown dynamics model") from None


def get_dynamics_model(name: str) -> DynamicsModel:
    if not isinstance(name, str) or name not in _dynamics_models:
        raise ValueError("Unknown dynamics model")
    return _dynamics_models[name]


def dynamics_model_names() -> list[str]:
    return list(_dynamics_models)


def _point(point) -> tuple[float, float, float]:
    try:
        values = tuple(float(v) for v in point)
    except (TypeError, ValueError):
        raise ValueError("points must be coordinate sequences") from None
    if len(values) != 3 or any(not math.isfinite(v) for v in values):
        raise ValueError("points must be finite three-dimensional coordinates")
    return values


def _path_points(path) -> list[tuple[float, float, float]]:
    if isinstance(path, (str, bytes)):
        raise ValueError("path must be a nonempty sequence of points")
    try:
        points = list(path)
    except TypeError:
        raise ValueError("path must be a nonempty sequence of points") from None
    if not points:
        raise ValueError("path must be a nonempty sequence of points")
    return [_point(point) for point in points]


def path_length(path) -> float:
    """Return the Euclidean length of a nonempty world-space path polyline."""
    points = _path_points(path)
    return math.fsum(math.sqrt(sum((b[k] - a[k]) ** 2 for k in range(3)))
                     for a, b in zip(points, points[1:]))


def _nonnegative_finite(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite nonnegative real number")
    value = float(value)
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"{name} must be a finite nonnegative real number")
    return value


class _NoneDynamicsModel:
    """Default model: accepts every path without extra checks or control."""

    def check(self, path, *, duration_s, max_speed_m_s, max_acceleration_m_s2):
        return True


class _LimitsDynamicsModel:
    """Conservative tangential speed/acceleration limit guard.

    Peak speed is ``1.875 * length / duration`` and peak acceleration is
    ``(10*sqrt(3)/3) * length / duration**2`` for the quintic rest-to-rest
    profile implemented by :mod:`drone_swarm_sim.motion`. Rather than duplicate
    that math, the model asks :func:`motion.duration_for_limits` for the minimum
    feasible tick and compares it with the available tick duration. The check is
    therefore a conservative tangential limit guard, not a rigid-body model; it
    ignores curvature and attitude effects.
    """

    def check(self, path, *, duration_s, max_speed_m_s, max_acceleration_m_s2):
        length = path_length(path)
        duration = _nonnegative_finite(duration_s, "duration_s")
        required = duration_for_limits(length, max_speed_m_s, max_acceleration_m_s2)
        return required <= duration + _DURATION_TOLERANCE_S


register_dynamics_model("none", _NoneDynamicsModel())
register_dynamics_model("limits", _LimitsDynamicsModel())
