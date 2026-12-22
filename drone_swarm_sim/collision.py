"""Continuous world-space collision layer used by the continuous 3D engine.

The legacy voxel session still plans and guards motion on the voxel grid.  This
module provides a separate, conservative continuous occupancy query layer that
operates in world metres.  Buildings are represented by the same axis-aligned
bounding boxes used by the voxel planner (expanded by a clearance), not by
their original meshes or footprint polygons.  Dynamic obstacles can be either
legacy voxel cells converted to world-space AABBs or explicit world-coordinate
AABBs (``{"id": ..., "min": [x, y, z], "max": [x, y, z]}``), always expanded by
the same clearance as buildings.

``ContinuousSceneMap`` supports an active set of world-space AABBs through
``set_dynamic_obstacles``.  The continuous planner
(:mod:`drone_swarm_sim.continuous_planner`) uses the same query layer for its
static roadmap and rebuilds that roadmap when the active AABB set changes.
"""
from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Iterable, Sequence


_TOLERANCE_M = 1e-9
_COLLISION_MODELS = ("voxel", "continuous")


def collision_model_names() -> list[str]:
    """Return the supported session collision model names."""
    return list(_COLLISION_MODELS)


def _finite_number(value, label: str) -> float:
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(float(value))):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


def _point(value, label: str = "point") -> tuple[float, float, float]:
    if isinstance(value, (str, bytes)):
        raise ValueError(f"{label} must be a three-dimensional coordinate sequence")
    try:
        coordinates = list(value)
    except TypeError:
        raise ValueError(
            f"{label} must be a three-dimensional coordinate sequence") from None
    if len(coordinates) != 3:
        raise ValueError(f"{label} must contain exactly three coordinates")
    if any(isinstance(v, bool) or not isinstance(v, (int, float))
           or not math.isfinite(float(v)) for v in coordinates):
        raise ValueError(f"{label} must contain finite three-dimensional coordinates")
    return (float(coordinates[0]), float(coordinates[1]), float(coordinates[2]))


def parse_world_aabb(value, *, label: str = "obstacle"):
    """Validate a world-space AABB mapping and return normalized bounds.

    The accepted format is ``{"min": [x, y, z], "max": [x, y, z]}`` with any
    additional keys (such as ``id``) ignored by this helper.  Both corners must
    be finite three-dimensional coordinates and every minimum must be strictly
    below its maximum (non-empty box).  ``ValueError`` is raised otherwise.
    Scene-bound checks are left to the caller.
    """
    if not isinstance(value, Mapping):
        raise ValueError(f"{label} must be a mapping with 'min' and 'max'")
    if "min" not in value or "max" not in value:
        raise ValueError(f"{label} must provide both 'min' and 'max'")
    low = _point(value["min"], f"{label} min")
    high = _point(value["max"], f"{label} max")
    if any(not low[axis] < high[axis] for axis in range(3)):
        raise ValueError(f"{label} must have min < max on all three axes")
    return low, high


def world_aabb_contains_point(low, high, point, clearance_m: float = 0.0) -> bool:
    """Whether ``point`` touches/enters an AABB expanded by ``clearance_m``.

    ``low``/``high`` are world-coordinate triples as returned by
    :func:`parse_world_aabb`.  Touching the expanded boundary counts as
    occupied, matching :meth:`ContinuousSceneMap.is_point_free`.
    """
    c = float(clearance_m)
    return (low[0] - c - _TOLERANCE_M <= point[0] <= high[0] + c + _TOLERANCE_M
            and low[1] - c - _TOLERANCE_M <= point[1] <= high[1] + c + _TOLERANCE_M
            and low[2] - c - _TOLERANCE_M <= point[2] <= high[2] + c + _TOLERANCE_M)


def _blocked_boxes(cells, voxel_size_m: float, clearance_m: float):
    if cells is None or isinstance(cells, (str, bytes)):
        raise ValueError("blocked_cells must be an iterable of 3-integer tuples")
    try:
        iterator = iter(cells)
    except TypeError:
        raise ValueError("blocked_cells must be an iterable of 3-integer tuples") from None
    boxes = []
    for cell in iterator:
        if (not isinstance(cell, (tuple, list)) or len(cell) != 3
                or any(type(v) is not int for v in cell)):
            raise ValueError("blocked cells must be 3-integer tuples")
        x, y, z = cell
        boxes.append((x * voxel_size_m - clearance_m,
                      y * voxel_size_m - clearance_m,
                      z * voxel_size_m - clearance_m,
                      (x + 1) * voxel_size_m + clearance_m,
                      (y + 1) * voxel_size_m + clearance_m,
                      (z + 1) * voxel_size_m + clearance_m))
    return boxes


def _point_in_box(point, box) -> bool:
    # Touching a box counts as occupied for conservative clearance semantics.
    return (box[0] - _TOLERANCE_M <= point[0] <= box[3] + _TOLERANCE_M
            and box[1] - _TOLERANCE_M <= point[1] <= box[4] + _TOLERANCE_M
            and box[2] - _TOLERANCE_M <= point[2] <= box[5] + _TOLERANCE_M)


def _segment_intersects_box(a, b, box) -> bool:
    """Exact slab test between a segment and an AABB, including touching."""
    low, high = 0.0, 1.0
    for axis in range(3):
        minimum = box[axis] - _TOLERANCE_M
        maximum = box[axis + 3] + _TOLERANCE_M
        origin, delta = a[axis], b[axis] - a[axis]
        if delta == 0.0:
            if origin < minimum or origin > maximum:
                return False
            continue
        first = (minimum - origin) / delta
        second = (maximum - origin) / delta
        if first > second:
            first, second = second, first
        low = max(low, first)
        high = min(high, second)
        if low > high:
            return False
    return low <= high


class ContinuousSceneMap:
    """Continuous world-space occupancy queries against an :class:`UrbanScene`.

    Buildings, dynamic world AABBs and legacy dynamic blocked voxels are
    conservative axis-aligned boxes expanded by ``clearance_m``.  The scene is
    bounded by
    ``x in [0, width]``, ``y in [0, height]`` and ``z in [0, max_altitude]``;
    points outside those bounds are considered occupied.
    Changing the active world AABBs through :meth:`set_dynamic_obstacles`
    affects every subsequent query.  The continuous planner owns the roadmap
    and must be told about the change through
    ``ContinuousPathPlanner.set_dynamic_obstacles``; calling the map directly
    only changes collision queries.
    """

    def __init__(self, scene, max_altitude_m: float, voxel_size_m: float = 1.0,
                 clearance_m: float = 0.0, obstacles=()):
        self.width = _finite_number(scene.width, "scene width")
        self.height = _finite_number(scene.height, "scene height")
        if self.width <= 0 or self.height <= 0:
            raise ValueError("scene dimensions must be positive")
        self.max_altitude_m = _finite_number(max_altitude_m, "max_altitude_m")
        self.voxel_size_m = _finite_number(voxel_size_m, "voxel_size_m")
        self.clearance_m = _finite_number(clearance_m, "clearance_m")
        if self.max_altitude_m <= 0 or self.voxel_size_m <= 0:
            raise ValueError("max_altitude_m and voxel_size_m must be positive")
        if self.clearance_m < 0:
            raise ValueError("clearance_m must be nonnegative")
        self.scene = scene
        c = self.clearance_m
        self._boxes = tuple(
            (float(building["x"]) - c, float(building["y"]) - c, -c,
             float(building["x"]) + float(building["width"]) + c,
             float(building["y"]) + float(building["depth"]) + c,
             float(building["height"]) + c)
            for building in scene.buildings)
        self._dynamic_obstacles = ()
        self._dynamic_boxes = ()
        if obstacles is not None:
            self.set_dynamic_obstacles(obstacles)

    @property
    def dynamic_obstacles(self):
        """Active world AABBs as tuples of normalized ``id``/``min``/``max``."""
        return tuple(dict(obstacle) for obstacle in self._dynamic_obstacles)

    @property
    def dynamic_boxes(self):
        """Active world AABBs expanded by ``clearance_m`` (min/max 6-tuples)."""
        return self._dynamic_boxes

    def _check_obstacle_bounds(self, low, high, label: str):
        if (low[0] < 0.0 or low[1] < 0.0 or low[2] < 0.0
                or high[0] > self.width or high[1] > self.height
                or high[2] > self.max_altitude_m):
            raise ValueError(
                f"{label} must be inside scene bounds "
                f"[0,{self.width}] x [0,{self.height}] x [0,{self.max_altitude_m}]")

    def set_dynamic_obstacles(self, obstacles=()):
        """Replace the active world-coordinate AABB obstacles atomically.

        ``obstacles`` is an iterable of mappings ``{"id": str, "min": [x, y,
        z], "max": [x, y, z]}``.  ``id`` is optional for standalone collision
        queries but, when present, must be a non-empty string that is unique
        within this active set.  Boxes must have finite coordinates, be
        non-empty on every axis and lie inside the scene bounds.  On any
        validation error ``ValueError`` is raised and the previous active set
        is left unchanged.  The set is stored in the given order (the engine
        supplies it sorted by id for deterministic snapshots).
        """
        if obstacles is None or isinstance(obstacles, (str, bytes, Mapping)):
            raise ValueError(
                "dynamic obstacles must be an iterable of AABB mappings")
        try:
            raw = list(obstacles)
        except TypeError:
            raise ValueError(
                "dynamic obstacles must be an iterable of AABB mappings") from None
        records = []
        boxes = []
        ids = set()
        for index, entry in enumerate(raw):
            label = f"obstacle {index}"
            low, high = parse_world_aabb(entry, label=label)
            self._check_obstacle_bounds(low, high, label)
            obstacle_id = entry.get("id") if isinstance(entry, Mapping) else None
            if obstacle_id is not None:
                if not isinstance(obstacle_id, str) or not obstacle_id.strip():
                    raise ValueError(
                        f"{label} id must be a non-empty string")
                if obstacle_id in ids:
                    raise ValueError(
                        f"duplicate obstacle id: {obstacle_id!r}")
                ids.add(obstacle_id)
            records.append({"id": obstacle_id, "min": low, "max": high})
            c = self.clearance_m
            boxes.append((low[0] - c, low[1] - c, low[2] - c,
                          high[0] + c, high[1] + c, high[2] + c))
        self._dynamic_obstacles = tuple(records)
        self._dynamic_boxes = tuple(boxes)
        return True

    def _in_bounds(self, point) -> bool:
        epsilon = _TOLERANCE_M
        return (-epsilon <= point[0] <= self.width + epsilon
                and -epsilon <= point[1] <= self.height + epsilon
                and -epsilon <= point[2] <= self.max_altitude_m + epsilon)

    def _occupied(self, point, boxes) -> bool:
        return any(_point_in_box(point, box) for box in boxes)

    def is_point_free(self, point, blocked_cells: Iterable = ()) -> bool:
        """Return whether a world-space point is free of static and dynamic AABBs."""
        p = _point(point)
        if not self._in_bounds(p):
            return False
        boxes = _blocked_boxes(blocked_cells, self.voxel_size_m, self.clearance_m)
        return (not self._occupied(p, self._boxes)
                and not self._occupied(p, self._dynamic_boxes)
                and not self._occupied(p, boxes))

    def is_segment_free(self, a, b, blocked_cells: Iterable = ()) -> bool:
        """Return whether the segment ``a``-``b`` avoids all AABBs and bounds."""
        start, end = _point(a, "segment start"), _point(b, "segment end")
        if not self._in_bounds(start) or not self._in_bounds(end):
            return False
        boxes = _blocked_boxes(blocked_cells, self.voxel_size_m, self.clearance_m)
        for box in self._boxes + self._dynamic_boxes + tuple(boxes):
            if _segment_intersects_box(start, end, box):
                return False
        return True

    def is_polyline_free(self, points: Sequence, blocked_cells: Iterable = ()) -> bool:
        """Return whether a world-space polyline is free along its whole length."""
        if isinstance(points, (str, bytes)):
            raise ValueError("polyline must be a nonempty sequence of points")
        try:
            raw_points = list(points)
        except TypeError:
            raise ValueError("polyline must be a nonempty sequence of points") from None
        if not raw_points:
            raise ValueError("polyline must be a nonempty sequence of points")
        parsed = [_point(point, f"polyline point {index}")
                  for index, point in enumerate(raw_points)]
        boxes = _blocked_boxes(blocked_cells, self.voxel_size_m, self.clearance_m)
        for p in parsed:
            if not self._in_bounds(p):
                return False
            if (self._occupied(p, self._boxes)
                    or self._occupied(p, self._dynamic_boxes)
                    or self._occupied(p, boxes)):
                return False
        for start, end in zip(parsed, parsed[1:]):
            if any(_segment_intersects_box(start, end, box)
                   for box in self._boxes):
                return False
            if any(_segment_intersects_box(start, end, box)
                   for box in self._dynamic_boxes):
                return False
            if any(_segment_intersects_box(start, end, box) for box in boxes):
                return False
        return True
