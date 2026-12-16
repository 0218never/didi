"""Optional continuous world-space collision layer for the 3D session.

The default session still plans and guards motion on the voxel grid.  This
module provides a separate, conservative continuous occupancy query layer that
operates in world metres.  Buildings are represented by the same axis-aligned
bounding boxes used by the voxel planner (expanded by a clearance), not by
their original meshes or footprint polygons.  Dynamic obstacles are voxel
cells converted to world-space AABBs and expanded by the same clearance.

The layer is deliberately small and does not implement a continuous-space
planner.  The voxel graph remains the search space for now; the engine only
uses this layer as an additional guard on the motion it is about to commit.
"""
from __future__ import annotations

import math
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

    Buildings and dynamic blocked voxels are conservative axis-aligned boxes
    expanded by ``clearance_m``.  The scene is bounded by
    ``x in [0, width]``, ``y in [0, height]`` and ``z in [0, max_altitude]``;
    points outside those bounds are considered occupied.
    """

    def __init__(self, scene, max_altitude_m: float, voxel_size_m: float = 1.0,
                 clearance_m: float = 0.0):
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
        return not self._occupied(p, self._boxes) and not self._occupied(p, boxes)

    def is_segment_free(self, a, b, blocked_cells: Iterable = ()) -> bool:
        """Return whether the segment ``a``-``b`` avoids all AABBs and bounds."""
        start, end = _point(a, "segment start"), _point(b, "segment end")
        if not self._in_bounds(start) or not self._in_bounds(end):
            return False
        boxes = _blocked_boxes(blocked_cells, self.voxel_size_m, self.clearance_m)
        for box in self._boxes + tuple(boxes):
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
            if self._occupied(p, self._boxes) or self._occupied(p, boxes):
                return False
        for start, end in zip(parsed, parsed[1:]):
            if any(_segment_intersects_box(start, end, box)
                   for box in self._boxes):
                return False
            if any(_segment_intersects_box(start, end, box) for box in boxes):
                return False
        return True
