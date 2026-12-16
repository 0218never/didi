"""Deterministic urban scene data model and demo generator."""
from dataclasses import dataclass, field
import json
import math
from typing import Any, Mapping, Sequence


def _num(v: Any, name: str) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
        raise ValueError(f"{name} must be a finite number")
    return v

@dataclass
class UrbanScene:
    width: float
    height: float
    buildings: list[dict[str, Any]] = field(default_factory=list)
    pads: list[dict[str, Any]] = field(default_factory=list)
    corridors: list[dict[str, Any]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.width = _num(self.width, "width"); self.height = _num(self.height, "height")
        if self.width <= 0 or self.height <= 0: raise ValueError("scene dimensions must be positive")
        for b in self.buildings:
            for k in ("x", "y", "width", "depth", "height"): _num(b[k], k)
            if b["width"] <= 0 or b["depth"] <= 0 or b["height"] <= 0: raise ValueError("building extents must be positive")
            if b["x"] < 0 or b["y"] < 0 or b["x"] + b["width"] > self.width or b["y"] + b["depth"] > self.height: raise ValueError("building outside scene bounds")
        for p in self.pads:
            _num(p["x"], "x"); _num(p["y"], "y"); _num(p["altitude"], "altitude")
            if not (0 <= p["x"] <= self.width and 0 <= p["y"] <= self.height): raise ValueError("pad outside scene bounds")
        for c in self.corridors:
            pts = c["points"]
            if len(pts) < 2: raise ValueError("corridor requires two points")
            for pt in pts:
                if len(pt) != 3 or any(not isinstance(v, (int,float)) or isinstance(v,bool) or not math.isfinite(float(v)) for v in pt): raise ValueError("invalid corridor point")
                if not (0 <= pt[0] <= self.width and 0 <= pt[1] <= self.height): raise ValueError("corridor point outside bounds")

    def to_dict(self) -> dict[str, Any]:
        return {"width": self.width, "height": self.height, "buildings": self.buildings, "pads": self.pads, "corridors": self.corridors}

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":"))

    @classmethod
    def from_dict(cls, data: Mapping[str, Any] | str) -> "UrbanScene":
        if isinstance(data, str): data = json.loads(data)
        if not isinstance(data, Mapping): raise ValueError("scene data must be an object")
        return cls(data["width"], data["height"], list(data.get("buildings", [])), list(data.get("pads", [])), list(data.get("corridors", [])))


def demo_urban_scene(width: float = 20, height: float = 14) -> UrbanScene:
    sx, sy = _num(width, "width"), _num(height, "height")
    if sx <= 0 or sy <= 0:
        raise ValueError("scene dimensions must be positive")
    buildings = [
        {"id":"b1","x":1,"y":1,"width":4,"depth":3,"height":8}, {"id":"b2","x":7,"y":1,"width":5,"depth":3,"height":12},
        {"id":"b3","x":14,"y":1,"width":4,"depth":3,"height":7}, {"id":"b4","x":1,"y":8,"width":4,"depth":4,"height":10},
        {"id":"b5","x":7,"y":8,"width":5,"depth":4,"height":9}, {"id":"b6","x":14,"y":8,"width":4,"depth":4,"height":11},
    ]
    pads = [{"id":"pad-a","x":0.5,"y":0.5,"altitude":2.0},{"id":"pad-b","x":19.5,"y":0.5,"altitude":2.0},{"id":"pad-c","x":10.0,"y":13.5,"altitude":2.0}]
    corridors = [{"id":"east-west","points":[[0,6,5],[20,6,5]]},{"id":"north-south","points":[[6,0,5],[6,14,5]]}]
    # Scale horizontal geometry from the original 20 by 14 layout.
    # Heights and flight altitudes retain their original metre values.
    fx, fy = sx / 20.0, sy / 14.0
    for building in buildings:
        for key in ("x", "width"):
            building[key] *= fx
        for key in ("y", "depth"):
            building[key] *= fy
    for pad in pads:
        pad["x"] *= fx
        pad["y"] *= fy
    for corridor in corridors:
        for point in corridor["points"]:
            point[0] *= fx
            point[1] *= fy
    return UrbanScene(sx, sy, buildings, pads, corridors)


def scene_from_grid(grid: Sequence[Sequence[Any]]) -> UrbanScene:
    rows = list(grid)
    if not rows or not rows[0]: raise ValueError("grid must be non-empty")
    w = len(rows[0]);
    if any(len(r) != w for r in rows): raise ValueError("grid rows must have equal length")
    buildings=[]
    for y,row in enumerate(rows):
        for x,val in enumerate(row):
            if val:
                h = float(val) if isinstance(val,(int,float)) and not isinstance(val,bool) else 1.0
                buildings.append({"id":f"g-{x}-{y}","x":x,"y":y,"width":1,"depth":1,"height":h})
    return UrbanScene(w, len(rows), buildings, [], [])


def interpolate_polyline(points: Sequence[Sequence[float]], t: float) -> list[float]:
    if len(points) < 2: raise ValueError("polyline requires at least two points")
    t = max(0.0, min(1.0, float(t))); lengths=[]; total=0.0
    for a,b in zip(points, points[1:]):
        d=math.sqrt(sum((float(y)-float(x))**2 for x,y in zip(a,b))); lengths.append(d); total += d
    if total == 0: return [float(v) for v in points[0]]
    target=t*total; acc=0.0
    for i,d in enumerate(lengths):
        if target <= acc+d or i == len(lengths)-1:
            f=0.0 if d==0 else (target-acc)/d
            return [float(a)+(float(b)-float(a))*f for a,b in zip(points[i], points[i+1])]
        acc += d
    return [float(v) for v in points[-1]]
