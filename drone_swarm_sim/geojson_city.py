"""Offline, deterministic GeoJSON building import using only the standard library.

``scene_from_geojson`` accepts a FeatureCollection mapping or JSON string.
Coordinates default to WGS84 longitude/latitude and are projected using a local
equirectangular approximation about the first exterior vertex (Earth radius
6371008.8 m). This is suitable for neighbourhood-scale scenes, not surveying.
Pass coordinate_system='local' for coordinates already in projected metres.
No CRS is inferred from legacy GeoJSON ``crs`` fields. Altitudes in coordinates
are validated but ignored. Every feature must have Polygon or MultiPolygon
geometry. Rings must be closed, non-degenerate and simple, and holes must lie
inside the exterior without crossing or touching another ring.

The simulation uses conservative axis-aligned bounding boxes, including holes.
Each MultiPolygon component becomes one obstacle. Original projected polygon
rings, translated into scene coordinates, are retained in ``footprint`` for
rendering and inspection. The occupancy model does not use these rings.
Height uses positive metres from ``height``, then positive ``building:levels``
times ``level_height`` (default 3 m), then ``default_height`` (default 9 m).
Numeric strings and a trailing 'm' for height are accepted. Invalid supplied
height values raise ValueError rather than silently using a fallback.
All coordinates are translated so the minimum x/y is ``margin`` metres.
The returned metadata records the projection and translation for reversibility.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Mapping

from .urban import UrbanScene

EARTH_RADIUS = 6371008.8


def _number(value: Any, name: str, positive: bool = False) -> float:
    if isinstance(value, bool):
        raise ValueError(f'{name} must be finite numeric data')
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{name} must be finite numeric data') from exc
    if not math.isfinite(result) or (positive and result <= 0):
        raise ValueError(f'{name} must be finite and positive' if positive else f'{name} must be finite')
    return result


def _cross(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def _on(a, b, p):
    return abs(_cross(a, b, p)) <= 1e-9 and min(a[0], b[0])-1e-9 <= p[0] <= max(a[0], b[0])+1e-9 and min(a[1], b[1])-1e-9 <= p[1] <= max(a[1], b[1])+1e-9


def _intersects(a, b, c, d):
    ac, ad, ca, cb = _cross(a,b,c), _cross(a,b,d), _cross(c,d,a), _cross(c,d,b)
    return (ac*ad < 0 and ca*cb < 0) or _on(a,b,c) or _on(a,b,d) or _on(c,d,a) or _on(c,d,b)


def _inside(point, ring):
    x, y = point
    inside = False
    for a, b in zip(ring, ring[1:]):
        if (a[1] > y) != (b[1] > y) and x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            inside = not inside
    return inside


def _validate_polygon(rings):
    for ring in rings:
        edges = list(zip(ring, ring[1:]))
        if abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in edges)) <= 1e-9:
            raise ValueError('polygon ring has zero area')
        for i,(a,b) in enumerate(edges):
            if a == b:
                raise ValueError('polygon ring has duplicate consecutive points')
            for j,(c,d) in enumerate(edges):
                if j <= i+1 or (i == 0 and j == len(edges)-1):
                    continue
                if _intersects(a,b,c,d):
                    raise ValueError('polygon ring self-intersects')
    for i, ring in enumerate(rings):
        for other in rings[:i]:
            if any(_intersects(a,b,c,d) for a,b in zip(ring,ring[1:]) for c,d in zip(other,other[1:])):
                raise ValueError('polygon rings intersect')
        if i and not _inside(ring[0], rings[0]):
            raise ValueError('hole is outside polygon exterior')
        if i and any(_inside(ring[0], hole) or _inside(hole[0], ring) for hole in rings[1:i]):
            raise ValueError('polygon holes overlap')


def scene_from_geojson(data: Mapping[str, Any] | str, *, coordinate_system: str = 'wgs84', margin: float = 10.0, default_height: float = 9.0, level_height: float = 3.0) -> tuple[UrbanScene, dict[str, Any]]:
    """Return ``(scene, metadata)``. Feature order determines stable obstacle IDs."""
    if isinstance(data, str):
        data = json.loads(data)
    if not isinstance(data, Mapping) or data.get('type') != 'FeatureCollection' or not isinstance(data.get('features'), list):
        raise ValueError('expected GeoJSON FeatureCollection')
    if coordinate_system not in ('local', 'wgs84'):
        raise ValueError("coordinate_system must be 'local' or 'wgs84'")
    margin = _number(margin, 'margin')
    if margin < 0:
        raise ValueError('margin must be nonnegative')
    default_height = _number(default_height, 'default_height', True)
    level_height = _number(level_height, 'level_height', True)
    polygons = []
    origin = None
    for index, feature in enumerate(data['features']):
        if not isinstance(feature, Mapping) or feature.get('type') != 'Feature':
            raise ValueError('expected GeoJSON Feature')
        geometry = feature.get('geometry')
        if not isinstance(geometry, Mapping) or geometry.get('type') not in ('Polygon', 'MultiPolygon'):
            raise ValueError('building geometry must be Polygon or MultiPolygon')
        props = feature.get('properties')
        if props is None:
            props = {}
        if not isinstance(props, Mapping):
            raise ValueError('feature properties must be an object or null')
        if 'height' in props:
            raw = props['height']
            if isinstance(raw, str):
                raw = raw.strip().removesuffix('m').strip()
            height = _number(raw, 'height', True)
        elif 'building:levels' in props:
            height = _number(props['building:levels'], 'building:levels', True) * level_height
        else:
            height = default_height
        components = geometry.get('coordinates')
        if geometry['type'] == 'Polygon':
            components = [components]
        if not isinstance(components, (list, tuple)) or not components:
            raise ValueError('geometry requires polygon coordinates')
        for part, component in enumerate(components):
            if not isinstance(component, (list, tuple)) or not component:
                raise ValueError('polygon requires an exterior ring')
            rings = []
            for raw_ring in component:
                if not isinstance(raw_ring, (list, tuple)) or len(raw_ring) < 4:
                    raise ValueError('ring requires at least four positions')
                ring = []
                for position in raw_ring:
                    if not isinstance(position, (list, tuple)) or len(position) < 2 or any(isinstance(v, (bool,str)) for v in position):
                        raise ValueError('position requires numeric coordinates')
                    values = [_number(v, 'coordinate') for v in position]
                    x, y = values[:2]
                    if coordinate_system == 'wgs84':
                        if not (-180 <= x <= 180 and -90 < y < 90):
                            raise ValueError('longitude/latitude out of range')
                        if origin is None:
                            origin = (x,y)
                        if abs(x-origin[0]) > 180:
                            raise ValueError('antimeridian-crossing geometry is unsupported')
                        # Round projected metres so libm differences between
                        # platforms (for example Windows vs Linux) cannot leak
                        # into scene bytes or reproducibility checks.
                        x = round(EARTH_RADIUS * math.radians(x - origin[0])
                                  * math.cos(math.radians(origin[1])), 6)
                        y = round(EARTH_RADIUS * math.radians(y - origin[1]), 6)
                    ring.append([x,y])
                if ring[0] != ring[-1]:
                    raise ValueError('polygon rings must be closed')
                rings.append(ring)
            _validate_polygon(rings)
            polygons.append((index, part, feature.get('id', props.get('id', index)), height, rings))
    if not polygons:
        raise ValueError('FeatureCollection contains no buildings')
    points = [p for _,_,_,_,rings in polygons for ring in rings for p in ring]
    minx, miny = min(p[0] for p in points), min(p[1] for p in points)
    maxx, maxy = max(p[0] for p in points), max(p[1] for p in points)
    dx, dy = margin-minx, margin-miny
    buildings = []
    for index, part, source_id, height, rings in polygons:
        footprint = [[[x+dx,y+dy] for x,y in ring] for ring in rings]
        outer = footprint[0]
        x, y = min(p[0] for p in outer), min(p[1] for p in outer)
        buildings.append({'id': f'geojson-{index}-{part}', 'source_id': source_id, 'x': x, 'y': y, 'width': max(p[0] for p in outer)-x, 'depth': max(p[1] for p in outer)-y, 'height': height, 'footprint': footprint})
    scene = UrbanScene(maxx-minx+2*margin, maxy-miny+2*margin, buildings)
    metadata = {'coordinate_system': coordinate_system, 'projection': 'local_equirectangular' if origin else 'identity', 'origin_lon_lat': list(origin) if origin else None, 'translation_m': [dx,dy], 'margin_m': margin, 'footprint_model': 'conservative_axis_aligned_bounding_boxes', 'feature_count': len(data['features']), 'building_count': len(buildings), 'height_defaults_m': {'default': default_height, 'per_level': level_height}}
    return scene, metadata


def load_geojson_city(path: str | Path, **kwargs: Any) -> tuple[UrbanScene, dict[str, Any]]:
    """Load an explicitly supplied local UTF-8 GeoJSON file. Never fetch URLs."""
    return scene_from_geojson(Path(path).read_text(encoding='utf-8-sig'), **kwargs)
