"""Rebuild the attributed city fixture offline from the vendored OSM response.

Run ``python scripts/prepare_city_data.py`` from any working directory.
No geometry is invented to repair incomplete source ways.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from drone_swarm_sim.geojson_city import scene_from_geojson


def prepare(source_dir: Path = ROOT / "scenarios"):
    provenance = json.loads((source_dir / "source_city_provenance.json").read_text(encoding="utf-8"))
    raw = (source_dir / provenance["raw_file"]).read_bytes()
    if hashlib.sha256(raw).hexdigest() != provenance["raw_sha256"]:
        raise ValueError("source checksum mismatch")
    data = json.loads(raw)
    nodes = {row["id"]: row for row in data["elements"] if row["type"] == "node"}
    features, excluded = [], []
    for row in sorted((r for r in data["elements"] if r["type"] == "way" and "building" in r.get("tags", {})), key=lambda r: r["id"]):
        refs = row.get("nodes", [])
        if len(refs) < 4 or refs[0] != refs[-1] or any(ref not in nodes for ref in refs):
            excluded.append(row["id"])
            continue
        props = dict(row["tags"])
        props["height_model"] = "assumed_default_9m_not_measured"
        features.append({"type": "Feature", "id": "way/" + str(row["id"]), "properties": props,
                         "geometry": {"type": "Polygon", "coordinates": [[[nodes[n]["lon"], nodes[n]["lat"]] for n in refs]]}})
    collection = {"type": "FeatureCollection", "attribution": provenance["attribution"], "license": provenance["license"], "features": features}
    scene, metadata = scene_from_geojson(collection, margin=20, default_height=9)
    scene.pads = [{"id": f"modeled-pad-{i+1}", "x": 7.5, "y": 7.5 + i*10, "altitude": 2.5} for i in range(5)]
    metadata.update({"provenance_file": "source_city_provenance.json", "excluded_incomplete_way_ids": excluded,
                     "height_model": "All heights assumed 9 m, not measured", "pads_model": "Five synthetic launch pads",
                     "recommended_session": {"drone_count": 5, "voxel_size_m": 5, "max_altitude_m": 150}})
    return collection, scene, metadata


def main():
    collection, scene, metadata = prepare()
    for name, value in (("source_city.geojson", collection), ("source_city.json", scene.to_dict()), ("source_city_import.json", metadata)):
        (ROOT / "scenarios" / name).write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Prepared {len(scene.buildings)} actual source footprints, assumed 9 m heights, {scene.width:.1f} x {scene.height:.1f} m")


if __name__ == "__main__":
    main()
