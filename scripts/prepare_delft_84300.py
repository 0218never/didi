"""Rebuild the pinned Delft 84300 3DBAG scene offline, without third-party packages.

The raw response in ``scenarios/delft_84300_raw.json`` is a selected OGC API
FeatureCollection (bbox 84300,446850,84360,446925) with 19 returned features.
This script verifies its pinned SHA-256 and deterministically derives the
UrbanScene JSON and provenance JSON using the reusable CityJSON importer.
"""
from pathlib import Path
import hashlib
import json
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from drone_swarm_sim.cityjson import cityjson_to_scene

RAW_SHA256 = '43ba2cbd34691d6bd332831b35903f4836e1d071aaf54cfc77e608c7cc41c2d0'
RAW_FILE = 'delft_84300_raw.json'
SCENE_FILE = 'delft_84300.json'
PROVENANCE_FILE = 'delft_84300_provenance.json'
EXPECTED_BUILDING_COUNT = 19
RETRIEVED = '2026-12-15'
RETRIEVAL_TIMEZONE = 'Asia/Shanghai'
DELFT_84300_LIMITATIONS = [
    'Selected API bounding-box response only, not a complete city survey.',
    'The response reports numberReturned=19 and numberMatched=38 with no next link; only the 19 returned Building objects are represented.',
    'EPSG:7415 RD New horizontal coordinates and NAP heights are decoded directly, without latitude/longitude reprojection.',
    'Each building is independently placed on flat local ground. Terrain and absolute NAP elevation differences are not simulated.',
    'Heights use the greater of mesh Z span and b3_h_dak_max minus b3_h_maaiveld. AABBs overestimate occupied volume.',
    'roof_faces contains every Solid face, including walls and ground, with polygon holes preserved.',
    'Pads and deliveries are simulation assumptions. This is not an aviation navigation dataset.',
]


def encode(value):
    return (json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':')) + '\n').encode('utf-8')


def source_url_from_raw(data):
    """Derive the source URL from the raw 3DBAG self link; never fabricate one."""
    for link in data.get('links') or []:
        if not isinstance(link, dict) or link.get('rel') != 'self':
            continue
        href = link.get('href')
        if isinstance(href, str) and 'api.3dbag.nl' in href.lower():
            return href
    raise ValueError('Raw 3DBAG response has no api.3dbag.nl self link')


def prepare(raw_path=None):
    raw_path = Path(raw_path or ROOT / 'scenarios' / RAW_FILE)
    raw = raw_path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != RAW_SHA256:
        raise ValueError('Pinned 3DBAG source SHA-256 mismatch')
    data = json.loads(raw)
    source_url = source_url_from_raw(data)
    pads = [dict(id=f'delft-84300-pad-{i+1}', x=7.5, y=7.5+i*10, altitude=2.5) for i in range(5)]
    scene, provenance = cityjson_to_scene(
        data,
        margin=12,
        pads=pads,
        provenance=dict(
            source_url=source_url,
            raw_file=RAW_FILE,
            raw_sha256=RAW_SHA256,
            retrieved=RETRIEVED,
            retrieval_timezone=RETRIEVAL_TIMEZONE,
            limitations=list(DELFT_84300_LIMITATIONS),
        ),
    )
    if provenance.get('building_count') != EXPECTED_BUILDING_COUNT:
        raise ValueError(
            f'Expected {EXPECTED_BUILDING_COUNT} Building objects, got {provenance.get("building_count")!r}'
        )
    scene_bytes = encode(scene)
    report = dict(provenance, scene_file=SCENE_FILE, scene_sha256=hashlib.sha256(scene_bytes).hexdigest())
    return scene_bytes, encode(report)


def main():
    raw_path = ROOT / 'scenarios' / RAW_FILE
    if not raw_path.exists():
        candidate = ROOT / 'outputs' / 'delft_raw_84300.json'
        raw = candidate.read_bytes()
        if hashlib.sha256(raw).hexdigest() != RAW_SHA256:
            raise ValueError('Source checksum mismatch')
        raw_path.write_bytes(raw)
    scene, provenance = prepare(raw_path)
    (ROOT / 'scenarios' / SCENE_FILE).write_bytes(scene)
    (ROOT / 'scenarios' / PROVENANCE_FILE).write_bytes(provenance)
    print(f'Generated scenarios/{SCENE_FILE} and {PROVENANCE_FILE} offline')


if __name__ == '__main__':
    main()
