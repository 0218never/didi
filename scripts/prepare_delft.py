"""Rebuild the pinned Delft 3DBAG scene offline, without third-party packages."""
from pathlib import Path
import hashlib
import json

from drone_swarm_sim.cityjson import cityjson_to_scene

ROOT = Path(__file__).resolve().parents[1]
RAW_SHA256 = '64e551aa0d7980c80012641da1182ed1dd85abe5f72b5a785d6790eeb257174d'
SOURCE_URL = 'https://api.3dbag.nl/collections/pand/items?bbox=84290,446830,84365,446910&limit=50'
ATTRIBUTION = '3DBAG by the 3D geoinformation research group and 3DGI'
DELFT_LIMITATIONS = [
    'Selected API bounding-box response only, not a complete city survey.',
    'EPSG:7415 RD New horizontal coordinates and NAP heights are decoded directly, without latitude/longitude reprojection.',
    'Each building is independently placed on flat local ground. Terrain and absolute NAP elevation differences are not simulated.',
    'Heights use the greater of mesh Z span and b3_h_dak_max minus b3_h_maaiveld. AABBs overestimate occupied volume.',
    'roof_faces contains every Solid face, including walls and ground, with polygon holes preserved.',
    'Pads and deliveries are simulation assumptions. This is not an aviation navigation dataset.',
]


def encode(value):
    return (json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':')) + '\n').encode('utf-8')


def prepare(raw_path=None):
    raw_path = Path(raw_path or ROOT / 'scenarios/delft_raw.json')
    raw = raw_path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != RAW_SHA256:
        raise ValueError('Pinned 3DBAG source SHA-256 mismatch')
    data = json.loads(raw)
    transform = data['metadata']['transform']
    pads = [dict(id=f'delft-pad-{i+1}', x=7.5, y=7.5+i*10, altitude=2.5) for i in range(5)]
    scene, provenance = cityjson_to_scene(
        data,
        margin=12,
        pads=pads,
        provenance=dict(
            source_url=SOURCE_URL,
            raw_file='delft_raw.json',
            raw_sha256=RAW_SHA256,
            retrieved='2026-12-15',
            retrieval_timezone='Asia/Shanghai',
            attribution=ATTRIBUTION,
            license='CC BY 4.0',
            license_url='https://creativecommons.org/licenses/by/4.0/',
            copyright_url='https://docs.3dbag.nl/en/copyright/',
            source_crs='EPSG:7415',
            source_reference_system=data['metadata']['metadata']['referenceSystem'],
            source_transform=transform,
            modifications='Decoded CityJSON transform, translated XY to a local metric frame, normalized each mesh minimum Z to zero, retained LoD0 polygons and all LoD2.2 Solid faces, and derived conservative collision boxes. Synthetic launch pads added.',
            limitations=list(DELFT_LIMITATIONS),
            recommended_options={'voxel_size_m': 5, 'max_altitude_m': 50},
        ),
    )
    scene_bytes = encode(scene)
    report = dict(provenance, scene_file='delft.json', scene_sha256=hashlib.sha256(scene_bytes).hexdigest())
    return scene_bytes, encode(report)


def main():
    raw_path = ROOT / 'scenarios/delft_raw.json'
    if not raw_path.exists():
        candidate = ROOT / 'outputs/delft_raw_84290.json'
        raw = candidate.read_bytes()
        if hashlib.sha256(raw).hexdigest() != RAW_SHA256:
            raise ValueError('Source checksum mismatch')
        raw_path.write_bytes(raw)
    scene, provenance = prepare(raw_path)
    (ROOT / 'scenarios/delft.json').write_bytes(scene)
    (ROOT / 'scenarios/delft_provenance.json').write_bytes(provenance)
    print('Generated scenarios/delft.json and delft_provenance.json offline')


if __name__ == '__main__':
    main()
