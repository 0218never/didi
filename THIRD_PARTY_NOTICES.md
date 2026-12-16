# Third-party notices

This file documents third-party components and data. It does not select a license for the project's own code.

## Three.js r170

The unchanged local ES module is `drone_swarm_sim/static/three.module.js`.
The MIT license and copyright notice are retained in `drone_swarm_sim/static/THREE-LICENSE.txt`.

- Upstream [r170 source](https://github.com/mrdoob/three.js/tree/r170)
- Copyright © 2010-2024 three.js authors
- SHA-256 `ce1fa418de16a19495a9f72495580e3015d7745c296d3ce0485897f902ddedfb`

## OpenStreetMap city fixture

© OpenStreetMap contributors. The data is available under the [Open Database License 1.0](https://opendatacommons.org/licenses/odbl/1-0/). See [OpenStreetMap copyright and attribution](https://www.openstreetmap.org/copyright).

The original Overpass response is retained byte-for-byte as `scenarios/source_city_osm_raw.json`. Its embedded copyright statement expressly identifies ODbL. It was obtained from the [osmtogeojson test fixture](https://github.com/tyrasd/osmtogeojson/blob/c97381a0c86c0a021641dd47d7bea01fb5514716/test-cli/data/map.json) on 2026-12-15, Asia/Shanghai. The data timestamp is 2014-03-13T12:44:02Z. It is an old map snapshot of Sankt Michael / San Michele, Eppan / Appiano, South Tyrol, Italy, and cannot establish current building conditions.

The response contains nine building-tagged ways. Only three contain all referenced nodes. Six incomplete ways are explicitly excluded without filling missing geometry. `source_city.geojson` retains the complete building footprints and source way IDs. `source_city.json` is their projected simulation derivative. Both data derivatives remain available under ODbL-1.0. Redistribution of adapted databases must preserve attribution and comply with applicable ODbL share-alike requirements.

No heights are measured or supplied in this selected source. All three building heights are explicitly assumed to be 9 m. Five launch pads are synthetic. Projection is a local equirectangular approximation. Collision obstacles are conservative axis-aligned bounding boxes. Original polygon rings are retained for rendering. This small fixture is for import and simulation validation, and does not represent a complete neighborhood or a surveyed city model.

Rebuild entirely offline with `python scripts/prepare_city_data.py`. The script verifies the original SHA-256 before processing. The pinned source URL, checksum, retrieval date, selection policy and assumptions are recorded in `scenarios/source_city_provenance.json`, with import details in `scenarios/source_city_import.json`.

## Optional numerical dependencies

`requirements-scipy.txt` pins NumPy 1.26.4 and SciPy 1.15.3. They are optional installed dependencies and are not vendored here. Both use BSD-style licenses. Their distributions retain the respective full licenses and third-party notices.

- [NumPy 1.26.4 license](https://github.com/numpy/numpy/blob/v1.26.4/LICENSE.txt)
- [SciPy 1.15.3 license](https://github.com/scipy/scipy/blob/v1.15.3/LICENSE.txt)

## OR-Tools

`requirements-ortools.txt` pins OR-Tools 9.13.4784. It is an optional installed dependency, not vendored in this repository. OR-Tools is distributed under the Apache License 2.0. It is used by the optional `ortools` assignment policy and the CP-SAT assignment benchmarks. Distributions retain the upstream license and third-party notices.

- [OR-Tools upstream](https://github.com/google/or-tools)

## Delft 3DBAG CityJSON fixture

The Delft scene is derived from the 3DBAG API response at https://api.3dbag.nl/collections/pand/items?bbox=84290,446830,84365,446910&limit=50, retrieved 2026-12-15 in Asia/Shanghai. The source response is retained byte-for-byte as `scenarios/delft_raw.json` with SHA-256 `64e551aa0d7980c80012641da1182ed1dd85abe5f72b5a785d6790eeb257174d`.

Copyright © 3DBAG by the 3D geoinformation research group and 3DGI. The source is available under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). See the [3DBAG copyright page](https://docs.3dbag.nl/en/copyright/) for attribution details. `scenarios/delft.json` is a modified derivative. `scripts/prepare_delft.py` uses the reusable `drone_swarm_sim/cityjson.py` importer to decode the CityJSON EPSG:7415 transform, translate to local metre coordinates with a 12 m margin, normalize each building mesh to local ground, and retain LoD0 footprints plus LoD2.2 Solid faces. It also derives conservative axis-aligned collision boxes and adds synthetic launch pads for simulation.

The scene includes all 23 Building objects and their 23 BuildingParts from this response. Heights are bounded by decoded mesh span and the source `b3_h_dak_max - b3_h_maaiveld` estimate. AABBs intentionally overestimate occupied volume. Terrain, absolute elevation variation, and current building conditions are outside this fixture's scope. Rebuild entirely offline with `python scripts/prepare_delft.py`.

### Delft 84300 3DBAG tile

The second real 3DBAG scene is derived from the selected API response at https://api.3dbag.nl/collections/pand/items?bbox=84300,446850,84360,446925&limit=50, retrieved 2026-12-15 in Asia/Shanghai. The source response is retained byte-for-byte as `scenarios/delft_84300_raw.json` with SHA-256 `43ba2cbd34691d6bd332831b35903f4836e1d071aaf54cfc77e608c7cc41c2d0`.

Copyright © 3DBAG by the 3D geoinformation research group and 3DGI. This source is also available under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/); see the [3DBAG copyright page](https://docs.3dbag.nl/en/copyright/) for attribution details. `scenarios/delft_84300.json` is a modified derivative. `scripts/prepare_delft_84300.py` uses the reusable `drone_swarm_sim/cityjson.py` importer with the same decoding, local translation with a 12 m margin, ground normalization, LoD0/LoD2.2 face retention, conservative AABB derivation, and synthetic launch pads as the first Delft scene.

The response contains 19 returned Building objects and their 19 BuildingParts (it reports `numberReturned=19` and `numberMatched=38` and provides no next link). It is a selected API bounding-box tile, not a complete city survey or a statement of current building conditions. Rebuild entirely offline with `python scripts/prepare_delft_84300.py`.

The generic importer does not relicense other CityJSON sources or transfer the 3DBAG attribution to them: it records 3DBAG attribution/license automatically only for responses linked to `api.3dbag.nl`, and callers supplying other CityJSON data are responsible for preserving that source's attribution and license terms.
