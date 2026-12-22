# Local validation report

Recorded 2026-12-22T18:00:51.761413+08:00 (Asia/Shanghai).

| Command | Exit | Seconds | Passed | Skipped |
|---|---:|---:|---:|---:|
| `E:\Program Files\Python310\python.exe -m unittest discover -s tests -v` | 0 | 78.9 | 606 | 8 |
| `E:\桌面\ds-didi\.venv\Scripts\python.exe -m unittest discover -s tests -v` | 0 | 90.162 | 614 | 0 |
| `E:\Program Files\Python310\python.exe -m compileall -q -x (^|[\\/])(\.venv|\.git|node_modules|browser-tools)([\\/]|$) .` | 0 | 2.246 | — | — |
| `node --check drone_swarm_sim/static/city.js` | 0 | 0.162 | — | — |
| `node --check scripts/browser_smoke.cjs` | 0 | 0.108 | — | — |
| `E:\Program Files\Python310\python.exe benchmark_urban.py --ticks 120 --seeds 3` | 0 | 64.638 | — | — |
| `E:\Program Files\Python310\python.exe benchmark.py` | 0 | 11.869 | — | — |

## Asset checks

- Three.js SHA-256 True
- OSM raw SHA-256 True

## urban benchmark

```json
{
  "profiles": 18,
  "regenerated_this_run": true,
  "safety_violations": 0,
  "admission_rate": {
    "min": 0.391304347826087,
    "max": 0.6066666666666667
  },
  "completion_rate_among_admitted": {
    "min": 0.6911764705882353,
    "max": 1.0
  },
  "tick_p95_ms": {
    "min": 5.0189,
    "max": 236.9043
  },
  "backlog_final": {
    "min": 0,
    "max": 17
  },
  "recovery_observed_profiles": 2,
  "replay_verified_profiles": 2,
  "timing_scope": "step excluding snapshot serialization, input injection and independent audit"
}
```

## browser existing artifact

```json
{
  "finished": "2026-12-16T05:58:29.507Z",
  "passed": true,
  "checks": 35,
  "passed_checks": 35,
  "executed_by_this_runner": false
}
```

## Scope and limitations

- Wall-clock timing is local observed performance, with no universal real-time guarantee.
- Safety and recovery observations cover the recorded finite scenarios only.
- Distance caches are bounded, but retained task records, inputs and event history can grow during long sessions.
- CI workflow is configured. Hosted CI was not run by this local validation.
- The OSM fixture is a 2014 snapshot with three complete footprints, six excluded incomplete ways, assumed 9 m heights and five synthetic pads.

Full command logs and source checksums are retained in `validation_report.json`.

Overall local validation passed.
