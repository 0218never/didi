# Urban policy comparison (same input trace)

Input trace SHA-256: `9b9d4f2735698a9ca39027006e557baf4a0640db666773a02c7e6b21899bad7d`

Same input trace across policies: True

| Policy | Completed | Generated | Admission | Completion | Resp p95 | Busy util | Path eff | Reassigned | Deadhead m | Loaded m | Reposition m | Route failures | A* failures | Budget exhaustions | Safety holds | Conflicts | Min sep m | Tick p95 ms | Tick max ms | Note |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| python | 40 | 40 | 1.000 | 1.000 | 35 | 0.532 | 0.965 | 1 | 450.0 | 580.0 | 6.0 | 0 | 0 | 0 | 0 | 0 | 1.41 | 14.55 | 15.48 |  |
| greedy | 40 | 40 | 1.000 | 1.000 | 29 | 0.516 | 0.970 | 0 | 500.0 | 576.0 | 4.0 | 0 | 0 | 0 | 0 | 0 | 1.41 | 14.43 | 15.80 |  |
| scipy | 40 | 40 | 1.000 | 1.000 | 35 | 0.526 | 0.965 | 1 | 442.0 | 580.0 | 4.0 | 0 | 0 | 0 | 0 | 0 | 1.41 | 14.19 | 19.58 |  |

Timings are local wall-clock observations (per `engine.step()`, including snapshot serialization) and are not performance guarantees.
