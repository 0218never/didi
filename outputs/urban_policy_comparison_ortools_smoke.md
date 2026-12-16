# Urban policy comparison (same input trace)

Input trace SHA-256: `af7383bc6d1531a86874aaa58117195b4edba533a5718fe048dc264d3a271d9f`

Same input trace across policies: True

| Policy | Completed | Generated | Admission | Completion | Resp p95 | Busy util | Path eff | Reassigned | Deadhead m | Loaded m | Reposition m | Route failures | A* failures | Budget exhaustions | Safety holds | Conflicts | Min sep m | Tick p95 ms | Tick max ms | Note |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| python | 2 | 4 | 1.000 | 0.500 | 18 | 1.000 | 1.000 | 0 | 44.0 | 36.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 2.00 | 1.93 | 4.55 |  |
| ortools | 2 | 4 | 1.000 | 0.500 | 18 | 1.000 | 1.000 | 0 | 44.0 | 36.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 2.00 | 2.52 | 10.14 |  |

Timings are local wall-clock observations (per `engine.step()`, including snapshot serialization) and are not performance guarantees.
