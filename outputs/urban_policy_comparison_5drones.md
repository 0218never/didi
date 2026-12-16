# Urban policy comparison (same input trace)

Input trace SHA-256: `9be2cf53d14b0f006fbab94514a24d0b04e6d8ccb896ae27b7afe87b9a8b4873`

Same input trace across policies: True

| Policy | Completed | Generated | Admission | Completion | Resp p95 | Busy util | Path eff | Reassigned | Deadhead m | Loaded m | Reposition m | Route failures | A* failures | Budget exhaustions | Safety holds | Conflicts | Min sep m | Tick p95 ms | Tick max ms | Note |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| python | 20 | 20 | 1.000 | 1.000 | 25 | 0.502 | 0.992 | 0 | 252.0 | 264.0 | 4.0 | 0 | 0 | 0 | 0 | 0 | 1.41 | 6.79 | 9.54 |  |
| greedy | 20 | 20 | 1.000 | 1.000 | 23 | 0.445 | 0.992 | 0 | 222.0 | 268.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 2.00 | 6.82 | 10.55 |  |

Timings are local wall-clock observations (per `engine.step()`, including snapshot serialization and any first-use solver import) and are not performance guarantees.
