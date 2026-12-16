# Urban policy comparison (same input trace)

Input trace SHA-256: `ad13f27d79cc4956dd6cc799bd61c479356fe50ed8dedd6f1e3629a5132434e4`

Same input trace across policies: True

| Policy | Completed | Generated | Admission | Completion | Resp p95 | Busy util | Path eff | Reassigned | Deadhead m | Loaded m | Reposition m | Route failures | A* failures | Budget exhaustions | Safety holds | Conflicts | Min sep m | Tick p95 ms | Tick max ms | Note |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| python | 8 | 20 | 0.750 | 0.533 | 101 | 0.417 | 1.000 | 2 | 1415.0 | 1250.0 | 5.0 | 0 | 0 | 0 | 0 | 0 | 3.54 | 19.50 | 189.50 |  |
| greedy | 8 | 20 | 0.750 | 0.533 | 109 | 0.452 | 1.000 | 0 | 1745.0 | 1225.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 3.54 | 19.65 | 186.21 |  |

Timings are local wall-clock observations (per `engine.step()`, including snapshot serialization) and are not performance guarantees.
