# Urban policy comparison (same input trace)

Input trace SHA-256: `9be2cf53d14b0f006fbab94514a24d0b04e6d8ccb896ae27b7afe87b9a8b4873`

Same input trace across policies: True

| Policy | Completed | Generated | Admission | Completion | Resp p95 | Busy util | Path eff | Reassigned | Deadhead m | Loaded m | Reposition m | Route failures | A* failures | Budget exhaustions | Safety holds | Conflicts | Min sep m | Tick p95 ms | Tick max ms | Note |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| python | 17 | 20 | 1.000 | 0.850 | 29 | 0.947 | 1.000 | 0 | 248.0 | 238.0 | 4.0 | 0 | 0 | 0 | 0 | 0 | 1.41 | 5.32 | 8.93 |  |
| greedy | 20 | 20 | 1.000 | 1.000 | 23 | 0.890 | 0.992 | 0 | 222.0 | 268.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 2.00 | 5.28 | 17.81 |  |
| auction | 20 | 20 | 1.000 | 1.000 | 23 | 0.890 | 0.992 | 0 | 222.0 | 268.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 2.00 | 5.11 | 9.37 |  |
| contract_net | 19 | 20 | 1.000 | 0.950 | 37 | 0.850 | 1.000 | 0 | 178.0 | 256.0 | 4.0 | 0 | 0 | 0 | 0 | 0 | 1.41 | 4.96 | 9.07 |  |

Timings are local wall-clock observations (per `engine.step()`, including snapshot serialization) and are not performance guarantees.
