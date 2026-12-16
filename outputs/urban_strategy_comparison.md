# Urban strategy comparison

One deterministic seeded order trace is replayed per scene and experiment group. Only the listed component changes inside a group; scene, fleet, trace and all other settings are held fixed. Timings are local wall-clock observations (per `engine.step()`, including snapshot serialization) and are not performance guarantees.


## Scene: `scenarios\source_city.json`

Scene size 129.25974949081856 m x 99.15578268421226 m, 3 buildings; voxel 5.0 m, max altitude 150.0 m. Scene SHA-256: `109e0076af601f1438dd481ffaef0cd0f2f311d2e6873a7728bf7dc052022da6`.

### assignment_policies (seed 0)

Assignment-policy comparison with a fixed space-time fleet planner and manual pricing.

Only the assignment solver changes. Scene, fleet, shared trace and feature settings are identical.

Config: ticks=80, drones=4, orders=16, planning_horizon=48, queue_limit=8, pending_limit=32, max_wait=80.

Input trace SHA-256: `c66e4238f54cb019e2da21d61ab049cfd56a2e1fc34d34d84ff0ffb3c8c2af3f`; order count: 16; same input trace across runs: True.

Configuration:

| Run | Assignment solver | Fleet planner | Resource model | Pricing model | Notes |
| --- | --- | --- | --- | --- | --- |
| python | python | space_time_astar | none | manual | assignment solver: python |
| greedy | greedy | space_time_astar | none | manual | assignment solver: greedy |
| auction | auction | space_time_astar | none | manual | assignment solver: auction |
| contract_net | contract_net | space_time_astar | none | manual | assignment solver: contract_net |
| stable_matching | stable_matching | space_time_astar | none | manual | assignment solver: stable_matching |
| scipy | scipy | space_time_astar | none | manual | assignment solver: scipy |
| ortools | ortools | space_time_astar | none | manual | assignment solver: ortools |

Outcome metrics:

| Run | Completed | Generated | Completion | Revenue | Penalties | Net profit | Late | Penalized | Resource holds | Safety holds | Sep conflicts | Min sep m | Route failures | A* failures | Budget exhaust. | Tick p95 ms | Tick max ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| python | 3 | 16 | 0.250 | 106.94 | 49.61 | 57.33 | 3 | 3 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 5.82 | 383.93 |
| greedy | 3 | 16 | 0.250 | 106.94 | 49.61 | 57.33 | 3 | 3 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 4.54 | 371.88 |
| auction | 2 | 16 | 0.222 | 97.98 | 38.28 | 59.70 | 2 | 2 | 0 | 0 | 0 | 10.00 | 0 | 0 | 0 | 162.44 | 333.94 |
| contract_net | 2 | 16 | 0.222 | 97.98 | 38.28 | 59.70 | 2 | 2 | 0 | 0 | 0 | 10.00 | 0 | 0 | 0 | 161.00 | 332.79 |
| stable_matching | 2 | 16 | 0.222 | 97.98 | 38.28 | 59.70 | 2 | 2 | 0 | 0 | 0 | 10.00 | 0 | 0 | 0 | 161.33 | 332.05 |
| scipy | 3 | 16 | 0.250 | 106.94 | 49.61 | 57.33 | 3 | 3 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 5.08 | 368.56 |
| ortools | 3 | 16 | 0.250 | 106.94 | 49.61 | 57.33 | 3 | 3 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 6.55 | 370.12 |

- Session-log replay verified for: `python` (True)

### path_planners (seed 0)

Fleet path-planner comparison with a fixed assignment solver (python).

Only the fleet planner changes. Scene, fleet, shared trace and feature settings are identical.

Config: ticks=80, drones=4, orders=16, planning_horizon=48, queue_limit=8, pending_limit=32, max_wait=80.

Input trace SHA-256: `c66e4238f54cb019e2da21d61ab049cfd56a2e1fc34d34d84ff0ffb3c8c2af3f`; order count: 16; same input trace across runs: True.

Configuration:

| Run | Assignment solver | Fleet planner | Resource model | Pricing model | Notes |
| --- | --- | --- | --- | --- | --- |
| space_time_astar | python | space_time_astar | none | manual | fleet planner: space_time_astar |
| prioritized_astar | python | prioritized_astar | none | manual | fleet planner: prioritized_astar |

Outcome metrics:

| Run | Completed | Generated | Completion | Revenue | Penalties | Net profit | Late | Penalized | Resource holds | Safety holds | Sep conflicts | Min sep m | Route failures | A* failures | Budget exhaust. | Tick p95 ms | Tick max ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| space_time_astar | 3 | 16 | 0.250 | 106.94 | 49.61 | 57.33 | 3 | 3 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 4.78 | 376.21 |
| prioritized_astar | 3 | 16 | 0.250 | 106.94 | 49.61 | 57.33 | 3 | 3 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 4.86 | 376.13 |

### feature_presets (seed 0)

Feature-preset comparison: baseline, basic resource model, ride-hailing pricing and deadline/penalty risk.

Planner is fixed. Resource and pricing presets keep the assignment solver fixed; deadline risk is only read by the optional market/game solvers, so the risk variant switches the assignment solver to a risk-aware policy.

Config: ticks=80, drones=4, orders=16, planning_horizon=48, queue_limit=8, pending_limit=32, max_wait=80.

Input trace SHA-256: `c66e4238f54cb019e2da21d61ab049cfd56a2e1fc34d34d84ff0ffb3c8c2af3f`; order count: 16; same input trace across runs: True.

Configuration:

| Run | Assignment solver | Fleet planner | Resource model | Pricing model | Notes |
| --- | --- | --- | --- | --- | --- |
| baseline | python | space_time_astar | none | manual | manual rewards and no resource layer |
| basic_resource | python | space_time_astar | basic | manual | adds the basic payload/battery resource layer |
| ride_hailing_pricing | python | space_time_astar | none | ride_hailing | adds ride-hailing pricing; supplied rewards are replaced at admission |
| deadline_penalty_risk | auction | space_time_astar | none | manual | shared trace already carries deadlines/penalties; because only optional market/game policies read deadline risk, the risk variant switches to a risk-aware solver |

Outcome metrics:

| Run | Completed | Generated | Completion | Revenue | Penalties | Net profit | Late | Penalized | Resource holds | Safety holds | Sep conflicts | Min sep m | Route failures | A* failures | Budget exhaust. | Tick p95 ms | Tick max ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| baseline | 3 | 16 | 0.250 | 106.94 | 49.61 | 57.33 | 3 | 3 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 28.11 | 373.85 |
| basic_resource | 2 | 16 | 0.167 | 53.22 | 34.51 | 18.71 | 2 | 2 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 79.36 | 370.98 |
| ride_hailing_pricing | 3 | 16 | 0.250 | 134.88 | 49.61 | 85.27 | 3 | 3 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 5.38 | 372.15 |
| deadline_penalty_risk | 2 | 16 | 0.222 | 97.98 | 38.28 | 59.70 | 2 | 2 | 0 | 0 | 0 | 10.00 | 0 | 0 | 0 | 164.11 | 336.30 |

## Scene: `scenarios\delft.json`

Scene size 118.457 m x 180.978 m, 23 buildings; voxel 5.0 m, max altitude 50.0 m. Scene SHA-256: `a5226f223386285f3b8803c0853bed50c6b882d6654e3843f4df7459f89d6d57`.

### assignment_policies (seed 0)

Assignment-policy comparison with a fixed space-time fleet planner and manual pricing.

Only the assignment solver changes. Scene, fleet, shared trace and feature settings are identical.

Config: ticks=80, drones=4, orders=16, planning_horizon=48, queue_limit=8, pending_limit=32, max_wait=80.

Input trace SHA-256: `81c7d2477a035bceab37ad607259e1e0b4d57fe7d69a73c5401045acc561d81c`; order count: 16; same input trace across runs: True.

Configuration:

| Run | Assignment solver | Fleet planner | Resource model | Pricing model | Notes |
| --- | --- | --- | --- | --- | --- |
| python | python | space_time_astar | none | manual | assignment solver: python |
| greedy | greedy | space_time_astar | none | manual | assignment solver: greedy |
| auction | auction | space_time_astar | none | manual | assignment solver: auction |
| contract_net | contract_net | space_time_astar | none | manual | assignment solver: contract_net |
| stable_matching | stable_matching | space_time_astar | none | manual | assignment solver: stable_matching |
| scipy | scipy | space_time_astar | none | manual | assignment solver: scipy |
| ortools | ortools | space_time_astar | none | manual | assignment solver: ortools |

Outcome metrics:

| Run | Completed | Generated | Completion | Revenue | Penalties | Net profit | Late | Penalized | Resource holds | Safety holds | Sep conflicts | Min sep m | Route failures | A* failures | Budget exhaust. | Tick p95 ms | Tick max ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| python | 3 | 16 | 0.250 | 124.96 | 45.57 | 79.39 | 2 | 2 | 0 | 0 | 0 | 5.00 | 0 | 0 | 0 | 32.65 | 220.48 |
| greedy | 3 | 16 | 0.250 | 124.96 | 45.57 | 79.39 | 2 | 2 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 35.67 | 200.80 |
| auction | 6 | 16 | 0.500 | 210.90 | 67.23 | 143.67 | 4 | 4 | 0 | 0 | 0 | 6.12 | 0 | 0 | 0 | 65.95 | 188.06 |
| contract_net | 5 | 16 | 0.455 | 183.80 | 60.09 | 123.71 | 4 | 4 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 86.87 | 213.13 |
| stable_matching | 6 | 16 | 0.500 | 211.78 | 60.09 | 151.69 | 4 | 4 | 0 | 0 | 0 | 6.12 | 0 | 0 | 0 | 63.49 | 181.15 |
| scipy | 3 | 16 | 0.250 | 124.96 | 45.57 | 79.39 | 2 | 2 | 0 | 0 | 0 | 5.00 | 0 | 0 | 0 | 33.23 | 196.22 |
| ortools | 3 | 16 | 0.250 | 124.96 | 45.57 | 79.39 | 2 | 2 | 0 | 0 | 0 | 7.07 | 0 | 0 | 0 | 36.30 | 199.94 |

- Session-log replay verified for: `python` (True)

### path_planners (seed 0)

Fleet path-planner comparison with a fixed assignment solver (python).

Only the fleet planner changes. Scene, fleet, shared trace and feature settings are identical.

Config: ticks=80, drones=4, orders=16, planning_horizon=48, queue_limit=8, pending_limit=32, max_wait=80.

Input trace SHA-256: `81c7d2477a035bceab37ad607259e1e0b4d57fe7d69a73c5401045acc561d81c`; order count: 16; same input trace across runs: True.

Configuration:

| Run | Assignment solver | Fleet planner | Resource model | Pricing model | Notes |
| --- | --- | --- | --- | --- | --- |
| space_time_astar | python | space_time_astar | none | manual | fleet planner: space_time_astar |
| prioritized_astar | python | prioritized_astar | none | manual | fleet planner: prioritized_astar |

Outcome metrics:

| Run | Completed | Generated | Completion | Revenue | Penalties | Net profit | Late | Penalized | Resource holds | Safety holds | Sep conflicts | Min sep m | Route failures | A* failures | Budget exhaust. | Tick p95 ms | Tick max ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| space_time_astar | 3 | 16 | 0.250 | 124.96 | 45.57 | 79.39 | 2 | 2 | 0 | 0 | 0 | 5.00 | 0 | 0 | 0 | 35.31 | 200.99 |
| prioritized_astar | 3 | 16 | 0.250 | 124.96 | 45.57 | 79.39 | 2 | 2 | 0 | 0 | 0 | 5.00 | 0 | 0 | 0 | 37.53 | 197.51 |

### feature_presets (seed 0)

Feature-preset comparison: baseline, basic resource model, ride-hailing pricing and deadline/penalty risk.

Planner is fixed. Resource and pricing presets keep the assignment solver fixed; deadline risk is only read by the optional market/game solvers, so the risk variant switches the assignment solver to a risk-aware policy.

Config: ticks=80, drones=4, orders=16, planning_horizon=48, queue_limit=8, pending_limit=32, max_wait=80.

Input trace SHA-256: `81c7d2477a035bceab37ad607259e1e0b4d57fe7d69a73c5401045acc561d81c`; order count: 16; same input trace across runs: True.

Configuration:

| Run | Assignment solver | Fleet planner | Resource model | Pricing model | Notes |
| --- | --- | --- | --- | --- | --- |
| baseline | python | space_time_astar | none | manual | manual rewards and no resource layer |
| basic_resource | python | space_time_astar | basic | manual | adds the basic payload/battery resource layer |
| ride_hailing_pricing | python | space_time_astar | none | ride_hailing | adds ride-hailing pricing; supplied rewards are replaced at admission |
| deadline_penalty_risk | auction | space_time_astar | none | manual | shared trace already carries deadlines/penalties; because only optional market/game policies read deadline risk, the risk variant switches to a risk-aware solver |

Outcome metrics:

| Run | Completed | Generated | Completion | Revenue | Penalties | Net profit | Late | Penalized | Resource holds | Safety holds | Sep conflicts | Min sep m | Route failures | A* failures | Budget exhaust. | Tick p95 ms | Tick max ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| baseline | 3 | 16 | 0.250 | 124.96 | 45.57 | 79.39 | 2 | 2 | 0 | 0 | 0 | 5.00 | 0 | 0 | 0 | 32.28 | 226.69 |
| basic_resource | 6 | 16 | 0.500 | 207.68 | 79.47 | 128.21 | 4 | 4 | 0 | 0 | 0 | 6.12 | 0 | 0 | 0 | 37.56 | 198.12 |
| ride_hailing_pricing | 3 | 16 | 0.250 | 149.60 | 45.57 | 104.03 | 2 | 2 | 0 | 0 | 0 | 5.00 | 0 | 0 | 0 | 33.76 | 196.72 |
| deadline_penalty_risk | 6 | 16 | 0.500 | 210.90 | 67.23 | 143.67 | 4 | 4 | 0 | 0 | 0 | 6.12 | 0 | 0 | 0 | 90.15 | 176.75 |
