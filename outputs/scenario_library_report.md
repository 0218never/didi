# Scenario library report

- Library: `scenarios/library.json` (version p0-exp-01-v1, schema 1)
- Library SHA-256: `898b2cdad3075cfc285839d96f3e30fc8a208f35f66ff7559d4415eef5820abe`
- Generated (UTC): 2026-12-22T09:51:05+00:00
- Runner: `run_scenario_library.py` v1.0.0; Python 3.10.2; platform `Windows-10-10.0.26200-SP0`; git `f2b35ccb7f14b8452fb5a9fdaa53ae65b7df8d30`
- Selection: scenarios=None, quick=False, repeat=1
- Result: **10 passed, 0 failed** of 10 executed; 6 skipped ({'planned': 6})

## Summary

| Scenario | Family | Engine | Status | Completed/Generated | Admission | Completion | Revenue | Penalties | Net profit | Overall profit | Safety holds | Conflicts | Min sep m | Wall s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| continuous_normal_baseline | normal_baseline | continuous | passed | 9/9 | 1 | 1 | 122.4 | 0 | 122.4 | - | 0 | 0 | 0.3265 | 1.142 |
| continuous_peak_surge | peak_surge | continuous | passed | 21/24 | 1 | 0.875 | 392.6 | 21.7 | 370.9 | - | 0 | 0 | 0.808 | 4.381 |
| continuous_heterogeneous_fleet | heterogeneous_fleet | continuous | passed | 12/12 | 1 | 1 | 210.8 | 0 | 210.8 | - | 0 | 0 | 0.9852 | 1.302 |
| continuous_facility_charging | facility_charging | continuous | passed | 10/10 | 1 | 1 | 152.6 | 0 | 152.6 | - | 0 | 0 | 0.7883 | 1.094 |
| continuous_low_battery_emergency | low_battery_emergency | continuous | passed | 7/8 | 1 | 0.875 | 94.87 | 0 | 94.87 | - | 0 | 0 | 2.203 | 0.956 |
| continuous_dynamic_obstacles | dynamic_obstacles | continuous | passed | 12/12 | 1 | 1 | 193.2 | 0 | 193.2 | - | 0 | 0 | 1.447 | 1.276 |
| continuous_settlement_cost | settlement_cost | continuous | passed | 8/8 | 1 | 1 | 114.9 | 0 | 114.9 | 96.63 | 0 | 0 | 3.549 | 0.7608 |
| continuous_lifecycle_maintenance | lifecycle_maintenance | continuous | passed | 8/8 | 1 | 1 | 128 | 0 | 128 | - | 0 | 0 | 2.952 | 1.19 |
| legacy_voxel_baseline | legacy_voxel_baseline | voxel | passed | 8/8 | 1 | 1 | 101.3 | 0 | 101.3 | - | 0 | 0 | 2 | 0.2164 |
| continuous_scale_stress | scale_stress | continuous | passed | 23/26 | 1 | 0.8846 | 393 | 6.06 | 386.9 | - | 0 | 0 | 0.6296 | 7.28 |

`Overall profit` is the settlement-aware measure and is only present when `settlement_model=basic`; `net_profit` keeps the legacy revenue-minus-penalties definition. `-` means the field is not available for that engine or layer.

## Executed scenarios

### `continuous_normal_baseline` - PASSED

Baseline continuous-city operations on the demo scene with default scheduling, manual pricing and no opt-in constraint layers. Regression anchor for the current continuous engine.

- Family: `normal_baseline`; engine: `continuous`; seed: 101; ticks: 80; fleet: 3
- Scenario hash: `17fc4ec00c5b2d195d2cf1bfa9ca844f579ffc786bde22458a6f6de2c3c39edb`; config hash: `0f5879edc1540aee6f121736890f36172fda3878961c841b8f95073a379702db`; trace hash: `71b67fbdf37bf2a0f6d1710a34a477cccde72fb4e7d833adedcc654b4592576b`
- Engine config fingerprint: `sha256:c1577d38c5b792f2ddd3043c1b453c5d04517481d8a2d61ef46d656bc677b6fe`
- Event log SHA-256: `7937bfe453279050835d5dce9663643402e16fac7ab02d6bb92f9d445eb95ce6`; run digest: `930fc7ffb91e2d727a1d92206b0fb1853f32678a97319294117dbcba49465d81`
- Event log: [outputs/scenario_library_report_events/continuous_normal_baseline.jsonl](outputs/scenario_library_report_events/continuous_normal_baseline.jsonl)
- Order trace: 9 orders; ticks 0..30; supplied reward 122.404544; deadlines 9; late penalties 9
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 0, status ignored 0, emergency events 0, charge started 0
- Wall time: 1.141629 s; per-tick ms mean/p50/p95/max = 12.12/5.544/59.58/82.34
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 9 |
| Orders | admissions | 9 |
| Orders | completed_tasks | 9 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 0 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 1 |
| Orders | response_time_avg | 14 |
| Orders | response_time_p95 | 34 |
| Orders | busy_utilization | 0.675 |
| Orders | path_efficiency | 0.8397 |
| Economics | revenue | 122.4 |
| Economics | penalties | 0 |
| Economics | net_profit | 122.4 |
| Economics | late_completed_tasks | 0 |
| Economics | penalized_tasks | 0 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 0 |
| Resource and emergency | emergency_returns | 0 |
| Resource and emergency | emergency_landings | 0 |
| Resource and emergency | emergency_alternate_landings | 0 |
| Resource and emergency | low_battery_holds | 0 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 0 |
| Obstacles, facility and lifecycle | obstacles_removed | 0 |
| Obstacles, facility and lifecycle | obstacle_events | 0 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 0 |
| Obstacles, facility and lifecycle | charge_started | 0 |
| Obstacles, facility and lifecycle | charge_finished | 0 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 0.3265 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 30 |
| Planning and search | planning_calls | 80 |
| Planning and search | planned | 210 |
| Planning and search | failed | 30 |
| Planning and search | deadhead_distance_m | 109.3 |
| Planning and search | loaded_distance_m | 120.8 |
| Planning and search | reposition_distance_m | 0 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 9/9 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=9, accounted terminal+active=9, successfully queued=9 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=0.326525 vs required 2*radius_m=0.300000 |
| expect_completed_tasks_min | PASS | actual=9, required minimum=5 |

Notes:

- Manual pricing: the runner supplies the distance-formula reward; the engine does not reprice it.
- No opt-in layer is enabled, so resource/emergency/obstacle/settlement fields are null or zero by design.

### `continuous_peak_surge` - PASSED

High-load continuous scenario with repeated order bursts, a bounded admission queue, heterogeneous priorities and tight deadline/late-penalty economics. Exercises queueing, admission hysteresis and service under contention without claiming a specific service-level target.

- Family: `peak_surge`; engine: `continuous`; seed: 202; ticks: 100; fleet: 5
- Scenario hash: `cfb9778514e47f1be6772289e927f85b17185e17f6a94c7214d93664ab508105`; config hash: `801181fe75689e0392f92037a51814bab081551dd72f1e83900431678c49c355`; trace hash: `04ed259cbdfb9ceb0e83cf86ebd314710a3c737063226edc3d6abe022bee233c`
- Engine config fingerprint: `sha256:8427f03da7777d4fc1f01fb6654a5bfc5ddd69589ed393d93170337bafde5147`
- Event log SHA-256: `4f3e2f4895d9a86064a829f83eebda64210e31709b1de05ecf1321f590385fae`; run digest: `5937730b90d20536c5c8b70385787a3736b51ef7aab726adf5fcb69505c55eda`
- Event log: [outputs/scenario_library_report_events/continuous_peak_surge.jsonl](outputs/scenario_library_report_events/continuous_peak_surge.jsonl)
- Order trace: 24 orders; ticks 0..60; supplied reward 432.812152; deadlines 24; late penalties 24
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 0, status ignored 0, emergency events 0, charge started 0
- Wall time: 4.380842 s; per-tick ms mean/p50/p95/max = 42.21/18.75/111.1/131.5
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 24 |
| Orders | admissions | 24 |
| Orders | completed_tasks | 21 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 1 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 2 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 0.875 |
| Orders | response_time_avg | 13.17 |
| Orders | response_time_p95 | 32 |
| Orders | busy_utilization | 0.898 |
| Orders | path_efficiency | 0.8991 |
| Economics | revenue | 392.6 |
| Economics | penalties | 21.7 |
| Economics | net_profit | 370.9 |
| Economics | late_completed_tasks | 3 |
| Economics | penalized_tasks | 4 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 0 |
| Resource and emergency | emergency_returns | 0 |
| Resource and emergency | emergency_landings | 0 |
| Resource and emergency | emergency_alternate_landings | 0 |
| Resource and emergency | low_battery_holds | 0 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 0 |
| Obstacles, facility and lifecycle | obstacles_removed | 0 |
| Obstacles, facility and lifecycle | obstacle_events | 0 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 0 |
| Obstacles, facility and lifecycle | charge_started | 0 |
| Obstacles, facility and lifecycle | charge_finished | 0 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 0.808 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 117 |
| Planning and search | planning_calls | 100 |
| Planning and search | planned | 365 |
| Planning and search | failed | 135 |
| Planning and search | deadhead_distance_m | 262.5 |
| Planning and search | loaded_distance_m | 325.8 |
| Planning and search | reposition_distance_m | 0 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 24/24 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=24, accounted terminal+active=24, successfully queued=24 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=0.808035 vs required 2*radius_m=0.300000 |
| expect_completed_tasks_min | PASS | actual=21, required minimum=8 |
| expect_penalized_or_expired_min | PASS | actual=5, required minimum=1 |

Notes:

- queue_limit=10 with resume_at=5 keeps the admission queue bounded; max_wait=45 expires waiting orders.
- Late penalties are fraction-of-reward random draws, so economic outcomes depend on both routing delay and deadline draws.

### `continuous_heterogeneous_fleet` - PASSED

Basic payload/battery resource layer with four per-drone profiles (two light and two heavy drones). Heavy orders are infeasible for light drones and must be matched only to capable aircraft; profile batteries and recharge rates differ.

- Family: `heterogeneous_fleet`; engine: `continuous`; seed: 303; ticks: 90; fleet: 4
- Scenario hash: `543e424d569fc317d88ed5873c13f1c8aec606db68de91742cefa6566f111b10`; config hash: `88847c26d3ddafc6181772f0f54fb96dae997aa31cd25fbe9e46fbd0e5d758fc`; trace hash: `79a7a11e79ab239bf4612976e8fd180138f6e7f04229fa7714e13c1c1e14998d`
- Engine config fingerprint: `sha256:230a64fc4f7a000eec238fc99157cf602f6d74a45777e5c927e974c383149d07`
- Event log SHA-256: `941bc5d8576a9b9e6f4852fae89472f83d061191e7450c5fa2495ddd35baecd3`; run digest: `1003d90bb817edf3aa144927d500cd303837e4ad7847efd8d96effe041d019ed`
- Event log: [outputs/scenario_library_report_events/continuous_heterogeneous_fleet.jsonl](outputs/scenario_library_report_events/continuous_heterogeneous_fleet.jsonl)
- Order trace: 12 orders; ticks 0..46; supplied reward 210.813894; deadlines 12; late penalties 12
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 0, status ignored 0, emergency events 0, charge started 0
- Wall time: 1.30159 s; per-tick ms mean/p50/p95/max = 12.78/7.122/39.23/43.23
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 12 |
| Orders | admissions | 12 |
| Orders | completed_tasks | 12 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 0 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 1 |
| Orders | response_time_avg | 10.33 |
| Orders | response_time_p95 | 29 |
| Orders | busy_utilization | 0.6222 |
| Orders | path_efficiency | 0.8093 |
| Economics | revenue | 210.8 |
| Economics | penalties | 0 |
| Economics | net_profit | 210.8 |
| Economics | late_completed_tasks | 0 |
| Economics | penalized_tasks | 0 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 9 |
| Resource and emergency | emergency_returns | 0 |
| Resource and emergency | emergency_landings | 0 |
| Resource and emergency | emergency_alternate_landings | 0 |
| Resource and emergency | low_battery_holds | 0 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 0 |
| Obstacles, facility and lifecycle | obstacles_removed | 0 |
| Obstacles, facility and lifecycle | obstacle_events | 0 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 0 |
| Obstacles, facility and lifecycle | charge_started | 0 |
| Obstacles, facility and lifecycle | charge_finished | 0 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 0.9852 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 24 |
| Planning and search | planning_calls | 90 |
| Planning and search | planned | 336 |
| Planning and search | failed | 24 |
| Planning and search | deadhead_distance_m | 165.9 |
| Planning and search | loaded_distance_m | 175.1 |
| Planning and search | reposition_distance_m | 0 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 12/12 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=12, accounted terminal+active=12, successfully queued=12 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=0.985191 vs required 2*radius_m=0.300000 |
| battery_within_bounds | PASS | checked 4 drones; violations=[] |
| expect_completed_tasks_min | PASS | actual=12, required minimum=5 |
| expect_resource_infeasible_pairs_min | PASS | actual=9, required minimum=1 |

Notes:

- Every profile carries all six resource settings, so no profile value silently falls back to the engine-level defaults.
- Speed, tick length, planning horizon and separation remain fleet-wide; only the six resource settings are per drone.

### `continuous_facility_charging` - PASSED

Basic facility layer with three home pads (one per drone), basic resources and a restricted battery so that idle drones return home, dock and recharge. Exercises pad reservation/occupancy and charge events.

- Family: `facility_charging`; engine: `continuous`; seed: 404; ticks: 110; fleet: 3
- Scenario hash: `4100927a03efe6a04c23d12221b29b83d39fc6b6e304f8c2dccaa94d215df434`; config hash: `46c9071ab876e88556cdc1d58a93f7b351c40d9894cf1c36755f4872ef4a8231`; trace hash: `034a502461ba93559cafed35d64772877a703c48e9e161ddd94b78e687c12f81`
- Engine config fingerprint: `sha256:b9f7e59c5ea2b1b68617c9f4edf66387757e97de65b00aa060acbda11241f66f`
- Event log SHA-256: `eaff4e06c84b5c31e2700942fd93de82b9e37b947ae2b8543b2c375074ce7014`; run digest: `2310bc69d9d6b255f38a6f59aa3f5c92639d076c0e2524f2fa6190252a2c28d6`
- Event log: [outputs/scenario_library_report_events/continuous_facility_charging.jsonl](outputs/scenario_library_report_events/continuous_facility_charging.jsonl)
- Order trace: 10 orders; ticks 0..50; supplied reward 152.554556; deadlines 10; late penalties 10
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 0, status ignored 0, emergency events 0, charge started 3
- Wall time: 1.09373 s; per-tick ms mean/p50/p95/max = 8.579/4.491/26.46/45.83
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 10 |
| Orders | admissions | 10 |
| Orders | completed_tasks | 10 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 0 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 1 |
| Orders | response_time_avg | 8.2 |
| Orders | response_time_p95 | 18 |
| Orders | busy_utilization | 0.4879 |
| Orders | path_efficiency | 0.7941 |
| Economics | revenue | 152.6 |
| Economics | penalties | 0 |
| Economics | net_profit | 152.6 |
| Economics | late_completed_tasks | 0 |
| Economics | penalized_tasks | 0 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 0 |
| Resource and emergency | emergency_returns | 0 |
| Resource and emergency | emergency_landings | 0 |
| Resource and emergency | emergency_alternate_landings | 0 |
| Resource and emergency | low_battery_holds | 0 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 0 |
| Obstacles, facility and lifecycle | obstacles_removed | 0 |
| Obstacles, facility and lifecycle | obstacle_events | 0 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 34 |
| Obstacles, facility and lifecycle | charge_started | 3 |
| Obstacles, facility and lifecycle | charge_finished | 3 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 0.7883 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 24 |
| Planning and search | planning_calls | 110 |
| Planning and search | planned | 306 |
| Planning and search | failed | 24 |
| Planning and search | deadhead_distance_m | 95.02 |
| Planning and search | loaded_distance_m | 139.8 |
| Planning and search | reposition_distance_m | 68.53 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 10/10 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=10, accounted terminal+active=10, successfully queued=10 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=0.788312 vs required 2*radius_m=0.300000 |
| battery_within_bounds | PASS | checked 3 drones; violations=[] |
| expect_completed_tasks_min | PASS | actual=10, required minimum=3 |
| expect_facility_charge_events_min | PASS | actual=3, required minimum=1 |

Notes:

- The three scene pads give each of the three drones a distinct home pad; starts=None selects pad positions first.
- Pad capacity=1 is the default slot count. Continuous separation still allows only one drone at a pad point at a time.

### `continuous_low_battery_emergency` - PASSED

Emergency model 'basic' with its prerequisites (basic resource and basic facility layers) and a tight battery. Long pad-to-pad missions are estimated feasible at dispatch but may need an emergency return/re-plan or an alternate landing as the real detour is flown.

- Family: `low_battery_emergency`; engine: `continuous`; seed: 505; ticks: 100; fleet: 3
- Scenario hash: `79a2410b2aa917c68f270da6a747aa1678533d003105e02e99162a6d937454be`; config hash: `383e750f6e876e8de35089f0255e90b2006132a2fd38d48185c78dc886ddf82b`; trace hash: `1996d1ad1df7221c7b3b9fff9f40dcddc8fa319f6398697b9c3ba7cb6a984701`
- Engine config fingerprint: `sha256:583af3664f5decde635f7e369b44fe3067f55e17308c2462031e3885c07999a2`
- Event log SHA-256: `50f7a330d0bf332e76ae522a61977e2697d1dbce10db9cc2e802552ab59717e1`; run digest: `07f5040d3efecd092cd129ee09c8b253a8087d39a4bcf56eb49d1ce858d64f97`
- Event log: [outputs/scenario_library_report_events/continuous_low_battery_emergency.jsonl](outputs/scenario_library_report_events/continuous_low_battery_emergency.jsonl)
- Order trace: 8 orders; ticks 0..42; supplied reward 111.851043; deadlines 8; late penalties 8
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 0, status ignored 0, emergency events 4, charge started 8
- Wall time: 0.956019 s; per-tick ms mean/p50/p95/max = 8.186/6.548/22.88/27.56
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 8 |
| Orders | admissions | 8 |
| Orders | completed_tasks | 7 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 1 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 0.875 |
| Orders | response_time_avg | 7.375 |
| Orders | response_time_p95 | 27 |
| Orders | busy_utilization | 0.4233 |
| Orders | path_efficiency | 0.8769 |
| Economics | revenue | 94.87 |
| Economics | penalties | 0 |
| Economics | net_profit | 94.87 |
| Economics | late_completed_tasks | 0 |
| Economics | penalized_tasks | 0 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 73 |
| Resource and emergency | emergency_returns | 2 |
| Resource and emergency | emergency_landings | 2 |
| Resource and emergency | emergency_alternate_landings | 2 |
| Resource and emergency | low_battery_holds | 1 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 0 |
| Obstacles, facility and lifecycle | obstacles_removed | 0 |
| Obstacles, facility and lifecycle | obstacle_events | 0 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 53 |
| Obstacles, facility and lifecycle | charge_started | 8 |
| Obstacles, facility and lifecycle | charge_finished | 7 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 2.203 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 9 |
| Planning and search | planning_calls | 100 |
| Planning and search | planned | 291 |
| Planning and search | failed | 9 |
| Planning and search | deadhead_distance_m | 27.54 |
| Planning and search | loaded_distance_m | 156.1 |
| Planning and search | reposition_distance_m | 114.4 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 8/8 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=8, accounted terminal+active=8, successfully queued=8 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=2.203304 vs required 2*radius_m=0.300000 |
| battery_within_bounds | PASS | checked 3 drones; violations=[] |
| expect_emergency_events_min | PASS | actual=4, required minimum=1 |

Notes:

- Emergency dispatch feasibility includes an up-front return-leg estimate but not actual detours; the deterministic monitor decides when to return, land at an alternate pad, requeue a pre-pickup order or hold.
- Low-battery holds are terminal in this P0 subset; a scenario can therefore end with some orders waiting even though no safety rule was bypassed.
- This exercises only the implemented emergency layer. Weather, autonomous faults and airspace triggers are not modelled.

### `continuous_dynamic_obstacles` - PASSED

World-coordinate AABB obstacles injected mid-run: one immediate corridor block added at tick 16 and removed at tick 40, and one future-scheduled north-lane block at tick 56 queued at tick 0. Orders continue throughout so routing, re-planning and wait behaviour are exercised.

- Family: `dynamic_obstacles`; engine: `continuous`; seed: 606; ticks: 90; fleet: 3
- Scenario hash: `b88a2e58dbc197e73eb9485240355e54625c565c5dc5d675c0cf792295561d97`; config hash: `44b5662c192bbbee358e0bd4433f93f1d410ce1d2185bf6a99f4674e8bf10e18`; trace hash: `674191cb0a05f1c52c51dbfc78c716368d6afb0357487ea1b8689483e21cb8e7`
- Engine config fingerprint: `sha256:898746d9d78be22d90b52616741ca20ad5ab6f513a178f4c5db764610fcbb4ac`
- Event log SHA-256: `bb2781b5d78a2695cc48aa1c3ad9b2c6c2f846bda053a756e05a9d86f5405349`; run digest: `3104327a7ae01689cfda883588d60d188887441f259bad3be09d8e9460add75b`
- Event log: [outputs/scenario_library_report_events/continuous_dynamic_obstacles.jsonl](outputs/scenario_library_report_events/continuous_dynamic_obstacles.jsonl)
- Order trace: 12 orders; ticks 0..54; supplied reward 193.211162; deadlines 12; late penalties 12
- Injections queued: 2 obstacle updates, 1 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 3, rejected 0, status changes 0, status ignored 0, emergency events 0, charge started 0
- Wall time: 1.275531 s; per-tick ms mean/p50/p95/max = 12.64/4.902/23.95/160.4
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 12 |
| Orders | admissions | 12 |
| Orders | completed_tasks | 12 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 0 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 1 |
| Orders | response_time_avg | 10.25 |
| Orders | response_time_p95 | 24 |
| Orders | busy_utilization | 0.7074 |
| Orders | path_efficiency | 0.8757 |
| Economics | revenue | 193.2 |
| Economics | penalties | 0 |
| Economics | net_profit | 193.2 |
| Economics | late_completed_tasks | 0 |
| Economics | penalized_tasks | 0 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 0 |
| Resource and emergency | emergency_returns | 0 |
| Resource and emergency | emergency_landings | 0 |
| Resource and emergency | emergency_alternate_landings | 0 |
| Resource and emergency | low_battery_holds | 0 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 2 |
| Obstacles, facility and lifecycle | obstacles_removed | 1 |
| Obstacles, facility and lifecycle | obstacle_events | 3 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 0 |
| Obstacles, facility and lifecycle | charge_started | 0 |
| Obstacles, facility and lifecycle | charge_finished | 0 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 1.447 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 14 |
| Planning and search | planning_calls | 90 |
| Planning and search | planned | 256 |
| Planning and search | failed | 14 |
| Planning and search | deadhead_distance_m | 127.2 |
| Planning and search | loaded_distance_m | 183.5 |
| Planning and search | reposition_distance_m | 0 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 12/12 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=12, accounted terminal+active=12, successfully queued=12 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=1.446866 vs required 2*radius_m=0.300000 |
| expect_completed_tasks_min | PASS | actual=12, required minimum=3 |
| expect_obstacle_events_min | PASS | actual=3, required minimum=2 |

Notes:

- Endpoint candidates inside any declared obstacle AABB (including the future scheduled one) are excluded before sampling, so orders are never created at a point that a declared obstacle will occupy.
- The engine has no time-indexed continuous roadmap: scheduled obstacles activate at their effective tick and routing reacts from then on.

### `continuous_settlement_cost` - PASSED

Basic settlement layer with explicit non-default rates, ride-hailing automatic order pricing and the basic resource layer. Exercises per-order cost records, platform commission, owner net, platform profit and overall profit identities.

- Family: `settlement_cost`; engine: `continuous`; seed: 707; ticks: 85; fleet: 3
- Scenario hash: `3250a7e48d8e0377cbc3d757b628d70ee8707f1636dc3fe6a910bc95c89c999a`; config hash: `84f63ec0b8cd3003da24adb9f75f60fa2cd1049d29ab6778d4218f893c905371`; trace hash: `b97f3d8e48edcbb8a067e6567c1384bf1c7c52a7e470dab6bb338d5b6f5c4b68`
- Engine config fingerprint: `sha256:8c9033ad1399c0933586546e2c082a9b15e167e7b455b851eaf8eb88c07a80c8`
- Event log SHA-256: `f071525457acfce92f81fb1ba1e0f49c52676c8216017d4b03667c0df0c80d5d`; run digest: `132e179fe5407db3dc4e3a86da08dc59b9e91816a1f85e984b4d7bdb5bc37b63`
- Event log: [outputs/scenario_library_report_events/continuous_settlement_cost.jsonl](outputs/scenario_library_report_events/continuous_settlement_cost.jsonl)
- Order trace: 8 orders; ticks 0..28; supplied reward 0.0; deadlines 8; late penalties 8
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 0, status ignored 0, emergency events 0, charge started 0
- Wall time: 0.760849 s; per-tick ms mean/p50/p95/max = 7.29/4.187/26.67/42.24
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 8 |
| Orders | admissions | 8 |
| Orders | completed_tasks | 8 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 0 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 1 |
| Orders | response_time_avg | 11.88 |
| Orders | response_time_p95 | 19 |
| Orders | busy_utilization | 0.5098 |
| Orders | path_efficiency | 0.8305 |
| Economics | revenue | 114.9 |
| Economics | penalties | 0 |
| Economics | net_profit | 114.9 |
| Economics | late_completed_tasks | 0 |
| Economics | penalized_tasks | 0 |
| Settlement (opt-in) | settled_tasks | 8 |
| Settlement (opt-in) | settled_completed_tasks | 8 |
| Settlement (opt-in) | settled_distance_m | 208.1 |
| Settlement (opt-in) | energy_cost | 2.081 |
| Settlement (opt-in) | charging_cost | 4 |
| Settlement (opt-in) | maintenance_cost | 3.2 |
| Settlement (opt-in) | battery_depreciation_cost | 1.04 |
| Settlement (opt-in) | pad_fee_cost | 2 |
| Settlement (opt-in) | insurance_cost | 1.2 |
| Settlement (opt-in) | labor_cost | 4.8 |
| Settlement (opt-in) | direct_cost | 18.32 |
| Settlement (opt-in) | platform_commission | 22.99 |
| Settlement (opt-in) | total_cost | 41.31 |
| Settlement (opt-in) | owner_net | 73.64 |
| Settlement (opt-in) | platform_profit | 22.99 |
| Settlement (opt-in) | overall_profit | 96.63 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 0 |
| Resource and emergency | emergency_returns | 0 |
| Resource and emergency | emergency_landings | 0 |
| Resource and emergency | emergency_alternate_landings | 0 |
| Resource and emergency | low_battery_holds | 0 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 0 |
| Obstacles, facility and lifecycle | obstacles_removed | 0 |
| Obstacles, facility and lifecycle | obstacle_events | 0 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 0 |
| Obstacles, facility and lifecycle | charge_started | 0 |
| Obstacles, facility and lifecycle | charge_finished | 0 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 3.549 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 12 |
| Planning and search | planning_calls | 85 |
| Planning and search | planned | 243 |
| Planning and search | failed | 12 |
| Planning and search | deadhead_distance_m | 95.09 |
| Planning and search | loaded_distance_m | 113 |
| Planning and search | reposition_distance_m | 0 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 8/8 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty; reward repriced by pricing_model=ride_hailing |
| order_funnel_accounts | PASS | generated=8, accounted terminal+active=8, successfully queued=8 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| settlement_ledger_consistent | PASS | result fields match settlement summary=True; identities=(True, True, True, True); settled_tasks=8 vs terminal tasks=8 |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=3.549230 vs required 2*radius_m=0.300000 |
| battery_within_bounds | PASS | checked 3 drones; violations=[] |
| expect_completed_tasks_min | PASS | actual=8, required minimum=3 |
| expect_settlement_records_min | PASS | actual=8, required minimum=1 |

Notes:

- ride_hailing overwrites the supplied reward with its formula, so the recorded trace reward differs from the generated one; the trace check treats this as expected repricing.
- Settlement is a simplified per-order accounting model in simulation currency, not a real financial statement.
- net_profit keeps the legacy revenue-minus-penalties definition; use overall_profit/owner_net/platform_profit for the settlement-aware view.

### `continuous_lifecycle_maintenance` - PASSED

Basic facility/resource layers with two manual maintenance commands submitted while all drones are idle at tick 0 (24 and 8 ticks). Exercises operational-status exclusion from dispatch, automatic maintenance expiry and resumption, and facility/charge coordination.

- Family: `lifecycle_maintenance`; engine: `continuous`; seed: 808; ticks: 100; fleet: 3
- Scenario hash: `4ec6a1229f63f64ca3c809ee62359fc21488c749e019535b0af1a66fa6955d4c`; config hash: `df17b885b30f75b92e0cb42f111e0cf9996153c495261cd1d4167188be76b0ef`; trace hash: `4f2740048742babb26146fbcd951adffdcc134243d8505de7a2bb49655b96528`
- Engine config fingerprint: `sha256:8186d055b111e365cef7dbe116cac346514e71f04e39865ae99e7cc065ebae75`
- Event log SHA-256: `a4970b137b28485c388ded760e45d0dbf9132bdefdf6e5699f342d02a879a895`; run digest: `633cc3ae66a1f9c970cff83d45ccad556a95d3dfacb77184c0c981e5c35aa930`
- Event log: [outputs/scenario_library_report_events/continuous_lifecycle_maintenance.jsonl](outputs/scenario_library_report_events/continuous_lifecycle_maintenance.jsonl)
- Order trace: 8 orders; ticks 0..56; supplied reward 127.974997; deadlines 8; late penalties 8
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 2 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 4, status ignored 0, emergency events 0, charge started 3
- Wall time: 1.190394 s; per-tick ms mean/p50/p95/max = 10.47/5.475/46.38/50.99
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 8 |
| Orders | admissions | 8 |
| Orders | completed_tasks | 8 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 0 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 1 |
| Orders | response_time_avg | 15.88 |
| Orders | response_time_p95 | 36 |
| Orders | busy_utilization | 0.5267 |
| Orders | path_efficiency | 0.8741 |
| Economics | revenue | 128 |
| Economics | penalties | 0 |
| Economics | net_profit | 128 |
| Economics | late_completed_tasks | 0 |
| Economics | penalized_tasks | 0 |
| Resource and emergency | resource_holds | 17 |
| Resource and emergency | resource_infeasible_pairs | 1 |
| Resource and emergency | emergency_returns | 0 |
| Resource and emergency | emergency_landings | 0 |
| Resource and emergency | emergency_alternate_landings | 0 |
| Resource and emergency | low_battery_holds | 0 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 0 |
| Obstacles, facility and lifecycle | obstacles_removed | 0 |
| Obstacles, facility and lifecycle | obstacle_events | 0 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 26 |
| Obstacles, facility and lifecycle | charge_started | 3 |
| Obstacles, facility and lifecycle | charge_finished | 3 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 4 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 2.952 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 23 |
| Planning and search | planning_calls | 100 |
| Planning and search | planned | 277 |
| Planning and search | failed | 23 |
| Planning and search | deadhead_distance_m | 124.9 |
| Planning and search | loaded_distance_m | 114.3 |
| Planning and search | reposition_distance_m | 55.21 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 8/8 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=8, accounted terminal+active=8, successfully queued=8 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=2.951682 vs required 2*radius_m=0.300000 |
| battery_within_bounds | PASS | checked 3 drones; violations=[] |
| expect_completed_tasks_min | PASS | actual=8, required minimum=4 |
| expect_lifecycle_changes_min | PASS | actual=4, required minimum=4 |

Notes:

- These are manual lifecycle commands, not automatic or probabilistic fault injection.
- Maintenance is queued while every drone is idle at tick 0, so both commands are accepted deterministically; expiry is automatic at the end of the configured duration.
- Maintenance itself carries no cost in this P0 subset.

### `legacy_voxel_baseline` - PASSED

Compatibility regression for the legacy UrbanSimulationEngine configured with its documented voxel defaults (2 m voxels, space-time A* fleet planner, hysteresis admission, linear trajectory, voxel collision, no resource/pricing opt-ins). Confirms legacy scenarios still run headlessly and are reported separately from the continuous engine.

- Family: `legacy_voxel_baseline`; engine: `voxel`; seed: 909; ticks: 80; fleet: 3
- Scenario hash: `3c10c0cdb1400d9a5621597c13d11b2f75708f23a01cd78de94b540c1ac94030`; config hash: `e2bfb63acc837076b6ab00b77aa4b0dac6c9506d0ec1c55d22065e3e6f57e833`; trace hash: `835070d4e0cae546de49967b21595be6918e01be6b4cfdd2005d40b38d693ec9`
- Engine config fingerprint: `None`
- Event log SHA-256: `7cc5224819bbe143b17edaccb22fa86a6739e5a19afb296e17694c13c0b6e1fc`; run digest: `75173122c6408ff1aa898477f6c368df426141d40bac839dc35100648d7c457f`
- Event log: [outputs/scenario_library_report_events/legacy_voxel_baseline.jsonl](outputs/scenario_library_report_events/legacy_voxel_baseline.jsonl)
- Order trace: 8 orders; ticks 0..42; supplied reward 101.2625; deadlines 8; late penalties 8
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 0, status ignored 0, emergency events 0, charge started 0
- Wall time: 0.216378 s; per-tick ms mean/p50/p95/max = 2.564/2.359/4.326/7.646
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 8 |
| Orders | admissions | 8 |
| Orders | completed_tasks | 8 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 0 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 1 |
| Orders | response_time_avg | 9.375 |
| Orders | response_time_p95 | 24 |
| Orders | busy_utilization | 0.4708 |
| Orders | path_efficiency | 1 |
| Economics | revenue | 101.3 |
| Economics | penalties | 0 |
| Economics | net_profit | 101.3 |
| Economics | late_completed_tasks | 0 |
| Economics | penalized_tasks | 0 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 0 |
| Obstacles, facility and lifecycle | facility_events | 0 |
| Obstacles, facility and lifecycle | charge_started | 0 |
| Obstacles, facility and lifecycle | charge_finished | 0 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 2 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 0 |
| Planning and search | planning_calls | 18 |
| Planning and search | astar_searches | 54 |
| Planning and search | astar_failures | 0 |
| Planning and search | search_expansions | 178 |
| Planning and search | precheck_rejections | 0 |
| Planning and search | budget_exhaustions | 0 |
| Planning and search | deadhead_distance_m | 106 |
| Planning and search | loaded_distance_m | 98 |
| Planning and search | reposition_distance_m | 0 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 8/8 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=8, accounted terminal+active=8, successfully queued=8 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=2.000000 vs required 2*radius_m=0.300000 |
| expect_completed_tasks_min | PASS | actual=8, required minimum=3 |

Notes:

- Engine options above equal the legacy defaults except voxel_size_m/max_altitude_m/pending_limit/max_expansions chosen for this bounded scene.
- The legacy engine has no config_fingerprint and no opt-in facility/emergency/settlement layers; those report fields are null and the runner still hashes the resolved configuration.
- Endpoint pools come from the largest 6-connected component of free voxels; rewards use Manhattan voxel distance times voxel_size_m.

### `continuous_scale_stress` - PASSED

Bounded scale/stress profile: six drones, 26 orders in six bursts, 100 ticks, a larger endpoint pool and tight randomized deadlines. Intended as a modest performance boundary probe, not a benchmark guarantee.

- Family: `scale_stress`; engine: `continuous`; seed: 1010; ticks: 100; fleet: 6
- Scenario hash: `cf2159fbc12f19d610ecdd719aba0f555f5757310fcff85923468b2bc37cc177`; config hash: `857a312fbe85a568e56f9ad3ed2fb9f0440b14d0124f58ec7e9c5f0045552814`; trace hash: `9dcded382240d93a3ae01da68d08af6058415dcf634bffd9215d1b489a51428c`
- Engine config fingerprint: `sha256:90c6c3c91a1bf3e05a2e17227774d643572b3ec465c4a990b978966ae4efd4b8`
- Event log SHA-256: `894a4e4236acb241ed421d879f74a7c495f7b51af04a78f6de422889e534f1a9`; run digest: `7176e9dcdcd8dac1266771dde408b6d81aa0674da2a278aca7f8fb846979630b`
- Event log: [outputs/scenario_library_report_events/continuous_scale_stress.jsonl](outputs/scenario_library_report_events/continuous_scale_stress.jsonl)
- Order trace: 26 orders; ticks 0..58; supplied reward 429.760509; deadlines 26; late penalties 26
- Injections queued: 0 obstacle updates, 0 obstacle schedules, 0 lifecycle commands; queue-time skips: 0
- Injection effects: obstacles updated 0, rejected 0, status changes 0, status ignored 0, emergency events 0, charge started 0
- Wall time: 7.28009 s; per-tick ms mean/p50/p95/max = 71.69/58.61/145.3/162.1
- Determinism: repeat_count=1, checked=False, matches=None

| Group | Metric | Value |
| --- | --- | --- |
| Orders | generated_tasks | 26 |
| Orders | admissions | 26 |
| Orders | completed_tasks | 23 |
| Orders | rejected_tasks | 0 |
| Orders | cancelled_tasks | 0 |
| Orders | expired_tasks | 0 |
| Orders | waiting_tasks | 0 |
| Orders | in_service_tasks | 3 |
| Orders | admission_rate | 1 |
| Orders | completion_rate | 0.8846 |
| Orders | response_time_avg | 15.36 |
| Orders | response_time_p95 | 33 |
| Orders | busy_utilization | 0.875 |
| Orders | path_efficiency | 0.7994 |
| Economics | revenue | 393 |
| Economics | penalties | 6.06 |
| Economics | net_profit | 386.9 |
| Economics | late_completed_tasks | 1 |
| Economics | penalized_tasks | 1 |
| Resource and emergency | resource_holds | 0 |
| Resource and emergency | resource_infeasible_pairs | 0 |
| Resource and emergency | emergency_returns | 0 |
| Resource and emergency | emergency_landings | 0 |
| Resource and emergency | emergency_alternate_landings | 0 |
| Resource and emergency | low_battery_holds | 0 |
| Resource and emergency | emergency_requeues | 0 |
| Obstacles, facility and lifecycle | obstacles_added | 0 |
| Obstacles, facility and lifecycle | obstacles_removed | 0 |
| Obstacles, facility and lifecycle | obstacle_events | 0 |
| Obstacles, facility and lifecycle | obstacle_rejections | 0 |
| Obstacles, facility and lifecycle | facility_events | 0 |
| Obstacles, facility and lifecycle | charge_started | 0 |
| Obstacles, facility and lifecycle | charge_finished | 0 |
| Obstacles, facility and lifecycle | lifecycle_status_changes | 0 |
| Obstacles, facility and lifecycle | lifecycle_ignored_commands | 0 |
| Safety | safety_holds | 0 |
| Safety | continuous_occupancy_holds | 0 |
| Safety | collisions | 0 |
| Safety | vertex_conflicts | 0 |
| Safety | edge_conflicts | 0 |
| Safety | separation_conflicts | 0 |
| Safety | trajectory_conflicts | 0 |
| Safety | minimum_separation_m | 0.6296 |
| Safety | dynamics_holds | 0 |
| Safety | trajectory_fallbacks | 0 |
| Safety | dynamics_fallbacks | 0 |
| Safety | route_failures | 165 |
| Planning and search | planning_calls | 100 |
| Planning and search | planned | 435 |
| Planning and search | failed | 165 |
| Planning and search | deadhead_distance_m | 307.7 |
| Planning and search | loaded_distance_m | 320.8 |
| Planning and search | reposition_distance_m | 0 |

| Check | Result | Detail |
| --- | --- | --- |
| order_trace_matches | PASS | 26/26 orders recorded with identical task_id/tick/endpoints/priority/weight/deadline/penalty |
| order_funnel_accounts | PASS | generated=26, accounted terminal+active=26, successfully queued=26 |
| order_ledger_balanced | PASS | order event ledger rebuilt from the event log is balanced |
| ledger_rebuild_matches_engine | PASS | engine order/safety ledgers equal the ledgers rebuilt from the event log |
| no_recorded_conflicts | PASS | collisions=0; vertex_conflicts=0; edge_conflicts=0; separation_conflicts=0 |
| safety_minimum_separation | PASS | minimum_separation_m=0.629604 vs required 2*radius_m=0.300000 |
| expect_completed_tasks_min | PASS | actual=23, required minimum=8 |

Notes:

- This is a roughly 6-drone / 26-order stress profile on the small demo scene, deliberately far below any claim of city-scale performance.
- Wall-clock timings are machine-local; use them only for same-machine comparisons.

## Skipped and planned

| Scenario | Family | Status | Reason |
| --- | --- | --- | --- |
| planned_bad_weather | bad_weather | planned | Not implemented: the engines have no weather field or weather option (wind/rain/visibility, speed/energy/availability coupling, weather-aware routing). A runnable scenario would fabricate unsupported behaviour. |
| planned_drone_fault | drone_fault | planned | Only manual lifecycle commands (maintenance/faulted/grounded/available) exist, covered by continuous_lifecycle_maintenance. There is no autonomous/probabilistic fault injection, fault taxonomy, detection or fault-triggered re-dispatch/emergency diversion model. |
| planned_pad_outage | pad_outage | planned | Not implemented: facility pads expose only static available/charging flags and capacity at construction. There is no runtime outage/closure, dynamic capacity or charger-failure API and no pad queue model. |
| planned_no_fly_zone | no_fly_zone | planned | Not implemented: there is no airspace-zone, temporary-restriction, approval or compliance model. The only geometry constraints are static scene buildings plus dynamic AABB/voxel obstacles. |
| planned_comm_loss | comm_loss | planned | Not implemented: no communication network, latency, loss or disconnected-operation/safety-fallback model exists. |
| planned_multi_operator | multi_operator | planned | Not implemented: the fleet is single-operator. There is no operator_id attribution, per-operator availability/reputation or multi-party settlement/split; the optional settlement layer only separates platform commission and owner net for the one fleet. |

## Limitations and determinism

- All results are seeded algorithm simulations, not evidence of real-world flight safety.
- Wall-clock timings are local observations and vary between machines and runs.
- Order endpoints are sampled from the engine's own free planner nodes / free voxels and from scene pads when requested; they are never buildings or declared obstacle volumes.
- Only manual lifecycle commands and engine-supported AABB/voxel dynamic obstacles are injected by this runner. No autonomous fault, weather, pad-outage, no-fly, comm-loss or multi-operator model exists; those families are listed as planned.
- Event logs written next to the report are the deterministic event projection; wall-clock decision latencies remain available in the run's ledger summary only.
- Markdown/JSON reports contain absolute-free, repo-relative paths where possible, but local environment strings (Python/platform) are recorded and differ by machine.
- Determinism digest scope: sha256 over the deterministic result, deterministic event log, generated order trace hash and engine config fingerprint; wall-clock timings and decision latencies are excluded
- Timing scope: local wall-clock per engine.step() on this machine, including step bookkeeping but excluding input injection, ledger building and event serialization; not a performance guarantee
