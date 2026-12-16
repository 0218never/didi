# Advisory Proposal: Didi-Style Dynamic Drone Dispatch Simulation with Interactive Order Control

- **Status:** advisory / planning input only. Nothing in this document has been implemented.
- **Snapshot date:** 2026-12-14 (Asia/Shanghai).
- **Project root:** `E:\桌面\ds-didi`.
- **Intended reader:** an LLM or engineer continuing this project.
- **Sources:** the user's new goal, the reference list `input/drone-swarm-refs.md`, the evaluation handoff `input/drone-swarm-eval.md` / `.json`, the current implementation, and an independent audit performed on this snapshot.
- **How to read this:** sections 1–4 state the goal and the evidence; sections 5–6 are recommendations. Decisions listed in section 8 belong to the human owner, not to the implementing model.

---

## 0. Executive summary

The current prototype is a fast, deterministic, collision-free **offline** simulator: seeded or replayed requests, centralized assignment, prioritized space-time A*, route reuse, backpressure, and playback-oriented visualization. It already meets the earlier performance and correctness targets (for example, 30×20 with 20 drones over 300 ticks averages about 0.46 s in a 20-seed sweep with zero conflicts).

The new goal is different in kind: it asks for a **Didi-style operational simulation** in which new orders can be injected at any moment, are matched in real time, can be cancelled or reassigned, and are visible in an **interactive interface**; the environment may stay simplified, but the operational flow must be complete and extensible.

Recommended direction:

1. Keep the existing engine's conflict-free planning core and its determinism guarantee.
2. Convert the one-shot `run_simulation` loop into a **steppable, event-sourced session engine**.
3. Complete the **order lifecycle** (cancellation, pre-pickup timeout reassignment, commitment window) and the missing operational metrics.
4. Add **demand-driven idle repositioning** beyond the current one-step yielding.
5. Build a thin **server/adapter and interactive UI** for live order injection, cancellation, dispatch visibility and replanning.
6. Defer physical dynamics, reinforcement learning and standard MAPF benchmark integration; they are not required for flow completeness.

The single most important constraint is that every new dynamic feature must preserve the project's existing invariants (section 1.4).

---

## 1. Goal and scope

### 1.1 New target

Build a simulation that reproduces the *operational principles* of ride-hailing dispatch on a drone fleet:

- a passenger (user) creates an order (pickup + destination) at any time;
- a drone accepts the order (in this centralized model, assignment is effectively acceptance);
- dispatch and route planning react in real time, including replanning after new demand, cancellation, timeout or assignment change;
- the owner can observe and control the system from an interactive interface;
- the environment is simplified, but the **end-to-end order flow is complete and extensible**.

### 1.2 Simplified on purpose vs. must be complete

| Keep simplified | Must be complete |
|---|---|
| 2D four-connected grid; unit speed | Order creation at arbitrary ticks, not only random arrival |
| Discrete tick clock | Full order state machine and accounting |
| Centralized dispatcher and planner | Live dispatch, assignment, cancellation, timeout and reassignment |
| One drone serves one order at a time | Real-time replanning with conflict validation |
| Auto-acceptance by drones (no driver preferences) | Live UI with order injection, pause/step/speed, dispatch and state visibility |
| No pooling, pricing, battery, payload, flight dynamics, ROS or 3D | Deterministic event log and replay of interactive sessions |
| Simplified demand model | Policy plug-ins and same-trace comparisons |

### 1.3 Out of scope for now (deferred)

- Physical fidelity: PX4/ROS/Gazebo, aerodynamics, battery, payload.
- Learning-based dispatch: PettingZoo, MARLlib, MAPPO.
- Standard benchmark integration: MovingAI MAPF maps, RHCR port, OR-Tools CP-SAT online optimization.
- Multi-order pooling, pricing/surge, driver reputation, 3D/airspace layering.
- These belong to later branches; they must not block the interactive flow.

### 1.4 Non-negotiable invariants (carry over from the evaluation handoff)

1. `trajectory_conflicts == 0` for every configuration; a non-zero value is a model bug.
2. Same seed / same event input across processes produces byte-identical `summary` and `tasks`.
3. No drone permanently holds a task it can never reach.
4. Every plan is conflict-checked against **all** other drones, including stationary/idle ones, over the full planning horizon.
5. A drone moves at most one cell per tick, and reservation time indexing matches execution time indexing.

---

## 2. Current state (verified snapshot)

### 2.1 Implemented capabilities

| Area | Present in the workspace |
|---|---|
| Demand | Seeded Bernoulli arrivals (at most one per tick) or JSON scenario replay; scenario export |
| Dispatch | Centralized Hungarian (Python), optional SciPy, greedy baseline; waiting-age discount; unreachable pairs excluded |
| Planning | Prioritized space-time A*; vertex and edge-swap reservations; feasibility prechecks; stationary-tail dominance pruning; route reuse; one-step idle yielding |
| Orders | Assignment, pickup, delivery, completion; unassigned requests can be rejected (admission cap) or expired (`max_wait`) |
| Backpressure | `queue_limit` with hysteresis (`resume_at`), `max_wait`, peak queue, admitted-completion metric |
| Observability | Completion/admitted completion, waiting/assigned/pickup times, P95 pickup wait, path efficiency, conflicts, blocked events, A* search/precheck/reuse statistics |
| Visualization | Static SVG, JSON, interactive HTML replay (play/pause/scrub/speed), queue-comparison page |
| Validation | 28 unit tests, benchmark script, 60-run seed sweep (3 profiles × 20 seeds), replay round-trip test |
| Solver option | SciPy 1.15.3 + NumPy 1.26.4 pinned in `requirements-scipy.txt`, isolated in `.venv` |
| Repository hygiene | `.gitignore` only; no git repository, no LICENSE, no CI |

### 2.2 Measured evidence (this snapshot)

- 30×20, 20 drones, 300 ticks, arrival probability 0.30, uncapped: **20-seed sweep mean 0.455 s, max 0.53 s, zero conflicts, zero exhausted A\* searches**.
- Fixed `fleet20` scenario (30×20, 20 drones, 300 ticks, 84 requests): 76 completed, 8 still in service at the end, 0 conflicts, 165 A\* searches with 0 failures, 56 pre-check rejections, 2,112 route reuses, 56 blocked drone-ticks forming 5 intervals, P95 pickup wait 20 ticks.
- 16×12, 10 drones, 400 ticks, arrival probability 0.30: 20-seed sweep total 3.62 s.
- 16×12, 5 drones, 400 ticks, arrival probability 0.60: 20-seed sweep total 2.91 s; uncapped run completes 160/248 with P95 wait 166 ticks.
- All 60 sweep runs report zero conflicts; 28 tests pass (the optional SciPy test skips when SciPy is absent and passes in `.venv`).

### 2.3 Known gaps (relative to the new goal)

1. **One-shot run only.** `run_simulation` consumes a fixed schedule and cannot accept orders mid-run.
2. **Assignments are never released.** A task is bound to a drone permanently; there is no pre-pickup timeout or reassignment.
3. **No cancellation.** No order can be cancelled by the user.
4. **No commitment window.** Every tick the dispatcher can re-decide, but there is no lease semantics or reassignment cooldown.
5. **No demand-driven repositioning.** Only local one-step idle yielding exists; idle drones do not move toward future demand.
6. **Missing operational metrics.** No utilization, no deadhead/loaded split, no reassignment count, no order funnel.
7. **Visualization is playback only.** The HTML replay shows recorded results; it is not a live control surface and cannot inject orders.
8. **No service layer.** There is no session abstraction, HTTP/SSE/WebSocket adapter, or front-end control panel.
9. **No policy plug-in boundary.** Dispatch is a function with a solver switch, not a swappable strategy interface for same-trace comparison.
10. **No deadlock resolution.** A full fleet with no feasible move can wait indefinitely.
11. **A\* heuristic is Manhattan**; the cached true-distance BFS is used for dispatch/prechecks, not as the search heuristic. There is no explicit expansion budget; cost is controlled by stationary-tail pruning.
12. **Hygiene:** no git repository, LICENSE or CI.

---

## 3. Didi-to-drone mapping

| Ride-hailing concept | Drone simulation | Current | Recommended target |
|---|---|---|---|
| Passenger places request | Order injection at any tick | Random/scenario only | UI click/form injection, any tick |
| Driver accepts | Idle drone matched by dispatch | Automatic assignment | Auto-accept default; optional accept delay / reject extension |
| Dispatch matching | Centralized batch assignment | Hungarian / greedy / SciPy | Add commitment window, reassignment policy, extensible cost terms |
| Trip in progress | Pickup then delivery | Implemented | Keep |
| Passenger cancels | Order cancellation | Missing | Pre-pickup cancel releases drone and triggers replanning |
| Timeout / reassignment | Commitment window expiry runs another match | Missing | Implement pre-pickup reassignment with cooldown |
| Supply–demand balancing | Idle repositioning toward demand | One-step yielding only | Multi-step demand-driven rebalancing |
| Peak management | Admission/backpressure | Implemented (`queue_limit`, `max_wait`) | Extend semantics for cancel/reassign |
| Live tracking | Simulation dashboard | Static SVG + offline replay | Live interactive front end |
| Pricing / pooling | Multi-order / pricing | Not modeled | Excluded for now; keep extension points |

---

## 4. Gap analysis

### 4.1 Compared with the original goal: add, keep, defer

**Add / implement (new for the Didi-style goal)**

1. Event-sourced input and order injection at arbitrary ticks.
2. Order state machine with cancellation, expiry, rejection and reassignment.
3. Commitment window (assignment lease) and reassignment cooldown.
4. Pre-pickup timeout reassignment and cancellation-driven replanning.
5. Demand-driven idle repositioning.
6. Operational metrics: utilization, deadhead/loaded distance, reassignment count, order funnel.
7. Real-time service layer and interactive front end.
8. Policy plug-in interface and same-trace A/B comparison.
9. Event log with deterministic replay of live sessions.

**Keep (already built or previously prioritized)**

- Space-time A*, reservation correctness, route reuse, feasibility prechecks.
- Backpressure and expiry mechanics.
- Scenario files, benchmark harness, seed sweep, replay tests.
- Conflict-free and determinism invariants.

**Defer (previously listed in the roadmap, not required now)**

- PX4/ROS physical base, PettingZoo/MAPPO, MovingAI, RHCR, OR-Tools, 3D, battery, pooling, pricing.

> Note on priorities: the earlier roadmap placed reassignment/repositioning in P1 and UI later. The new interactive goal makes the lifecycle (cancel/timeout/reassign) and the control surface **co-equal priorities** with the engine refactor.

### 4.2 Compared with the current implementation: what to continue

| Work item | Existing anchor | Concrete change |
|---|---|---|
| Steppable session | `simulation.py` `run_simulation` | Extract `SimulationEngine.step()`, inject/cancel methods, event log; keep `run_simulation` as a compatibility wrapper |
| Order domain model | `models.py` `Task` | Add states, priority/deadline (optional), cancel/reassign timestamps and counters |
| Assignment lease | `dispatch.py` `assign_tasks` | Commitment window, timeout detection, reassignment cooldown, "takeover" rule |
| Cancellation | absent | Release drone if not yet picked up; invalidate route; replan |
| Timeout reassignment | absent | Return order to queue; reserve cooldown; count reassignment |
| Utilization/deadhead metrics | `simulation.py` summary | Busy drone-ticks / total; loaded vs empty movement |
| Idle repositioning | `planner.py` `yield_idle` | Heatmap/target-cell planning for idle drones, multi-step |
| Live UI | `visualize.py`, `replay.html` | Server adapter + live front end (see 5.7) |
| Policy interface | `dispatch.py` `_solve` | Replace with strategy protocol and registry |
| Deadlock handling | `planner.py` | Detect full-fleet/no-safe-move states and apply an explicit policy |
| Hygiene | repository root | Initialize git, add LICENSE, minimal CI |

---

## 5. Recommended architecture

### 5.1 Separation of concerns

```
Engine (pure Python, stdlib, deterministic, no I/O)
    step(), inject order, cancel order, snapshot, event log
        ↓ (adapter)
Service/session layer (HTTP + SSE/WebSocket; auto-run loop; locking)
        ↓
Browser UI (map, order board, controls, metrics, event feed)
```

The engine must remain headless and deterministic. The service layer owns wall-clock scheduling and fan-out; the UI is replaceable. Offline benchmark runs must call the engine directly.

### 5.2 Order state machine (recommended)

```
CREATED -> QUEUED -> ASSIGNED -> PICKED_UP -> DELIVERING -> COMPLETED
            |            |
            |            +--(cancel before pickup)--> CANCELLED
            |            +--(takeover timeout)------> QUEUED (reassign_count += 1)
            +--(admission reject)------------------> REJECTED
            +--(max wait expired)------------------> EXPIRED
            +--(cancel while queued)---------------> CANCELLED
```

- `assigned` means the drone is en route to pickup.
- Reassignment is `ASSIGNED -> QUEUED -> ASSIGNED` with a cooldown until a new assignment is allowed.
- Default policy recommendation: cancellation allowed only before pickup; once picked up, the delivery completes (to keep the model simple). This is an open decision (section 8).

### 5.3 Event model (recommended)

Events carry a tick and are applied at a deterministic point in the tick loop:

- Order events: `order_created`, `order_rejected`, `order_expired`, `order_cancelled`.
- Assignment events: `order_assigned`, `order_reassigned`, `order_accepted` (if acceptance delay is modeled).
- Lifecycle events: `picked_up`, `delivered`.
- Fleet events: `route_replanned`, `route_reused`, `blocked`, `idle_repositioned`.
- Tick boundary: `tick_completed` (counts and snapshot).

An interactive session is fully described by its initial config + the ordered input events. Replaying those events from the same seed must reproduce the run.

### 5.4 Engine API sketch (illustrative)

```python
engine = SimulationEngine(config, grid, starts, seed=...)
engine.add_order(origin, destination, priority=0, deadline=None, tick=now)
engine.cancel_order(order_id)
result = engine.step()          # applies events, dispatches, plans, advances one tick
snapshot = engine.snapshot()    # drones, orders, queue, metrics, recent events
engine.event_log                # append-only, replayable
```

Key semantics to fix explicitly:

- Events arriving during a tick are applied at the tick boundary; injection during a paused state takes effect on the next `step()`.
- Assignment happens after arrivals are admitted and before planning.
- Cancellation invalidates the drone's current path and forces replanning in the same tick.
- Reassignment uses the same queue as new orders, with cooldown enforced.

### 5.5 Policy plug-in interface

```python
class Assigner(Protocol):
    def assign(self, orders, drones, grid, state) -> list[tuple[int, int]]: ...
```

- Existing implementations: greedy, Python Hungarian, SciPy Hungarian.
- Future: auction, CP-SAT (offline benchmark only).
- Cost-function caution from the earlier audit: in this model `ETA` and empty-travel `D` coincide (unit speed, no congestion); a waiting-age term is a column constant and does not change matching among equal-sized sets (it affects which orders are admitted when demand exceeds supply); congestion and regional-imbalance terms need operational definitions before they are meaningful. Do not add terms merely to mirror the Didi formula.

### 5.6 Suggested module mapping

| File | Change |
|---|---|
| `models.py` | Order states, event dataclasses, counters |
| `simulation.py` | Extract engine; keep `run_simulation` wrapper |
| `dispatch.py` | Assignment lease/timeout, strategy interface |
| `planner.py` | Replan triggers; repositioning; deadlock policy |
| `visualize.py` | Keep static SVG/replay; reuse rendering primitives |
| new service module | Sessions, auto-run loop, HTTP/SSE endpoints |
| new front end | Map, order form, event feed, metrics, controls |
| tests | Injection, cancel, reassign, determinism, API, invariants |
| `benchmark.py` | Add operational metrics and policy comparisons |

### 5.7 Service / UI recommendation

**Option A (recommended initially): stdlib `http.server` + Server-Sent Events + vanilla JS/Canvas.**

- Keeps the engine and runtime dependency-free; SciPy remains optional.
- Endpoints (suggested): `POST /api/orders`, `POST /api/orders/{id}/cancel`, `POST /api/control` (step/pause/resume/speed/policy), `GET /api/state`, `GET /api/events` (SSE).
- Single-session, single-user is sufficient for the immediate goal.
- Must serialize engine access (one lock; auto-run loop and API calls must not interleave).

**Option B: FastAPI/uvicorn + React (or similar).** More polished and multi-client capable, but adds dependencies and front-end tooling. Recommended only if multi-user dashboards or heavy analytics are needed. The engine boundary makes later migration straightforward.

---

## 6. Roadmap and acceptance criteria

### S1 — Session engine

- Deliverables: steppable engine, inject/cancel API, event log, replay of an event sequence, compatibility wrapper for offline runs.
- Acceptance:
  - All existing tests pass; conflicts remain 0.
  - Replaying an event log reproduces the online run byte-for-byte.
  - The existing benchmark results remain valid or any drift is documented.

### S2 — Order lifecycle

- Deliverables: cancellation, pre-pickup timeout reassignment, commitment window, reassignment cooldown, priority field support.
- Acceptance:
  - Cancelling a pre-pickup order releases its drone and allows immediate reassignment.
  - Timeout triggers exactly one reassignment per window and increments the counter; the cooldown is respected.
  - Task accounting remains exact (generated = waiting + in service + completed + rejected + expired + cancelled).
  - Invariants 1–5 hold.

### S3 — Metrics and repositioning

- Deliverables: utilization, loaded/deadhead distance, reassignment count, order funnel, demand heatmap; idle repositioning.
- Acceptance:
  - Same event trace yields a comparison table for at least greedy vs Hungarian vs SciPy.
  - Repositioning improves P95 pickup wait on a hotspot scenario without regressing conflicts or determinism.
  - Performance target: 30×20 / 20 drones / 300 ticks remains comfortably under 1 s headless.

### S4 — Live server and UI

- Deliverables: session server, SSE/WebSocket event stream, browser UI with map, order creation by clicking pickup and destination (form alternative), order list with states, live dispatch feed, cancel button, pause/step/resume/speed, metrics panel.
- Acceptance:
  - While paused or running, a UI-created order appears as queued and is assigned at the next dispatch opportunity; the event is visible in the feed.
  - Cancelling a pre-pickup order releases the drone and updates the map within the next tick.
  - Injected orders, policy changes and speed changes never bypass the engine's tick semantics.
  - Average per-tick latency (engine + adapter) is acceptable for the chosen speed setting and does not block the UI.
  - The replay of the session's event log reproduces the state.

### S5 — Policy comparison and hardening

- Deliverables: strategy registry, same-trace comparison reports, documentation, git repository, LICENSE, minimal CI, expanded tests.
- Acceptance:
  - A reproducible report compares policies on one injected/recorded demand trace, including rejected/expired/cancelled orders in total-service scoring.
  - CI runs unit tests and the benchmark smoke case.

---

## 7. Metrics to add

- Order funnel per tick and cumulative: created, admitted, rejected, queued, assigned, picked up, delivered, cancelled, expired, reassigned.
- Wait time: mean, P50, P95 for pickup, over all pickups and separately for completed orders.
- Utilization: busy drone-ticks / total drone-ticks (explicitly define "busy").
- Movement: loaded vs deadhead (empty) distance; path efficiency.
- Dispatch: assignment/reassignment counts, commitment-window expirations, cooldown blocks.
- Fleet: idle time, repositioning moves, blocked events.
- Planning: searches started/succeeded/failed, expansions, precheck rejections, routes reused, conflicts.
- Service quality: completion over all demand, admitted completion rate, ETA prediction error if ETA is modeled.

Always report total-service metrics alongside admitted-completion metrics, because admission control can make the latter look better by serving fewer orders.

---

## 8. Open decisions for the human owner

1. **Time semantics:** keep deterministic discrete ticks with the UI auto-running at N ticks/second, or use wall-clock time? Recommendation: discrete ticks.
2. **Acceptance:** auto-accept by drones, or model a short accept delay / rejection? Recommendation: auto-accept now; extension point later.
3. **Cancellation after pickup:** forbid, or allow with a defined action (return to origin / nearest depot / drop)? Recommendation: pre-pickup only for now.
4. **UI stack:** stdlib server + vanilla JS (zero new runtime deps), or FastAPI + React? Recommendation: Option A first.
5. **Priority/deadline/SLA:** are orders priority-ranked or deadline-bearing? If yes, define the cost and admission impact.
6. **Persistence:** JSON event log per session, SQLite, or none? Recommendation: JSON log for replay and tests.
7. **Dependency policy:** keep the engine stdlib-only and SciPy optional in a dev/benchmark environment? Recommendation: yes.
8. **Repository governance:** initialize git, add LICENSE, decide license before accepting external contributions.
9. **Scope of future branches:** when, if ever, to add pooling/pricing or physical fidelity.

---

## 9. Risks and pitfalls

- **Dynamic input breaks reservation invariants** if cancellation/reassignment does not invalidate cached paths and reservations. Route changes must go through the planner and re-validation.
- **Determinism vs. live interaction:** events must be applied in stable order at tick boundaries; random generation must remain seeded and separate from user events.
- **Threading:** the auto-run loop and API calls share the engine; serialize them and avoid UI-triggered mutation mid-step.
- **Metric validity:** waiting-age terms in the assignment cost are column-constant; ETA equals distance in a unit-speed model; utilization needs an explicit definition. Do not draw conclusions from undefined proxies.
- **Scalability:** per-tick replanning is currently cheap at 20 drones, but interactive clients may inject many orders or run at high speeds; benchmark before claiming support for larger fleets.
- **Realism gap:** auto-accept, no driver preferences, and no physical dynamics are intentional simplifications; document them so results are not over-interpreted.
- **No version control:** create a baseline repository before the refactor so behavior changes can be audited.

---

## 10. Guidance for the consuming LLM

- Treat this document as **advice**, not as an approval to skip decisions in section 8.
- Read the current sources and tests before modifying anything: `README.md`, `IMPLEMENTATION_PLAN.md`, `drone_swarm_sim/*.py`, `tests/`, `benchmark.py`, `compare_queues.py`, `input/drone-swarm-eval.md`.
- Preserve the five invariants and the deterministic replay property in every change.
- Prefer small, test-backed increments; update `README.md` and `IMPLEMENTATION_PLAN.md` with every behavior change, and extend `outputs/` reports instead of silently changing definitions.
- Do not introduce out-of-scope dependencies or physical/RL components without explicit direction; keep the engine dependency-free and SciPy optional.
- Do not remove existing scenarios, benchmarks or replay artifacts; keep backward compatibility via the `run_simulation` wrapper.
- When an implementation choice is ambiguous (for example cancellation-after-pickup or the UI stack), state the assumption or ask the owner rather than silently embedding it.

---

## Appendix A — Verification commands

```powershell
python -m unittest discover -s tests -v
python benchmark.py
python benchmark.py --seeds 20
python compare_queues.py
.\.venv\Scripts\python.exe run_simulation.py --scenario scenarios/fleet20.json --solver scipy --output outputs/scipy
```

## Appendix B — Key current artifacts

- `input/drone-swarm-refs.md` — reference pool.
- `input/drone-swarm-eval.md` / `.json` — evaluation handoff and roadmap.
- `drone_swarm_sim/` — engine modules.
- `scenarios/default.json`, `scenarios/fleet20.json`, `scenarios/peak.json` — fixed traces.
- `outputs/benchmark.json`, `outputs/sweep.json`, `outputs/queue_comparison.json` — benchmark evidence.
- `outputs/fleet20/simulation_result.html` — interactive replay (playback only, not live control).
