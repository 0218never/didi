"""Seeded live 3D stress benchmark. Timings are local observations, not guarantees."""
from __future__ import annotations
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import platform
import random
import statistics
import time

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.motion import fleet_segment_separation
from drone_swarm_sim.urban import demo_urban_scene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


def audit_tick(engine, before, submitted):
    """Inspect committed motion independently of engine conflict counters."""
    after = [d.position for d in engine.drones]
    separation = fleet_segment_separation(before, after) * engine.planner.voxel_size_m
    assert separation >= 2 * engine.radius_m - 1e-9, ('separation', engine.tick)
    assert len(set(after)) == len(after), ('vertex', engine.tick)
    for i, (a, b) in enumerate(zip(before, after)):
        assert sum(abs(x-y) for x,y in zip(a,b)) <= 1, ('nonlocal move', engine.tick)
        for j in range(i):
            assert not (a == after[j] and b == before[j] and a != b), ('edge', engine.tick)
        # Axis-aligned adjacent moves sweep precisely their two voxel cubes.
        # Check geometry directly, without calling planner.is_occupied.
        size = engine.planner.voxel_size_m
        for cell in (a,b):
            assert cell not in engine._blocked, ('dynamic obstacle cube', cell)
            assert all(0 <= cell[k] < (engine.planner.nx,engine.planner.ny,engine.planner.nz)[k] for k in range(3))
            for building in engine.scene.buildings:
                c = engine.radius_m
                hit = (cell[2]*size <= building['height']+c and
                       (cell[0]+1)*size+c >= building['x'] and
                       cell[0]*size-c <= building['x']+building['width'] and
                       (cell[1]+1)*size+c >= building['y'] and
                       cell[1]*size-c <= building['y']+building['depth'])
                assert not hit, ('building cube', cell)
    pending = {r['task_id'] for r in engine._pending if r['type']=='order'}
    assert set(engine._tasks).isdisjoint(pending)
    assert set(engine._tasks) | pending == submitted, ('accounting', engine.tick)
    statuses = Counter(t.status for t in engine._tasks.values())
    assert sum(statuses.values()) + len(pending) == len(submitted)
    for task in engine._tasks.values():
        if task.status == 'completed':
            assert task.delivery_path_length >= sum(abs(a-b) for a,b in zip(task.origin,task.destination)), ('path rationality',task.task_id)
            assert task.pickup_path_length >= 0
    owners = [d.task_id for d in engine.drones if d.task_id is not None]
    assert len(owners) == len(set(owners))
    assert set(owners) == {t.task_id for t in engine._tasks.values() if t.status in ('to_pickup','delivering')}
    assert all(engine._tasks[d.task_id].drone_id == d.drone_id for d in engine.drones if d.task_id is not None)
    return separation


def digest(engine):
    payload = {'state':engine.snapshot(include_trails=True),'events':engine.event_log}
    return hashlib.sha256(json.dumps(payload,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def run_profile(width=20, height=14, fleet=5, seed=0, ticks=120, replay=False, max_tick_ms=None):
    rng = random.Random(seed)
    config = SimulationConfig(drone_count=fleet, arrival_rate=0, seed=seed,
                              queue_limit=2*fleet, max_wait=80, planning_horizon=48)
    engine = UrbanSimulationEngine(demo_urban_scene(width,height), config,
                                   voxel_size_m=2., max_altitude_m=16.,
                                   pending_limit=max(16,2*fleet),max_expansions=12000)
    free = [(x,y,z) for z in range(engine.planner.nz) for y in range(engine.planner.ny)
            for x in range(engine.planner.nx) if not engine.planner.is_occupied((x,y,z))]
    endpoints = rng.sample(free,min(24,len(free)))
    submitted, trace, durations = set(), [], []
    overflow = attempts = 0
    min_sep = math.inf
    stop = max(1,ticks//2)
    backlog_at_stop = None
    recovery_tick = None
    active_obstacle = None
    obstacles_added = obstacles_removed = 0
    for tick in range(ticks):
        if active_obstacle is not None and tick % 13 == 10:
            engine.update_obstacles(remove=[active_obstacle])
            active_obstacle = None
            obstacles_removed += 1
        if active_obstacle is None and tick < stop and tick % 13 == 3:
            occupied = {d.position for d in engine.drones}
            candidates = [p for p in free if p not in occupied and p not in endpoints]
            active_obstacle = rng.choice(candidates)
            engine.update_obstacles(add=[active_obstacle])
            obstacles_added += 1
        count = 0
        if tick < stop:
            count = 4*fleet if tick in (0,max(1,stop//2)) else (max(1,fleet//4) if tick%4==0 else 0)
        for index in range(count):
            attempts += 1
            # A shared hub creates contention, while most pickups are distributed.
            origin = endpoints[0] if index%4==0 else rng.choice(endpoints)
            destination = rng.choice(endpoints)
            while destination == origin:
                destination = rng.choice(endpoints)
            if len(engine._pending) >= engine.pending_limit:
                overflow += 1
                continue
            try:
                submitted.add(engine.add_order(origin,destination,priority=rng.randrange(3)))
            except OverflowError:
                overflow += 1
        before = [d.position for d in engine.drones]
        audit_tick(engine,before,submitted)  # Includes accepted inputs awaiting the tick.
        original_snapshot = engine.snapshot
        engine.snapshot = lambda **kwargs: None
        start = time.perf_counter_ns()
        try:
            engine.step()
        finally:
            durations.append((time.perf_counter_ns()-start)/1e6)
            engine.snapshot = original_snapshot
        min_sep = min(min_sep,audit_tick(engine,before,submitted))
        if replay:
            trace.append(digest(engine))
        backlog = sum(t.status in ('waiting','to_pickup','delivering') for t in engine._tasks.values())
        if tick == stop-1:
            backlog_at_stop = backlog
        if tick >= stop and recovery_tick is None and backlog == 0:
            recovery_tick = engine.tick
    metrics = engine.result()
    replay_verified = False
    if replay:
        log = json.loads(json.dumps(engine.session_log))
        clone = UrbanSimulationEngine.from_session_log(dict(log, inputs=[]),ticks=0)
        inputs = log['inputs']
        cursor = 0
        for tick in range(ticks):
            while cursor<len(inputs) and inputs[cursor]['effective_tick']==tick:
                row=inputs[cursor]
                if row['type']=='order':
                    clone.add_order(row['origin'],row['destination'],task_id=row['task_id'],priority=row['priority'])
                else:
                    clone.update_obstacles(row['add'],row['remove'])
                cursor+=1
            clone.step()
            assert digest(clone)==trace[tick], ('replay trace',tick)
        assert clone.snapshot(include_trails=True)==engine.snapshot(include_trails=True)
        assert clone.event_log==engine.event_log
        replay_verified = True
    ordered = sorted(durations)
    return dict(config=dict(width=width,height=height,fleet=fleet,seed=seed,ticks=ticks,
                            voxel_size_m=2,max_altitude_m=16,planning_horizon=48,max_expansions=12000,
                            injection_stop_tick=stop,pending_limit=engine.pending_limit,queue_limit=engine.limit),
                metrics=metrics,tick_ms=dict(min=min(durations),median=statistics.median(durations),
                p95=ordered[math.ceil(.95*len(ordered))-1],max=max(durations)),
                timing_scope='step excluding snapshot serialization, input injection and independent audit',
                informational_threshold_ms=max_tick_ms,
                ticks_over_threshold=sum(t>max_tick_ms for t in durations) if max_tick_ms else None,
                overflow_scope='harness preflight rejects excess pending commands without mutating engine caches',
                attempted_orders=attempts,pending_overflow=overflow,pending_overflow_rate=overflow/attempts if attempts else 0,
                independent_minimum_separation_m=min_sep,safety_violations=0,
                obstacles_added=obstacles_added,obstacles_removed=obstacles_removed,
                replay_verified=replay_verified,trace_sha256=trace[-1] if trace else digest(engine),
                pickup_legs=sum(t.pickup_path_length>0 for t in engine._tasks.values()),
                backlog_at_injection_stop=backlog_at_stop,
                backlog_final=metrics['waiting_tasks']+metrics['in_service_tasks'],
                backlog_recovery_ticks=recovery_tick-stop if recovery_tick is not None else None,
                recovery_observed=recovery_tick is not None)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--quick',action='store_true',help='one seed and 5-drone demo profile')
    parser.add_argument('--ticks',type=int,default=120)
    parser.add_argument('--seeds',type=int,default=3)
    parser.add_argument('--max-tick-ms',type=float,default=None,help='informational local threshold only')
    parser.add_argument('--output',type=Path,default=Path('outputs/urban_benchmark.json'))
    args=parser.parse_args()
    if args.ticks<1 or args.seeds<1:
        parser.error('ticks and seeds must be positive')
    configs=[(20,14,5)] if args.quick else [(w,h,n) for w,h in ((20,14),(30,20)) for n in (5,20,32)]
    results=[]
    for width,height,fleet in configs:
        for seed in range(1 if args.quick else args.seeds):
            row=run_profile(width,height,fleet,seed,args.ticks,replay=fleet==5 and seed==0,max_tick_ms=args.max_tick_ms)
            results.append(row)
            print(f'{width}x{height} fleet={fleet} seed={seed} completed={row["metrics"]["completed_tasks"]} p95_ms={row["tick_ms"]["p95"]:.2f}',flush=True)
    report=dict(schema_version=1,metadata=dict(python=platform.python_version(),platform=platform.platform(),
                quick=args.quick,seeds=1 if args.quick else args.seeds,
                note='Deterministic seeded algorithm simulation. Wall-clock timings depend on this machine. Recovery is observed only within the configured horizon.'),profiles=results)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
    print(args.output)


if __name__=='__main__':
    main()

