"""Temporary read-only cProfile probe for the 3D urban step engine.

Run from the repository root:
    .venv\\Scripts\\python.exe outputs\\_perf_profile.py dense
    .venv\\Scripts\\python.exe outputs\\_perf_profile.py light

It only imports and calls benchmark_urban.run_profile (never the benchmark CLI)
and never writes to the repository. Monkeypatches are process-local and restore
nothing persistent.
"""
from __future__ import annotations
import argparse
import cProfile
import platform
import pstats
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from benchmark_urban import run_profile  # noqa: E402
from drone_swarm_sim.urban_session import UrbanSimulationEngine  # noqa: E402

ENGINES = []
_ORIG_INIT = UrbanSimulationEngine.__init__


def _capturing_init(self, *args, **kwargs):
    _ORIG_INIT(self, *args, **kwargs)
    ENGINES.append(self)


UrbanSimulationEngine.__init__ = _capturing_init


def _base(filename):
    if filename in ('~', '<string>', '<built-in>'):
        return filename
    return Path(filename).name


def _sort_top(stats, field, n=15):
    rows = list(stats.stats.items())
    rows.sort(key=lambda kv: (-kv[1][2 if field == 'tt' else 3], -kv[1][3 if field == 'tt' else 2],
                              kv[0]))
    return rows[:n]


def _print_top(stats, field, title, n=15):
    print(f'\n--- {title} (top {n}) ---')
    print(f'{"tottime_s":>10} {"cumtime_s":>10} {"ncalls":>10}  function')
    for (filename, lineno, func), (cc, nc, tt, ct, _callers) in _sort_top(stats, field, n):
        print(f'{tt:10.3f} {ct:10.3f} {nc:10d}  {_base(filename)}:{lineno}({func})')


def _agg(stats, predicate):
    tt = ct = 0.0
    calls = 0
    for (filename, lineno, func), (cc, nc, tti, cti, _callers) in stats.stats.items():
        if predicate(_base(filename), func):
            tt += tti
            ct += cti
            calls += nc
    return tt, ct, calls


def _exact(stats, base, func):
    rows = [v for (filename, _lineno, name), v in stats.stats.items()
            if _base(filename) == base and name == func]
    if not rows:
        return 0, 0, 0, 0
    cc, nc, tt, ct, _callers = rows[0]
    return nc, tt, ct, cc


def _print_callers(stats, base, func, title):
    print(f'\n--- {title}: callers (cumulative time attributed, s) ---')
    contributions = {}
    for (filename, lineno, name), value in stats.stats.items():
        if _base(filename) == base and name == func:
            for (cf, cl, cname), cv in value[4].items():
                key = f'{_base(cf)}:{cl}({cname})'
                acc = contributions.setdefault(key, [0, 0.0, 0.0])
                acc[0] += cv[1]
                acc[1] += cv[2]
                acc[2] += cv[3]
            break
    for key, (calls, tti, cti) in sorted(contributions.items(), key=lambda kv: -kv[1][2]):
        print(f'{key:52s} calls={calls:9d} tottime_attributed={tti:8.3f}s '
              f'cumtime_attributed={cti:8.3f}s')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('dense', 'light'))
    parser.add_argument('--ticks', type=int, default=60)
    parser.add_argument('--skip-timing', action='store_true')
    args = parser.parse_args()
    if args.mode == 'dense':
        width, height, fleet = 20, 14, 32
    else:
        width, height, fleet = 20, 14, 5

    print(f'config: {width}x{height} fleet={fleet} seed=0 ticks={args.ticks} replay=False')
    print(f'python={platform.python_version()} platform={platform.platform()}')
    print('note: benchmark_urban.run_profile stubs engine.snapshot during step() and runs an '
          'independent audit_tick outside step(); the whole call is profiled.')

    # --- Unprofiled calibration pass -------------------------------------
    wall = None
    result = None
    if not args.skip_timing:
        t0 = time.perf_counter()
        result = run_profile(width, height, fleet, 0, args.ticks, replay=False)
        wall = time.perf_counter() - t0
        tm = result['tick_ms']
        print(f'\nunprofiled wall={wall:.3f}s  tick_ms(min/median/p95/max)='
              f'{tm["min"]:.3f}/{tm["median"]:.3f}/{tm["p95"]:.3f}/{tm["max"]:.3f}  '
              f'completed={result["metrics"]["completed_tasks"]}')

    # --- Profiled pass ---------------------------------------------------
    profiler = cProfile.Profile()
    t0 = time.perf_counter()
    profiled_result = profiler.runcall(run_profile, width, height, fleet, 0, args.ticks, replay=False)
    profiled_wall = time.perf_counter() - t0
    stats = pstats.Stats(profiler)
    total = stats.total_tt  # sum of tottime == total profiled time
    print(f'\nprofiled wall={profiled_wall:.3f}s  sum(tottime)={total:.3f}s  '
          f'entries={len(stats.stats)}')
    print(f'profiled tick_ms(min/median/p95/max)='
          f'{profiled_result["tick_ms"]["min"]:.3f}/{profiled_result["tick_ms"]["median"]:.3f}/'
          f'{profiled_result["tick_ms"]["p95"]:.3f}/{profiled_result["tick_ms"]["max"]:.3f}')

    _print_top(stats, 'tt', 'TOP 15 by internal time (tottime)')
    _print_top(stats, 'ct', 'TOP 15 by cumulative time (cumtime)')

    # --- Targeted function numbers --------------------------------------
    print('\n--- targeted functions ---')
    for base, func in [('voxel_fleet.py', 'plan_fleet_3d'), ('voxel_fleet.py', 'search'),
                       ('voxel_fleet.py', 'distance'), ('voxel_fleet.py', 'safe'),
                       ('voxel_planner.py', 'is_occupied'), ('voxel_planner.py', 'in_bounds'),
                       ('voxel_planner.py', '_static_occupied'),
                       ('voxel_planner.py', 'plan'),
                       ('urban_session.py', 'step'), ('urban_session.py', '_dispatch'),
                       ('urban_session.py', 'snapshot'), ('urban_session.py', '_distance_map'),
                       ('urban_session.py', '_distance'), ('urban_session.py', '_routes_valid'),
                       ('urban_session.py', 'add_order'), ('urban_session.py', 'update_obstacles'),
                       ('motion.py', 'minimum_segment_separation'),
                       ('motion.py', 'fleet_segment_separation'),
                       ('benchmark_urban.py', 'audit_tick'), ('benchmark_urban.py', 'digest')]:
        nc, tt, ct, cc = _exact(stats, base, func)
        if nc:
            print(f'{base}:{func:32s} ncalls={nc:9d} tottime={tt:8.3f}s cumtime={ct:8.3f}s '
                  f'({100*ct/total:6.2f}% of T)')

    # --- Category tottime decomposition (additive, no double counting) ---
    categories = [
        ('planning code (voxel_fleet.py)', lambda b, f: b == 'voxel_fleet.py'),
        ('occupancy code (voxel_planner.py)', lambda b, f: b == 'voxel_planner.py'),
        ('other engine (urban_session/motion/urban/...)',
         lambda b, f: b in {'urban_session.py', 'motion.py', 'urban.py', 'dispatch.py'}),
        ('harness (benchmark_urban.py)', lambda b, f: b == 'benchmark_urban.py'),
    ]
    print('\n--- tottime category breakdown ---')
    assigned = set()
    for label, predicate in categories:
        tt, ct, calls = _agg(stats, predicate)
        print(f'{label:46s} tottime={tt:8.3f}s ({100*tt/total:5.2f}% of T) '
              f'cumtime={ct:8.3f}s calls={calls}')
    stdlib_tt = 0.0
    for (filename, lineno, func), (cc, nc, tt, ct, _callers) in stats.stats.items():
        b = _base(filename)
        if b not in {'voxel_fleet.py', 'voxel_planner.py', 'urban_session.py', 'motion.py',
                     'urban.py', 'dispatch.py', 'benchmark_urban.py'}:
            stdlib_tt += tt
    print(f'{"everything else (stdlib/builtins)":46s} tottime={stdlib_tt:8.3f}s '
          f'({100*stdlib_tt/total:5.2f}% of T)')

    _nc, step_tt, step_ct, _ = _exact(stats, 'urban_session.py', 'step')
    _nc, plan_tt, plan_ct, _ = _exact(stats, 'voxel_fleet.py', 'plan_fleet_3d')
    _nc, audit_tt, audit_ct, _ = _exact(stats, 'benchmark_urban.py', 'audit_tick')
    print('\n--- shares ---')
    print(f'plan_fleet_3d cumtime / total profiled time = {plan_ct:.3f}/{total:.3f} = '
          f'{100*plan_ct/total:.2f}%')
    if step_ct:
        print(f'plan_fleet_3d cumtime / step cumtime      = {plan_ct:.3f}/{step_ct:.3f} = '
              f'{100*plan_ct/step_ct:.2f}%')
        print(f'step cumtime - plan_fleet_3d cumtime      = {step_ct-plan_ct:.3f}s '
              f'({100*(step_ct-plan_ct)/step_ct:.2f}% of step)')
        print(f'step cumtime / total profiled time        = {100*step_ct/total:.2f}%')
    print(f'audit_tick (harness verification) cumtime = {audit_ct:.3f}s '
          f'({100*audit_ct/total:.2f}% of T)')

    # --- Who calls the hot functions (cumulative time attributed to callers) ---
    _print_callers(stats, 'voxel_planner.py', 'is_occupied', 'is_occupied')
    _print_callers(stats, 'motion.py', 'minimum_segment_separation', 'minimum_segment_separation')
    _print_callers(stats, 'motion.py', 'fleet_segment_separation', 'fleet_segment_separation')

    # --- result counters --------------------------------------------------
    m = profiled_result['metrics']
    keys = ['planning_calls', 'astar_searches', 'astar_failures', 'search_expansions',
            'search_share_exhaustions', 'budget_exhaustions', 'route_reuses',
            'route_failures', 'safety_holds', 'completed_tasks', 'generated_tasks',
            'distance_cache_hits', 'distance_maps_built', 'distance_cells_expanded']
    print('\n--- engine counters from result() ---')
    print(' '.join(f'{k}={m.get(k)}' for k in keys))

    print('\n--- snapshot cost outside profiler (same final engine state) ---')
    if ENGINES:
        engine = ENGINES[-1]
        for trails in (False, True):
            samples = []
            for _ in range(7):
                t0 = time.perf_counter()
                engine.snapshot(include_trails=trails)
                samples.append((time.perf_counter() - t0) * 1000)
            print(f'snapshot(include_trails={trails}): median={statistics.median(samples):.3f}ms '
                  f'min={min(samples):.3f}ms max={max(samples):.3f}ms')
        t0 = time.perf_counter()
        engine.result()
        print(f'result(): {(time.perf_counter()-t0)*1000:.3f}ms')
    else:
        print('engine capture failed')


if __name__ == '__main__':
    main()
