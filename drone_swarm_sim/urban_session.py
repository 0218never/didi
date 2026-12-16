"""Authoritative discrete 3D delivery sessions for algorithm experiments.

Admission counts waiting orders only. Assigned orders retain their capacity outside
that queue. Commands are bounded and applied in input order at step boundaries.
Waiting expiration is disabled when max_wait is None. Responses use pickup
minus admission ticks and path efficiency uses completed static shortest pickup
segments plus delivery distance divided by flown distance. Each pickup segment
ends at its actual handover or pickup position. Reassignment requires expired
commitment and a two-voxel improvement, or a stalled pickup. Delivery ownership
is immutable. Tick motion uses synchronized quintic easing at 2 m/s and 4 m/s²
limits. This model does not certify aircraft flight safety.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import asdict
from math import isfinite, ceil, floor
from collections import deque, OrderedDict
from collections.abc import Iterable, Mapping
from .motion import minimum_segment_separation, duration_for_limits

from .dispatch import _solve
from .models import (Drone, SimulationConfig, Task, apply_timeout_penalty,
                     is_task_late, task_deadline, validate_economics, validate_reward,
                     validate_weight)
from .policies import (SPACE_TIME_ASTAR_PLANNER, get_admission_policy,
                       get_assignment_policy, get_fleet_planner)
from .dynamics import get_dynamics_model
from .collision import ContinuousSceneMap, collision_model_names
from .pricing import (ManualPricingModel, resolve_pricing_model,
                      validate_pricing_settings)
from .resources import resolve_resource_model, validate_resource_settings
from .trajectory import get_trajectory_smoother
from .urban import UrbanScene
from .voxel_planner import Voxel3DPlanner
from .voxel_fleet import plan_fleet_3d


segment_separation = minimum_segment_separation
TRAJECTORY_SAMPLES = 16


class _ModulePlanFleet:
    """Default planner adapter that keeps the module-level plan_fleet_3d seam."""

    def plan(self, planner, requests, *, horizon, blocked=(),
             blocked_by_tick=None, max_expansions=50000,
             minimum_separation_m=0., stats=None, heuristic=None):
        return plan_fleet_3d(planner, requests, horizon=horizon, blocked=blocked,
                             blocked_by_tick=blocked_by_tick,
                             max_expansions=max_expansions,
                             minimum_separation_m=minimum_separation_m,
                             stats=stats, heuristic=heuristic)


class UrbanSimulationEngine:
    def __init__(self, scene: UrbanScene, config: SimulationConfig, *, starts=None,
                 voxel_size_m=1., max_altitude_m=20., radius_m=.15,
                 commitment_ticks=24, cooldown_ticks=5, pending_limit=None,
                 max_expansions=50000, fleet_planner='space_time_astar',
                 admission_policy='hysteresis', trajectory='linear',
                 dynamics='none', dynamics_max_speed_m_s=2.0,
                 dynamics_max_acceleration_m_s2=4.0,
                 collision_model='voxel',
                 resource_model='none',
                 resource_payload_capacity_kg=5.0,
                 resource_battery_capacity_wh=500.0,
                 resource_energy_per_meter_wh=1.0,
                 resource_payload_energy_factor=0.1,
                 resource_battery_reserve_fraction=0.1,
                 resource_idle_recharge_wh_per_tick=2.0,
                 pricing_model='manual',
                 pricing_base_fare=5.0,
                 pricing_per_meter=0.2,
                 pricing_weight_fee_per_kg=2.0,
                 pricing_priority_surcharge=0.2):
        if type(config.drone_count) is not int or config.drone_count < 1:
            raise ValueError('drone_count must be positive')
        if not isfinite(radius_m) or radius_m <= 0 or 2*radius_m > voxel_size_m:
            raise ValueError('radius must be positive and at most half a voxel')
        if commitment_ticks < 1 or cooldown_ticks < 0:
            raise ValueError('invalid commitment or cooldown')
        if config.max_wait is not None and config.max_wait < 1:
            raise ValueError('max_wait must be positive')
        if not isinstance(collision_model, str) or collision_model not in collision_model_names():
            raise ValueError(f'Unknown collision model: {collision_model!r}')
        self.collision_model_name = collision_model
        get_assignment_policy(config.solver)
        planner = get_fleet_planner(fleet_planner)
        self.fleet_planner_name = fleet_planner
        self._fleet_planner = (_ModulePlanFleet()
                               if planner is SPACE_TIME_ASTAR_PLANNER else planner)
        admission = get_admission_policy(admission_policy)
        self.admission_policy_name = admission_policy
        self._admission_policy = admission
        trajectory_smoother = get_trajectory_smoother(trajectory)
        self.trajectory_name = trajectory
        self._trajectory_smoother = trajectory_smoother
        for name, value in (('dynamics_max_speed_m_s', dynamics_max_speed_m_s),
                            ('dynamics_max_acceleration_m_s2', dynamics_max_acceleration_m_s2)):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not isfinite(value) or value <= 0):
                raise ValueError(f'{name} must be a finite positive number')
        dynamics_model = get_dynamics_model(dynamics)
        self.dynamics_name = dynamics
        self._dynamics_model = dynamics_model
        self.dynamics_max_speed_m_s = float(dynamics_max_speed_m_s)
        self.dynamics_max_acceleration_m_s2 = float(dynamics_max_acceleration_m_s2)
        if not isinstance(resource_model, str):
            raise ValueError(f'Unknown resource model: {resource_model!r}')
        resource_settings = validate_resource_settings(
            payload_capacity_kg=resource_payload_capacity_kg,
            battery_capacity_wh=resource_battery_capacity_wh,
            energy_per_meter_wh=resource_energy_per_meter_wh,
            payload_energy_factor=resource_payload_energy_factor,
            battery_reserve_fraction=resource_battery_reserve_fraction,
            idle_recharge_wh_per_tick=resource_idle_recharge_wh_per_tick)
        resource_model_impl = resolve_resource_model(resource_model, **resource_settings)
        self.resource_model_name = resource_model
        self.resource_name = resource_model
        self._resource_model = resource_model_impl
        self._resource_enabled = bool(getattr(
            resource_model_impl, 'enabled', resource_model != 'none'))
        self.resource_payload_capacity_kg = resource_settings['payload_capacity_kg']
        self.resource_battery_capacity_wh = resource_settings['battery_capacity_wh']
        self.resource_energy_per_meter_wh = resource_settings['energy_per_meter_wh']
        self.resource_payload_energy_factor = resource_settings['payload_energy_factor']
        self.resource_battery_reserve_fraction = resource_settings['battery_reserve_fraction']
        self.resource_idle_recharge_wh_per_tick = resource_settings['idle_recharge_wh_per_tick']
        if not isinstance(pricing_model, str):
            raise ValueError(f'Unknown pricing model: {pricing_model!r}')
        pricing_settings = validate_pricing_settings(
            base_fare=pricing_base_fare,
            per_meter=pricing_per_meter,
            weight_fee_per_kg=pricing_weight_fee_per_kg,
            priority_surcharge=pricing_priority_surcharge)
        pricing_model_impl = resolve_pricing_model(pricing_model, **pricing_settings)
        self.pricing_model_name = pricing_model
        self._pricing_model = pricing_model_impl
        self.pricing_base_fare = pricing_settings['base_fare']
        self.pricing_per_meter = pricing_settings['per_meter']
        self.pricing_weight_fee_per_kg = pricing_settings['weight_fee_per_kg']
        self.pricing_priority_surcharge = pricing_settings['priority_surcharge']
        self.scene, self.config = deepcopy(scene), deepcopy(config)
        self.planner = Voxel3DPlanner(self.scene, voxel_size_m=voxel_size_m,
                                      max_altitude_m=max_altitude_m, clearance_m=radius_m)
        self._collision_map = (
            ContinuousSceneMap(self.scene, max_altitude_m, voxel_size_m=voxel_size_m,
                               clearance_m=radius_m)
            if collision_model == 'continuous' else None)
        volume = self.planner.nx*self.planner.ny*self.planner.nz
        self._maximum_horizon = max(32, 2*volume+2*config.drone_count)
        if config.planning_horizon is not None and (type(config.planning_horizon) is not int or not 1 <= config.planning_horizon <= self._maximum_horizon):
            raise ValueError('planning_horizon must be positive and bounded by map volume')
        self.radius_m = radius_m
        self.max_wait = config.max_wait  # None explicitly disables waiting expiration.
        self.commitment_ticks, self.cooldown_ticks = commitment_ticks, cooldown_ticks
        self.max_expansions = max_expansions
        self.limit = config.queue_limit if config.queue_limit is not None else 2*config.drone_count
        if type(self.limit) is not int or self.limit < 1:
            raise ValueError('queue_limit must be positive')
        self.resume_at = self.limit//2 if config.resume_at is None else config.resume_at
        if not 0 <= self.resume_at < self.limit:
            raise ValueError('resume_at must be below queue_limit')
        self.pending_limit = pending_limit if pending_limit is not None else max(32, 4*self.limit)
        if type(self.pending_limit) is not int or self.pending_limit < 1:
            raise ValueError('pending_limit must be positive')
        if starts is None:
            starts = []
            for z in range(self.planner.nz):
                for y in range(self.planner.ny):
                    for x in range(self.planner.nx):
                        p = (x,y,z)
                        if (not self.planner.is_occupied(p) and len(starts) < config.drone_count
                                and all(sum(abs(a-b) for a,b in zip(p,q)) >= 2 for q in starts)):
                            starts.append(p)
                if len(starts) == config.drone_count:
                    break
        positions = [self._cell(p) for p in starts]
        if (len(positions) != config.drone_count or len(set(positions)) != len(positions)
                or any(self.planner.is_occupied(p) for p in positions)):
            raise ValueError('starts must be distinct free voxels matching drone_count')
        if any(segment_separation(p,p,q,q)*voxel_size_m < 2*radius_m for i,p in enumerate(positions) for q in positions[:i]):
            raise ValueError("starts violate minimum separation")
        self.starts = positions
        self.drones = [Drone(i,p,trail=[p]) for i,p in enumerate(positions)]
        self._battery_wh = ({d.drone_id: self.resource_battery_capacity_wh
                             for d in self.drones} if self._resource_enabled else {})
        self.tick = 0
        self._tasks, self._priority, self._cooldown = {}, {}, {}
        self._pending, self._inputs, self._events = [], [], []
        self._ids, self._blocked = set(), set()
        self._obstacle_schedule = {}
        self._next_id, self._paused = 0, False
        self._distance_cache = OrderedDict()
        self._distance_cache_limit = min(128, max(1, 500000//volume))
        self._static_components = None
        self._blocked_status = {}
        self._static_grid = sorted({(x,y) for y in range(self.planner.ny) for x in range(self.planner.nx) if self.planner.is_occupied((x,y,0))})
        self._route_goals = None
        self._minimum_separation = min((segment_separation(p,p,q,q)*voxel_size_m for i,p in enumerate(positions) for q in positions[:i]),default=None)
        self._busy_ticks = 0
        self._old_owner = {}
        self._pickup_leg_start = {}
        self.last_trajectories = {}
        self.duration_seconds = max(1.,duration_for_limits(voxel_size_m,2.,4.))
        self._stats = dict(collisions=0, vertex_conflicts=0, edge_conflicts=0,
                           separation_conflicts=0, safety_holds=0, route_failures=0,
                           reassigned_tasks=0, idle_yield_moves=0, planning_calls=0,
                           admissions=0, queue_peak=0, route_reuses=0, astar_searches=0,
                           astar_failures=0, search_expansions=0, precheck_rejections=0,
                           budget_exhaustions=0, replan_rounds=0, budget_skipped_searches=0,
                           budget_retained_routes=0, budget_dropped_routes=0, search_share_exhaustions=0, distance_cache_hits=0,
                           distance_maps_built=0, distance_cells_expanded=0,
                           trajectory_curves=0, trajectory_fallbacks=0,
                           dynamics_holds=0, dynamics_fallbacks=0,
                           continuous_collision_holds=0, continuous_collision_fallbacks=0,
                           resource_holds=0, resource_infeasible_pairs=0,
                           deadhead_distance_m=0., loaded_distance_m=0., reposition_distance_m=0.)

    @staticmethod
    def _cell(p):
        if not isinstance(p, (list,tuple)) or len(p) != 3 or any(type(v) is not int for v in p):
            raise ValueError('expected three integer voxel coordinates')
        return tuple(p)

    @property
    def effective_tick(self):
        return self.tick

    @property
    def event_log(self):
        return deepcopy(self._events)

    def events_since(self, after, limit=512):
        if type(after) is not int or after < 0 or type(limit) is not int or not 0 <= limit <= 512:
            raise ValueError("invalid event cursor or limit")
        return deepcopy(self._events[after:after+limit])

    def _emit(self, kind, **payload):
        self._events.append(dict(version=1, seq=len(self._events)+1, tick=self.tick, type=kind, **payload))

    def _queue(self, kind, **payload):
        if len(self._pending) >= self.pending_limit:
            raise OverflowError('pending command capacity exceeded')
        row = dict(type=kind, effective_tick=self.tick, input_seq=len(self._inputs)+1, **payload)
        self._pending.append(row)
        self._inputs.append(deepcopy(row))
        return self.tick

    def add_order(self, origin, destination, *, task_id=None, priority=0, reward=0.0,
                  deadline_ticks=None, late_penalty=0.0, weight_kg=0.0):
        origin, destination = self._cell(origin), self._cell(destination)
        if type(priority) is not int:
            raise ValueError('priority must be an integer')
        reward = validate_reward(reward)
        deadline_ticks, late_penalty = validate_economics(deadline_ticks, late_penalty)
        weight_kg = validate_weight(weight_kg)
        task_id = self._next_id if task_id is None else task_id
        if type(task_id) is not int or task_id < 0 or task_id in self._ids:
            raise ValueError('task_id must be a unique nonnegative integer')
        if self.planner.is_occupied(origin) or self.planner.is_occupied(destination):
            raise ValueError('endpoints must be free and in bounds')
        if len(self._pending) >= self.pending_limit:
            raise OverflowError('pending command capacity exceeded')
        if not self._statically_connected(origin, destination):
            raise ValueError('endpoints must have a statically reachable free route')
        if type(self._pricing_model) is ManualPricingModel:
            reward = self._pricing_model.quote(
                0.0, weight_kg, priority, supplied_reward=reward)
        else:
            reward = self._pricing_model.quote(
                self._static_delivery_distance_m(origin, destination),
                weight_kg, priority, supplied_reward=reward)
        self._queue('order', task_id=task_id, origin=origin, destination=destination,
                    priority=priority, reward=reward, deadline_ticks=deadline_ticks,
                    late_penalty=late_penalty, weight_kg=weight_kg)
        self._ids.add(task_id)
        self._next_id = max(self._next_id, task_id+1)
        return task_id

    def _static_delivery_distance_m(self, origin, destination):
        """Static shortest delivery-leg length in metres (does not cache or log)."""
        delivery_voxels = self._distance(
            origin, destination, static=True, diagnostic=False)
        if delivery_voxels >= 10**9:
            raise ValueError('endpoints must have a statically reachable free route')
        return delivery_voxels * self.planner.voxel_size_m

    def quote_order(self, origin, destination, *, weight_kg=0.0, priority=0):
        """Return a deterministic delivery quote without creating an order.

        Endpoints, weight and priority are validated with the same rules as
        order creation. With automatic pricing the quote is computed from the
        static delivery-leg distance and matches the reward ``add_order``
        would assign. With manual pricing there is no automatic quote, so
        ``reward`` is ``None`` and ``manual`` is ``True``; callers must supply
        a reward themselves. The quote never mutates tick, inputs or events.
        """
        origin, destination = self._cell(origin), self._cell(destination)
        if type(priority) is not int:
            raise ValueError('priority must be an integer')
        weight_kg = validate_weight(weight_kg)
        if self.planner.is_occupied(origin) or self.planner.is_occupied(destination):
            raise ValueError('endpoints must be free and in bounds')
        if not self._statically_connected(origin, destination):
            raise ValueError('endpoints must have a statically reachable free route')
        delivery_distance_m = self._static_delivery_distance_m(origin, destination)
        manual = type(self._pricing_model) is ManualPricingModel
        reward = None if manual else self._pricing_model.quote(
            delivery_distance_m, weight_kg, priority, supplied_reward=0.0)
        return dict(pricing_model=self.pricing_model_name, reward=reward,
                    delivery_distance_m=delivery_distance_m, weight_kg=weight_kg,
                    priority=priority, manual=manual)

    def cancel_order(self, task_id, *, reason='user'):
        t = self._tasks.get(task_id)
        pending = any(r['type'] == 'order' and r['task_id'] == task_id for r in self._pending)
        if (t is None and not pending) or (t is not None and t.status not in ('waiting','to_pickup')):
            raise ValueError('only pending or pre-pickup orders can be cancelled')
        return self._queue('cancel', task_id=task_id, reason=str(reason))

    def update_obstacles(self, add=(), remove=()):
        add, remove = [self._cell(p) for p in add], [self._cell(p) for p in remove]
        if any(not self.planner.in_bounds(p) for p in add+remove):
            raise ValueError('obstacle outside map')
        if any(p in {d.position for d in self.drones} for p in add):
            raise ValueError('obstacle overlaps current drone')
        return self._queue('obstacles', add=add, remove=remove)

    def schedule_obstacles(self, events):
        if isinstance(events, (str, bytes, Mapping)) or not isinstance(events, Iterable):
            raise ValueError('events must be an iterable of obstacle event mappings')
        normalized = []
        for event in events:
            if not isinstance(event, Mapping):
                raise ValueError('obstacle events must be mappings')
            tick = event.get('effective_tick')
            if type(tick) is not int or tick <= self.tick:
                raise ValueError('effective_tick must be an integer after the current tick')
            add, remove = event.get('add', []), event.get('remove', [])
            for name, cells in (('add', add), ('remove', remove)):
                if isinstance(cells, (str, bytes, Mapping)) or not isinstance(cells, Iterable):
                    raise ValueError(f'event {name} must be a list of voxel cells')
            add = [self._cell(p) for p in add]
            remove = [self._cell(p) for p in remove]
            if any(not self.planner.in_bounds(p) for p in add+remove):
                raise ValueError('obstacle outside map')
            normalized.append(dict(effective_tick=tick, add=add, remove=remove))
        if not normalized:
            raise ValueError('events must not be empty')
        self._queue('obstacle_schedule', events=normalized)
        return self.tick

    def _arrivals(self):
        for d in self.drones:
            if d.task_id is None:
                continue
            t = self._tasks[d.task_id]
            if not d.picked_up and d.position == t.origin:
                self._finish_pickup_leg(t, d)
                d.picked_up, t.pickup_time = True, self.tick
                d.path = []
                self._emit('order_picked_up', task_id=t.task_id, drone_id=d.drone_id)
            if d.picked_up and d.position == t.destination:
                t.completion_time = self.tick
                d.task_id, d.picked_up, d.path, d.waiting_steps = None, False, [], 0
                self._emit('order_completed', task_id=t.task_id, drone_id=d.drone_id)
                amount = apply_timeout_penalty(t, t.completion_time, 'late_completion')
                if amount > 0:
                    self._emit('order_penalized', task_id=t.task_id, amount=amount,
                               reason=t.penalty_reason)

    def _apply(self):
        self._apply_due_obstacles()
        pending, self._pending = self._pending, []
        for row in pending:
            kind = row['type']
            if kind == 'obstacles':
                if any(d.position in row['add'] for d in self.drones):
                    self._emit('obstacles_rejected', reason='occupied_by_drone')
                    continue
                for d in self.drones:
                    if d.path:
                        self._emit('route_invalidated',drone_id=d.drone_id,task_id=d.task_id,reason='obstacles_updated')
                self._route_goals = None
                self._blocked.difference_update(row['remove'])
                self._blocked.update(row['add'])
                self._emit('obstacles_updated', add=row['add'], remove=row['remove'])
                continue
            if kind == 'obstacle_schedule':
                for event in row['events']:
                    if type(event['effective_tick']) is not int or event['effective_tick'] <= self.tick:
                        raise ValueError('scheduled effective_tick must be after the current tick')
                for event in row['events']:
                    self._obstacle_schedule.setdefault(event['effective_tick'], []).append(deepcopy(event))
                self._route_goals = None
                self._emit('obstacles_scheduled', events=deepcopy(row['events']),
                           effective_ticks=[event['effective_tick'] for event in row['events']])
                continue
            tid = row['task_id']
            if kind == 'order':
                waiting = sum(t.status == 'waiting' for t in self._tasks.values())
                admit, self._paused = self._admission_policy.decide(
                    waiting, self.limit, self.resume_at, self._paused)
                t = Task(tid,self.tick,tuple(row['origin']),tuple(row['destination']),
                         reward=row.get('reward', 0.0),
                         deadline_ticks=row.get('deadline_ticks'),
                         late_penalty=row.get('late_penalty', 0.0),
                         weight_kg=row.get('weight_kg', 0.0))
                self._tasks[tid], self._priority[tid] = t, row['priority']
                self._emit('order_created', task_id=tid, origin=t.origin, destination=t.destination,
                           priority=row['priority'], weight_kg=t.weight_kg)
                if not admit:
                    t.rejected_time = self.tick
                    self._emit('order_rejected', task_id=tid, reason='queue_capacity')
                else:
                    self._stats['admissions'] += 1
                    self._stats['queue_peak'] = max(self._stats['queue_peak'],waiting+1)
                    self._emit('order_admitted',task_id=tid)
            else:
                t = self._tasks.get(tid)
                if t is None or t.status not in ('waiting','to_pickup'):
                    self._emit('cancel_ignored', task_id=tid, reason='terminal_or_unknown')
                    continue
                t.cancelled_time = self.tick
                self._pickup_leg_start.pop(tid, None)
                for d in self.drones:
                    if d.task_id == tid:
                        d.task_id, d.picked_up, d.path = None, False, []
                self._emit('order_cancelled', task_id=tid, reason=row['reason'])

    def _apply_due_obstacles(self):
        for event in self._obstacle_schedule.pop(self.tick, ()):
            if any(d.position in event['add'] for d in self.drones):
                self._emit('obstacles_rejected', reason='occupied_by_drone',
                           effective_tick=event['effective_tick'])
                continue
            for d in self.drones:
                if d.path:
                    self._emit('route_invalidated', drone_id=d.drone_id, task_id=d.task_id,
                               reason='obstacles_updated')
            self._route_goals = None
            self._blocked.difference_update(event['remove'])
            self._blocked.update(event['add'])
            self._emit('obstacles_updated', add=event['add'], remove=event['remove'],
                       effective_tick=event['effective_tick'])

    def _obstacle_timeline(self, horizon):
        if not any(self.tick <= tick <= self.tick + horizon
                   for tick in self._obstacle_schedule):
            return None
        blocked = set(self._blocked)
        timeline = {}
        for offset in range(horizon + 1):
            for event in self._obstacle_schedule.get(self.tick + offset, ()):
                blocked.difference_update(event['remove'])
                blocked.update(event['add'])
            timeline[offset] = frozenset(blocked)
        return timeline

    def _statically_connected(self, start, goal):
        # Immutable geometry labels make admission O(1) after one bounded flood fill.
        # This validation cache never changes replay counters or distance LRU order.
        if self._static_components is None:
            labels = {}
            component = 0
            for z in range(self.planner.nz):
                for y in range(self.planner.ny):
                    for x in range(self.planner.nx):
                        root = (x,y,z)
                        if root in labels or self.planner.is_occupied(root):
                            continue
                        labels[root] = component
                        queue = deque([root])
                        while queue:
                            cell = queue.popleft()
                            for nxt in self.planner._neighbors(cell):
                                if nxt not in labels and not self.planner.is_occupied(nxt):
                                    labels[nxt] = component
                                    queue.append(nxt)
                        component += 1
            self._static_components = labels
        return self._static_components.get(start, -1) == self._static_components.get(goal, -2)

    def _distance_map(self, goal, *, static=False, diagnostic=True):
        key = (goal, frozenset() if static else frozenset(self._blocked))
        if key in self._distance_cache:
            if diagnostic:
                self._stats['distance_cache_hits'] += 1
                self._distance_cache.move_to_end(key)
            return self._distance_cache[key]
        distances = {}
        blocked = key[1]
        if not self.planner.is_occupied(goal,blocked):
            distances[goal] = 0
            queue = deque([goal])
            while queue:
                cell = queue.popleft()
                for nxt in self.planner._neighbors(cell):
                    if nxt not in distances and not self.planner.is_occupied(nxt,blocked):
                        distances[nxt] = distances[cell]+1
                        queue.append(nxt)
        if diagnostic:
            self._stats['distance_maps_built'] += 1
            self._stats['distance_cells_expanded'] += len(distances)
            if len(self._distance_cache) >= self._distance_cache_limit:
                self._distance_cache.popitem(last=False)
            self._distance_cache[key] = distances
        return distances

    def _distance(self, start, goal, *, static=False, diagnostic=True):
        if start == goal and not self.planner.is_occupied(goal, () if static else self._blocked):
            return 0
        return self._distance_map(goal, static=static, diagnostic=diagnostic).get(start,10**9)

    def _dispatch(self):
        for d in self.drones:
            if d.task_id is None or d.picked_up:
                continue
            t = self._tasks[d.task_id]
            if self.tick < t.commitment_expiry_tick or self.tick < self._cooldown.get(t.task_id,0):
                continue
            current = self._distance(d.position,t.origin)
            alternatives = sorted((self._distance(other.position,t.origin),other.drone_id,other)
                                  for other in self.drones if other.task_id is None)
            candidate = alternatives[0] if alternatives else None
            beneficial = candidate is not None and candidate[0]+1 < current
            stalled = d.waiting_steps >= self.commitment_ticks
            if not beneficial and not stalled:
                continue
            if not beneficial and sum(order.status == "waiting" for order in self._tasks.values()) >= self.limit:
                # Accepted commitments retain ownership when the waiting queue is full.
                continue
            old = d.drone_id
            self._finish_pickup_leg(t, d)
            self._emit('commitment_expired',task_id=t.task_id,old_drone_id=old,new_drone_id=candidate[1] if beneficial else None)
            self._old_owner[t.task_id] = old
            t.reassignment_count += 1
            self._stats['reassigned_tasks'] += 1
            d.task_id,d.path,d.waiting_steps = None,[],0
            t.assigned_time = t.drone_id = t.commitment_expiry_tick = None
            self._cooldown[t.task_id] = self.tick+self.cooldown_ticks
            self._emit('order_requeued',task_id=t.task_id,old_drone_id=old,new_drone_id=None,reason='beneficial_handover' if beneficial else 'stalled_commitment')
            if beneficial:
                self._assign(candidate[2],t)
        for t in self._tasks.values():
            if t.status == 'waiting' and self.max_wait is not None and self.tick-t.arrival_time >= self.max_wait:
                t.expired_time = self.tick
                self._emit('order_expired', task_id=t.task_id)
                amount = apply_timeout_penalty(t, t.expired_time, 'expired')
                if amount > 0:
                    self._emit('order_penalized', task_id=t.task_id, amount=amount,
                               reason=t.penalty_reason)
        idle = [d for d in self.drones if d.task_id is None]
        if not idle:
            return
        queue = sorted((t for t in self._tasks.values() if t.status == 'waiting' and self.tick >= self._cooldown.get(t.task_id,0)),
                       key=lambda t:(-self._priority[t.task_id],t.arrival_time,t.task_id))
        # Priority plus waiting age (one priority unit per commitment period) is
        # ranked per dispatch. A rank dominates all feasible fleet travel costs.
        # An unreachable edge dominates the entire feasible objective, preserving
        # maximum feasible assignment cardinality before urgency and distance.
        queue.sort(key=lambda t:(-(self._priority[t.task_id] +
                   (self.tick-t.arrival_time)//self.commitment_ticks),t.arrival_time,t.task_id))
        volume = self.planner.nx*self.planner.ny*self.planner.nz
        urgency_weight = max(1,len(idle))*volume+1
        unreachable = (len(queue)+1)*urgency_weight*max(1,len(idle))+volume+1
        costs = [[] for _ in idle]
        raw_distances = [[] for _ in idle]
        delivery_distances = []
        # Read all starts while each goal map is retained, even when Q exceeds LRU.
        for rank,t in enumerate(queue):
            distances = self._distance_map(t.origin)
            # Static shortest delivery leg is a lower bound for resource
            # feasibility and for deadline-risk-aware market policies.
            # Compute it only when one of those features needs it; otherwise
            # ordinary orders keep the historical distance-cache behavior.
            if self._resource_enabled or t.deadline_ticks is not None or t.late_penalty > 0:
                delivery_voxels = self._distance(
                    t.origin, t.destination, static=True, diagnostic=False)
            else:
                delivery_voxels = None
            delivery_distances.append(
                None if delivery_voxels is None or delivery_voxels >= 10**9
                else delivery_voxels)
            for row, raw_row, d in zip(costs, raw_distances, idle):
                distance = distances.get(d.position,10**9)
                feasible = distance < 10**9
                if feasible and self._resource_enabled:
                    if delivery_voxels is None or delivery_voxels >= 10**9:
                        feasible = False
                    else:
                        size = self.planner.voxel_size_m
                        feasible = self._resource_model.can_mission(
                            self._battery_wh.get(d.drone_id, self.resource_battery_capacity_wh),
                            distance*size, delivery_voxels*size, t.weight_kg)
                    if not feasible:
                        self._stats['resource_infeasible_pairs'] += 1
                row.append(rank*urgency_weight+distance if feasible else unreachable)
                raw_row.append(distance if feasible else unreachable)
        context = {
            "mode": "3d",
            "engine": self,
            "tick": self.tick,
            "planner": self.planner,
            "idle_drones": idle,
            "orders": queue,
            "unreachable": unreachable,
            "urgency_weight": urgency_weight,
            "distances": raw_distances,
            "rewards": [t.reward for t in queue],
            "priorities": [self._priority[t.task_id] for t in queue],
            "deadline_ticks": [t.deadline_ticks for t in queue],
            "deadlines": [task_deadline(t) for t in queue],
            "remaining_ticks": [None if t.deadline_ticks is None
                                else task_deadline(t) - self.tick for t in queue],
            "late_penalties": [t.late_penalty for t in queue],
            "weights": [t.weight_kg for t in queue],
            "delivery_distances": delivery_distances,
        }
        for i,j in _solve(costs, self.config.solver, context):
            if costs[i][j] >= unreachable:
                continue
            self._assign(idle[i],queue[j])

    def _finish_pickup_leg(self,t,d):
        owner, start = self._pickup_leg_start.pop(t.task_id)
        assert owner == d.drone_id
        # Every completed segment is a lower bound on its actual flown distance.
        t.pickup_shortest_length += self._distance(start,d.position,static=True)

    def _assign(self,d,t):
        d.task_id,d.picked_up,d.waiting_steps = t.task_id,False,0
        d.path = []
        t.drone_id,t.assigned_time,t.commitment_expiry_tick = d.drone_id,self.tick,self.tick+self.commitment_ticks
        self._pickup_leg_start[t.task_id] = (d.drone_id, d.position)
        t.delivery_shortest_length = self._distance(t.origin,t.destination,static=True)
        self._emit('order_assigned',task_id=t.task_id,drone_id=d.drone_id)
        if t.task_id in self._old_owner:
            self._emit('order_reassigned',task_id=t.task_id,old_drone_id=self._old_owner.pop(t.task_id),new_drone_id=d.drone_id)

    def _routes_valid(self,plans,goals):
        if len(plans) != len(self.drones) or any(not p or p[0] != d.position or p[-1] != g for d,p,g in zip(self.drones,plans,goals)):
            return False
        horizon = max(map(len,plans))
        timeline = self._obstacle_timeline(horizon - 1)
        for tick in range(horizon):
            blocked = self._blocked if timeline is None else timeline[tick]
            now = [p[min(tick,len(p)-1)] for p in plans]
            before = [p[min(max(0,tick-1),len(p)-1)] for p in plans]
            if any(self.planner.is_occupied(p,blocked) or sum(abs(a-b) for a,b in zip(p,q)) > 1 for p,q in zip(now,before)):
                return False
            if any(segment_separation(before[i],now[i],before[j],now[j])*self.planner.voxel_size_m < 2*self.radius_m-1e-10 for i in range(len(now)) for j in range(i)):
                return False
        return True

    def _trajectory_curves(self, old, nxt, plans, timeline):
        """Build and validate optional smooth curves for one tick.

        Returns a mapping drone_id -> world-coordinate samples, or None when any
        candidate curve fails validation and the whole tick must stay straight.
        """
        count = TRAJECTORY_SAMPLES
        candidates = {}
        for d, start, end, route in zip(self.drones, old, nxt, plans):
            if route is None or start == end:
                continue
            following = route[2] if len(route) > 2 else end
            previous = d.trail[-2] if len(d.trail) > 1 else start
            try:
                sampled = self._trajectory_smoother.sample(
                    previous, start, end, following, samples=count)
                points = [tuple(float(v) for v in point) for point in sampled]
            except Exception:
                return None
            if len(points) != count:
                return None
            if any(len(p) != 3 or not all(isfinite(v) for v in p) for p in points):
                return None
            if points[0] != start or points[-1] != end:
                return None
            candidates[d.drone_id] = points
        if not candidates:
            return {}
        # Occupancy is checked at the current and arrival tick obstacle sets,
        # which is conservative for both ends of the tick.
        blocked = self._blocked if timeline is None else (timeline[0] | timeline[1])
        for points in candidates.values():
            for point in points:
                cell = tuple(int(floor(value + 0.5)) for value in point)
                if self.planner.is_occupied(cell, blocked):
                    return None
        # All drones share the same sample times. Drones without a curve are
        # treated as stationary so a curved move cannot approach a parked one.
        constant = {i: [tuple(float(v) for v in old[i])] * count
                    for i in range(len(self.drones))}
        for i in range(len(self.drones)):
            first = candidates.get(i, constant[i])
            for j in range(i):
                second = candidates.get(j, constant[j])
                for a, b in zip(first, second):
                    distance = sum((a[k] - b[k]) ** 2 for k in range(3)) ** .5
                    if distance * self.planner.voxel_size_m < 2 * self.radius_m - 1e-10:
                        return None
        size = self.planner.voxel_size_m
        return {key: [((p[0] + .5) * size, (p[1] + .5) * size, (p[2] + .5) * size)
                      for p in points] for key, points in candidates.items()}

    def _straight_world_paths(self, old, nxt):
        """World-coordinate straight paths, or single points for waits."""
        paths = []
        for start, end in zip(old, nxt):
            a, b = self.planner.to_world(start), self.planner.to_world(end)
            paths.append([a] if a == b else [a, b])
        return paths

    def _dynamics_ok(self, paths):
        return all(self._dynamics_model.check(
            path, duration_s=self.duration_seconds,
            max_speed_m_s=self.dynamics_max_speed_m_s,
            max_acceleration_m_s2=self.dynamics_max_acceleration_m_s2)
            for path in paths)

    def step(self, *, return_snapshot=True):
        self.last_trajectories = {}
        self._apply()
        self._dispatch()
        self._arrivals()
        goals = [(self._tasks[d.task_id].destination if d.picked_up else
                  self._tasks[d.task_id].origin) if d.task_id is not None else d.position
                 for d in self.drones]
        active_goals = {goals[i] for i,d in enumerate(self.drones) if d.task_id is not None}
        occupied = {d.position for d in self.drones}
        # A padded fleet route reserves its endpoint forever. Shared service hubs
        # therefore need one contender at a time, with the others temporarily parked.
        contenders = {}
        for i,d in enumerate(self.drones):
            if d.task_id is not None:
                contenders.setdefault(goals[i],[]).append(i)
        winners = set()
        for goal,indices in contenders.items():
            distances = self._distance_map(goal)
            winners.add(min(indices,key=lambda i:(distances.get(self.drones[i].position,10**9),
                -self.drones[i].waiting_steps,-self._priority[self.drones[i].task_id],
                self._tasks[self.drones[i].task_id].arrival_time,i)))
        reserved = {goals[i] for i in winners}
        yielding = set()
        for i,d in enumerate(self.drones):
            needs_parking = (d.task_id is not None and i not in winners)
            needs_parking |= (d.task_id is None and self.config.yield_idle and d.position in active_goals)
            if not needs_parking:
                reserved.add(goals[i])
                continue
            queue,seen = deque([d.position]),{d.position}
            parking = d.position
            while queue:
                cell = queue.popleft()
                if cell not in active_goals and cell not in reserved and (cell not in occupied or cell == d.position):
                    parking = cell
                    break
                for nxt in self.planner._neighbors(cell):
                    if nxt not in seen and not self.planner.is_occupied(nxt,self._blocked):
                        seen.add(nxt)
                        queue.append(nxt)
            goals[i] = parking
            reserved.add(parking)
            if parking != d.position:
                yielding.add(i)
        if self.config.yield_idle:
            stationary = {d.position:i for i,d in enumerate(self.drones)
                          if goals[i] == d.position and i not in winners}
            unavailable = occupied | reserved | active_goals
            for goal in sorted(active_goals):
                entrances = [p for p in self.planner._neighbors(goal)
                             if not self.planner.is_occupied(p,self._blocked)]
                if not entrances or not all(p in stationary for p in entrances):
                    continue
                for entrance in entrances:
                    i = stationary[entrance]
                    parking = next((p for p in self.planner._neighbors(entrance)
                                    if p not in unavailable and p not in entrances
                                    and not self.planner.is_occupied(p,self._blocked)), None)
                    if parking is not None:
                        goals[i] = parking
                        yielding.add(i)
                        unavailable.add(parking)
                        del stationary[entrance]
                        break
        horizon = self.config.planning_horizon or max(32,2*(self.planner.nx+self.planner.ny+self.planner.nz))
        reachable_distances = [self._distance(d.position,g) for d,g in zip(self.drones,goals)]
        horizon = max(horizon, max((n for n in reachable_distances if n < 10**9), default=0) + 2*len(self.drones))
        horizon = min(horizon,self._maximum_horizon)
        timeline = self._obstacle_timeline(horizon)
        plans = [list(d.path) for d in self.drones]
        if self.config.reuse_routes and self._route_goals == goals and self._routes_valid(plans,goals):
            self._stats['route_reuses'] += 1
        else:
            order = sorted(range(len(self.drones)),key=lambda i:(i not in yielding,
                -self.drones[i].waiting_steps,i))
            blocked_key = frozenset(self._blocked)
            def cached_distance(position, goal):
                # Look up only resident maps. Do not extend their cache lifetime
                # or build maps for parked drones during the fleet search.
                distances = self._distance_cache.get((goal, blocked_key))
                return (distances.get(position, 10**9) if distances is not None else
                        sum(abs(a-b) for a,b in zip(position,goal)))
            if timeline is None:
                planned = self._fleet_planner.plan(self.planner,[(self.drones[i].position,goals[i]) for i in order],horizon=horizon,blocked=self._blocked,max_expansions=self.max_expansions,minimum_separation_m=2*self.radius_m,stats=self._stats,heuristic=cached_distance)
            else:
                def static_distance(position, goal):
                    # Static geometry remains an admissible lower bound with a
                    # future obstacle timeline, including scheduled removals.
                    distances = self._distance_cache.get((goal, frozenset()))
                    return (distances.get(position, 10**9) if distances is not None else
                            sum(abs(a-b) for a,b in zip(position,goal)))
                planned = self._fleet_planner.plan(self.planner,[(self.drones[i].position,goals[i]) for i in order],horizon=horizon,blocked=(),blocked_by_tick=timeline,max_expansions=self.max_expansions,minimum_separation_m=2*self.radius_m,stats=self._stats,heuristic=static_distance)
            plans = [None]*len(order)
            for i,route in zip(order,planned):
                plans[i] = route
            self._stats['planning_calls'] += 1
        self._route_goals = goals[:]
        self._busy_ticks += sum(d.task_id is not None for d in self.drones)
        old = [d.position for d in self.drones]
        nxt = [p[1] if p and len(p)>1 else d.position for d,p in zip(self.drones,plans)]
        blocked_at_arrival = self._blocked if timeline is None else timeline[1]
        valid = all(not self.planner.is_occupied(p,blocked_at_arrival) and sum(abs(a-b) for a,b in zip(p,old[i])) <= 1 for i,p in enumerate(nxt))
        if valid:
            separations = [segment_separation(old[i],nxt[i],old[j],nxt[j])*self.planner.voxel_size_m for i in range(len(old)) for j in range(i)]
            valid = all(s >= 2*self.radius_m-1e-10 for s in separations)
        if not valid:
            nxt = old[:]
            plans = [None]*len(old)
            self._stats['safety_holds'] += 1
            self._emit('fleet_held',reason='continuous_separation_guard')
            separations = [segment_separation(old[i],old[i],old[j],old[j])*self.planner.voxel_size_m for i in range(len(old)) for j in range(i)]
        curves = {}
        if self.trajectory_name != 'linear':
            candidates = self._trajectory_curves(old, nxt, plans, timeline)
            if candidates is None:
                self._stats['trajectory_fallbacks'] += 1
            else:
                curves = candidates
        if self.collision_model_name == 'continuous':
            straight_paths = self._straight_world_paths(old, nxt)
            continuous_blocked = (self._blocked if timeline is None
                                  else (timeline[0] | timeline[1]))
            curves_valid = all(
                self._collision_map.is_polyline_free(points, continuous_blocked)
                for points in curves.values())
            straight_valid = all(
                self._collision_map.is_polyline_free(path, continuous_blocked)
                for path in straight_paths)
            if curves and not curves_valid:
                curves = {}
                self._stats['trajectory_fallbacks'] += 1
                if straight_valid:
                    self._stats['continuous_collision_fallbacks'] += 1
            # Straight motion is the fallback used by the dynamics guard, so it
            # must also be safe before it can be committed in continuous mode.
            if curves and not straight_valid:
                curves = {}
            if not straight_valid:
                nxt = old[:]
                plans = [None]*len(old)
                curves = {}
                self._stats['continuous_collision_holds'] += 1
                self._emit('fleet_held', reason='continuous_occupancy_guard')
                separations = [segment_separation(old[i],old[i],old[j],old[j])*self.planner.voxel_size_m
                               for i in range(len(old)) for j in range(i)]
        if self.dynamics_name != 'none':
            straight_paths = self._straight_world_paths(old, nxt)
            paths = [curves.get(d.drone_id) or straight_paths[i]
                     for i, d in enumerate(self.drones)]
            if not self._dynamics_ok(paths):
                if curves:
                    self._stats['dynamics_fallbacks'] += 1
                    curves = {}
                if not self._dynamics_ok(straight_paths):
                    nxt = old[:]
                    plans = [None]*len(old)
                    curves = {}
                    self._stats['dynamics_holds'] += 1
                    self._emit('fleet_held', reason='dynamics_guard')
                    separations = [segment_separation(old[i],old[i],old[j],old[j])*self.planner.voxel_size_m
                                   for i in range(len(old)) for j in range(i)]
        if self._resource_enabled:
            # Validate the final committed motion after the trajectory,
            # continuous-collision and dynamics guards. A drone that cannot
            # afford its next move holds the whole fleet safely in place; the
            # held step still recharges stationary drones so they can recover.
            for i, d in enumerate(self.drones):
                if nxt[i] == old[i]:
                    continue
                weight = (self._tasks[d.task_id].weight_kg
                          if d.task_id is not None and d.picked_up else 0.0)
                if not self._resource_model.can_step(
                        self._battery_wh.get(d.drone_id, self.resource_battery_capacity_wh),
                        self.planner.voxel_size_m, weight):
                    nxt = old[:]
                    plans = [None]*len(old)
                    curves = {}
                    self._stats['resource_holds'] += 1
                    self._emit('fleet_held', reason='resource_guard')
                    separations = [segment_separation(old[i],old[i],old[j],old[j])*self.planner.voxel_size_m
                                   for i in range(len(old)) for j in range(i)]
                    break
        # Independently assert the motion actually committed by the authority.
        assert all(s >= 2*self.radius_m-1e-10 for s in separations)
        minimum = min(separations,default=None)
        if minimum is not None:
            self._minimum_separation = min(self._minimum_separation,minimum)
        if curves:
            self.last_trajectories = curves
            self._stats['trajectory_curves'] += len(curves)
        for d,p,pos in zip(self.drones,plans,nxt):
            if pos != d.position:
                category = 'reposition' if d.task_id is None else 'loaded' if d.picked_up else 'deadhead'
                self._stats[category+'_distance_m'] += self.planner.voxel_size_m
            if p is None and d.task_id is not None:
                self._stats['route_failures'] += 1
                if d.waiting_steps == 0:
                    self._emit('route_blocked',drone_id=d.drone_id,task_id=d.task_id)
            if p is None and d.task_id is not None:
                reason = "goal_occupied" if self.planner.is_occupied(goals[d.drone_id],self._blocked) else "no_safe_route"
                previous = self._blocked_status.get(d.drone_id, {})
                self._blocked_status[d.drone_id] = dict(blocked_reason=reason, blocked_ticks=previous.get("blocked_ticks",0)+1)
            else:
                self._blocked_status.pop(d.drone_id,None)
            moved = pos != d.position
            if self._resource_enabled:
                battery = self._battery_wh.get(d.drone_id, self.resource_battery_capacity_wh)
                if moved:
                    weight = (self._tasks[d.task_id].weight_kg
                              if d.task_id is not None and d.picked_up else 0.0)
                    energy = self._resource_model.step_energy(
                        self.planner.voxel_size_m, weight)
                    battery = battery - energy
                else:
                    battery = self._resource_model.recharge(battery)
                self._battery_wh[d.drone_id] = min(
                    self.resource_battery_capacity_wh, max(0.0, battery))
            d.waiting_steps = 0 if moved else d.waiting_steps+1
            if moved and d.task_id is None:
                self._stats['idle_yield_moves'] += 1
            if moved and d.task_id is not None:
                t = self._tasks[d.task_id]
                if d.picked_up:
                    t.delivery_path_length += 1
                else:
                    t.pickup_path_length += 1
            d.position = pos
            d.path = list(p[1:]) if p else [pos]
            d.trail.append(pos)
        self.tick += 1
        self._arrivals()
        self._emit('tick_completed')
        return self.snapshot() if return_snapshot else None

    def result(self):
        result = dict(generated_tasks=len(self._tasks),ticks=self.tick,**self._stats)
        for status in ('completed','rejected','expired','cancelled','waiting'):
            result[status+'_tasks'] = sum(t.status == status for t in self._tasks.values())
        result['in_service_tasks'] = sum(t.status in ('to_pickup','delivering') for t in self._tasks.values())
        picked = [t.pickup_time-t.arrival_time for t in self._tasks.values() if t.pickup_time is not None]
        completed = [t for t in self._tasks.values() if t.status == 'completed']
        flown = sum(t.pickup_path_length+t.delivery_path_length for t in completed)
        shortest = sum(t.pickup_shortest_length+t.delivery_shortest_length for t in completed)
        admitted = self._stats['admissions']
        result.update(response_time_avg=sum(picked)/len(picked) if picked else None,
                      response_time_p95=sorted(picked)[ceil(.95*len(picked))-1] if picked else None,
                      completion_rate=len(completed)/admitted if admitted else 0.,
                      admission_rate=admitted/len(self._tasks) if self._tasks else 0.,
                      path_efficiency=shortest/flown if flown else (1. if completed else None),
                      minimum_separation_m=self._minimum_separation,
                      busy_utilization=self._busy_ticks/(self.tick*len(self.drones)) if self.tick else 0.)
        revenue = sum(t.reward for t in completed)
        penalties = sum(t.penalty_applied for t in self._tasks.values())
        result.update(revenue=revenue, penalties=penalties, net_profit=revenue-penalties,
                      late_completed_tasks=sum(is_task_late(t, t.completion_time) for t in completed),
                      penalized_tasks=sum(t.penalty_applied > 0 for t in self._tasks.values()))
        result['trajectory_conflicts'] = result['separation_conflicts']
        return result

    def snapshot(self, *, include_trails=False, history_limit=None, trail_limit=None, include_scene=True):
        if history_limit is not None and (type(history_limit) is not int or not 0 <= history_limit <= 1000):
            raise ValueError("history_limit must be an integer from 0 to 1000")
        if trail_limit is not None and (type(trail_limit) is not int or not 0 <= trail_limit <= 512):
            raise ValueError("trail_limit must be an integer from 0 to 512")
        terminal = {'completed', 'rejected', 'expired', 'cancelled'}
        records = list(self._tasks.values())
        active = [t for t in records if t.status not in terminal]
        history = [t for t in records if t.status in terminal]
        shown = history if history_limit is None else (history[-history_limit:] if history_limit else [])
        selected = {t.task_id for t in active + shown}
        orders = [dict(asdict(t), status=t.status, priority=self._priority[t.task_id])
                  for t in records if t.task_id in selected]
        pending_orders = [dict(row, status='pending') for row in self._pending if row['type'] == 'order']
        window = {} if history_limit is None else {'order_window': dict(
            total=len(records), active=len(active), history_shown=len(shown),
            history_limit=history_limit, truncated=len(shown) < len(history))}
        return deepcopy(dict(mode='3d',tick=self.tick,
            orders=orders, **window, pending_orders=pending_orders,
            capacity=dict(waiting=sum(t.status == 'waiting' for t in records), queue_limit=self.limit,
                          resume_at=self.resume_at, admission_paused=self._paused,
                          pending_commands=len(self._pending), pending_limit=self.pending_limit,
                          pending_orders=len(pending_orders)),
            drones=[dict(drone_id=d.drone_id,position=list(d.position),world_position=list(self.planner.to_world(d.position)),
                         previous_world_position=list(self.planner.to_world(d.trail[-2] if len(d.trail)>1 else d.position)),
                         blocked_reason=self._blocked_status.get(d.drone_id,{}).get("blocked_reason"),
                         blocked_ticks=self._blocked_status.get(d.drone_id,{}).get("blocked_ticks",0),
                         task_id=d.task_id,status='idle' if d.task_id is None else 'delivering' if d.picked_up else 'to_pickup',
                         path=[list(p) for p in d.path],world_path=[list(p) for p in self.planner.route_to_world(d.path)],
                         **({'trail':[list(p) for p in (d.trail if trail_limit is None else d.trail[-trail_limit:] if trail_limit else [])]}
                            if include_trails or trail_limit is not None else {}),
                         **({'battery_wh': self._battery_wh.get(d.drone_id, 0.0),
                             'battery_capacity_wh': self.resource_battery_capacity_wh,
                             'payload_capacity_kg': self.resource_payload_capacity_kg,
                             'payload_weight_kg': (self._tasks[d.task_id].weight_kg
                                                   if d.task_id is not None and d.picked_up else 0.0)}
                            if self._resource_enabled else {})) for d in self.drones],
            waiting=[t.task_id for t in self._tasks.values() if t.status == 'waiting'],summary=self.result(),stats=self._stats,
            recent_events=self._events[-20:],**({'urban_scene': self.scene.to_dict()} if include_scene else {}),
            grid=dict(width=self.planner.nx,height=self.planner.ny,obstacles=sorted({(x,y) for x,y,z in self._blocked} | set(self._static_grid))),
            obstacles=[list(p) for p in sorted(self._blocked)],
            scheduled_obstacles=[dict(effective_tick=event['effective_tick'],
                add=[list(p) for p in event['add']],remove=[list(p) for p in event['remove']])
                for tick in sorted(self._obstacle_schedule)
                for event in self._obstacle_schedule[tick]],
            planner=dict(name='voxel_astar_space_time',voxel_size_m=self.planner.voxel_size_m,
                         max_altitude_m=self.planner.max_altitude_m,radius_m=self.radius_m,
                         dimensions=[self.planner.nx,self.planner.ny,self.planner.nz],reuse_routes=self.config.reuse_routes,max_speed_m_s=2.,max_acceleration_m_s2=4.,
                         nominal_speed_m_s=2.,duration_seconds=self.duration_seconds,
                         interpolation="quintic_rest_to_rest",max_wait=self.max_wait,
                         fleet_planner=self.fleet_planner_name,solver=self.config.solver,
                         admission_policy=self.admission_policy_name,
                         trajectory=self.trajectory_name,
                         dynamics=self.dynamics_name,
                         dynamics_max_speed_m_s=self.dynamics_max_speed_m_s,
                         dynamics_max_acceleration_m_s2=self.dynamics_max_acceleration_m_s2,
                         collision_model=self.collision_model_name,
                         resource_model=self.resource_model_name,
                         resource_payload_capacity_kg=self.resource_payload_capacity_kg,
                         resource_battery_capacity_wh=self.resource_battery_capacity_wh,
                         resource_energy_per_meter_wh=self.resource_energy_per_meter_wh,
                         resource_payload_energy_factor=self.resource_payload_energy_factor,
                         resource_battery_reserve_fraction=self.resource_battery_reserve_fraction,
                         resource_idle_recharge_wh_per_tick=self.resource_idle_recharge_wh_per_tick,
                         pricing_model=self.pricing_model_name,
                         pricing_base_fare=self.pricing_base_fare,
                         pricing_per_meter=self.pricing_per_meter,
                         pricing_weight_fee_per_kg=self.pricing_weight_fee_per_kg,
                         pricing_priority_surcharge=self.pricing_priority_surcharge)))

    @property
    def session_log(self):
        return deepcopy(dict(schema_version=1,mode='3d',scene=self.scene.to_dict(),config=asdict(self.config),
            starts=self.starts,ticks=self.tick,inputs=self._inputs,engine_events=self._events,
            options=dict(voxel_size_m=self.planner.voxel_size_m,max_altitude_m=self.planner.max_altitude_m,
                radius_m=self.radius_m,commitment_ticks=self.commitment_ticks,cooldown_ticks=self.cooldown_ticks,
                pending_limit=self.pending_limit,max_expansions=self.max_expansions,
                fleet_planner=self.fleet_planner_name,admission_policy=self.admission_policy_name,
                 trajectory=self.trajectory_name,dynamics=self.dynamics_name,
                 dynamics_max_speed_m_s=self.dynamics_max_speed_m_s,
                 dynamics_max_acceleration_m_s2=self.dynamics_max_acceleration_m_s2,
                 collision_model=self.collision_model_name,
                 resource_model=self.resource_model_name,
                 resource_payload_capacity_kg=self.resource_payload_capacity_kg,
                 resource_battery_capacity_wh=self.resource_battery_capacity_wh,
                 resource_energy_per_meter_wh=self.resource_energy_per_meter_wh,
                 resource_payload_energy_factor=self.resource_payload_energy_factor,
                 resource_battery_reserve_fraction=self.resource_battery_reserve_fraction,
                 resource_idle_recharge_wh_per_tick=self.resource_idle_recharge_wh_per_tick,
                 pricing_model=self.pricing_model_name,
                 pricing_base_fare=self.pricing_base_fare,
                 pricing_per_meter=self.pricing_per_meter,
                 pricing_weight_fee_per_kg=self.pricing_weight_fee_per_kg,
                 pricing_priority_surcharge=self.pricing_priority_surcharge)))

    @classmethod
    def from_session_log(cls, log, *, ticks=None):
        if log.get('schema_version') != 1 or log.get('mode') != '3d':
            raise ValueError('unsupported urban session log')
        engine = cls(UrbanScene.from_dict(log['scene']),SimulationConfig(**log['config']),starts=log['starts'],**log['options'])
        inputs = sorted(log['inputs'],key=lambda r:(r['effective_tick'],r['input_seq']))
        target = log['ticks'] if ticks is None else ticks
        i = 0
        while engine.tick <= target:
            while i < len(inputs) and inputs[i]['effective_tick'] == engine.tick:
                r = inputs[i]
                if r['type'] == 'order':
                    engine.add_order(r['origin'],r['destination'],task_id=r['task_id'],
                                     priority=r['priority'],reward=r.get('reward',0.0),
                                     deadline_ticks=r.get('deadline_ticks'),
                                     late_penalty=r.get('late_penalty',0.0),
                                     weight_kg=r.get('weight_kg',0.0))
                elif r['type'] == 'cancel':
                    engine.cancel_order(r['task_id'],reason=r['reason'])
                elif r['type'] == 'obstacle_schedule':
                    engine.schedule_obstacles([
                        dict(effective_tick=event['effective_tick'],
                             add=[engine._cell(p) for p in event.get('add', [])],
                             remove=[engine._cell(p) for p in event.get('remove', [])])
                        for event in r['events']])
                else:
                    engine.update_obstacles(r['add'],r['remove'])
                i += 1
            if engine.tick == target:
                break
            engine.step(return_snapshot=False)
        return engine


def replay_session_log(log, *, ticks=None):
    return UrbanSimulationEngine.from_session_log(log,ticks=ticks)
