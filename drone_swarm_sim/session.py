from __future__ import annotations

from collections import OrderedDict
from dataclasses import asdict
from typing import Any

from .dispatch import assign_tasks
from .grid import Grid, demo_grid
from .models import (Drone, Position, SimulationConfig, Task, apply_timeout_penalty,
                     is_task_late, validate_economics, validate_reward, validate_weight)
from .planner import plan_fleet


def _starts(count: int, grid: Grid) -> list[Position]:
    cells = [(x, y) for y in range(grid.height) for x in range(grid.width) if grid.is_free((x, y))]
    if count > len(cells):
        raise ValueError("drone_count exceeds free cells")
    if count == 1:
        return [cells[len(cells) // 2]]
    return [cells[round(i * (len(cells) - 1) / (count - 1))] for i in range(count)]


class SimulationEngine:
    """Deterministic session engine. Commands apply at the next step boundary."""

    def __init__(self, config: SimulationConfig, *, grid: Grid | None = None,
                 starts: list[Position] | None = None, seed: int | None = None,
                 commitment_ticks: int = 24, cooldown_ticks: int = 5):
        if commitment_ticks < 1 or cooldown_ticks < 0:
            raise ValueError("invalid commitment or cooldown duration")
        self.config = config
        self.grid = grid if grid is not None else demo_grid(config.width, config.height)
        positions = list(starts) if starts is not None else _starts(config.drone_count, self.grid)
        if (len(positions) != config.drone_count or len(set(positions)) != len(positions)
                or any(not self.grid.is_free(p) for p in positions)):
            raise ValueError("starts must be distinct free cells matching drone_count")
        self.drones = [Drone(i, p, trail=[p]) for i, p in enumerate(positions)]
        self.tick = 0
        self._seq = 0
        self._input_seq = 0
        self._next_id = 0
        self._pending: list[tuple[int, str, int, tuple[Any, ...]]] = []
        self._tasks: dict[int, Task] = {}
        self._waiting: OrderedDict[int, Task] = OrderedDict()
        self._cooldown_until: dict[int, int] = {}
        self._ever_assigned: set[int] = set()
        self._reassignments = 0
        self._admission_paused = False
        self.commitment_ticks = commitment_ticks
        self.cooldown_ticks = cooldown_ticks
        self._stats: dict[str, int] = {}
        self._event_log: list[dict[str, Any]] = []
        self._input_log: list[dict[str, Any]] = []

    @property
    def event_log(self) -> list[dict[str, Any]]:
        return [dict(event) for event in self._event_log]

    @property
    def effective_tick(self) -> int:
        return self.tick

    def _emit(self, kind: str, **payload: Any) -> None:
        seq = len(self._event_log) + 1
        self._event_log.append({"version": 1, "seq": seq, "tick": self.tick, "type": kind, **payload})

    def _queue(self, kind: str, task_id: int, *payload: Any) -> int:
        self._input_seq += 1
        self._pending.append((self._input_seq, kind, task_id, payload))
        if kind == "order":
            (origin, destination, priority, reward, deadline_ticks, late_penalty,
             weight_kg) = payload
            self._input_log.append({"effective_tick": self.tick, "input_seq": self._input_seq,
                                    "type": kind, "task_id": task_id,
                                    "origin": origin, "destination": destination,
                                    "priority": priority, "reward": reward,
                                    "deadline_ticks": deadline_ticks,
                                    "late_penalty": late_penalty,
                                    "weight_kg": weight_kg})
        else:
            self._input_log.append({"effective_tick": self.tick, "input_seq": self._input_seq,
                                    "type": kind, "task_id": task_id, "reason": payload[0]})
        return self.tick

    def add_order(self, origin: Position, destination: Position, *, task_id: int | None = None,
                  priority: int = 0, reward: float = 0.0,
                  deadline_ticks: int | None = None, late_penalty: float = 0.0,
                  weight_kg: float = 0.0) -> int:
        if not self.grid.is_free(origin) or not self.grid.is_free(destination):
            raise ValueError("order endpoints must be free cells")
        if task_id is None:
            task_id = self._next_id
        if type(task_id) is not int or task_id < 0 or type(priority) is not int:
            raise ValueError("task ID and priority must be integers, with a nonnegative task ID")
        reward = validate_reward(reward)
        deadline_ticks, late_penalty = validate_economics(deadline_ticks, late_penalty)
        weight_kg = validate_weight(weight_kg)
        if task_id in self._tasks or any(k == "order" and i == task_id for _, k, i, _ in self._pending):
            raise ValueError(f"duplicate task_id {task_id}")
        self._next_id = max(self._next_id, task_id + 1)
        self._queue("order", task_id, origin, destination, priority, reward,
                    deadline_ticks, late_penalty, weight_kg)
        return task_id

    def _limit(self) -> int:
        return self.config.queue_limit if self.config.queue_limit is not None else 2 * len(self.drones)

    def _apply_external(self) -> None:
        events, self._pending = sorted(self._pending), []
        for _, kind, task_id, payload in events:
            if kind == "order":
                (origin, destination, priority, reward, deadline_ticks, late_penalty,
                 weight_kg) = payload
                task = Task(task_id, self.tick, origin, destination, reward=reward,
                            deadline_ticks=deadline_ticks, late_penalty=late_penalty,
                            weight_kg=weight_kg)
                self._tasks[task_id] = task
                self._emit("order_created", task_id=task_id, origin=origin,
                           destination=destination, priority=priority, reward=reward,
                           deadline_ticks=deadline_ticks, late_penalty=late_penalty,
                           weight_kg=weight_kg)
                if self._admission_paused:
                    task.rejected_time = self.tick
                    self._emit("order_rejected", task_id=task_id, reason="admission_paused")
                else:
                    self._waiting[task_id] = task
                    self._emit("order_admitted", task_id=task_id)
                    limit = self._limit()
                    if limit and len(self._waiting) >= limit:
                        self._admission_paused = True
            else:
                task = self._tasks[task_id]
                if task.pickup_time is not None or task.status in (
                    "completed", "cancelled", "expired", "rejected"
                ):
                    raise ValueError("only queued or pre-pickup orders may be cancelled")
                self._waiting.pop(task_id, None)
                for drone in self.drones:
                    if drone.task_id == task_id:
                        drone.task_id = None
                        drone.picked_up = False
                        drone.path.clear()
                        self._emit("route_invalidated", task_id=task_id, drone_id=drone.drone_id)
                task.cancelled_time = self.tick
                self._emit("order_cancelled", task_id=task_id, reason=payload[0])
        if self._admission_paused:
            limit = self._limit()
            resume = self.config.resume_at if self.config.resume_at is not None else limit // 2
            if limit == 0 or len(self._waiting) <= resume:
                self._admission_paused = False

    def _expire_waiting(self) -> None:
        if self.config.max_wait is None:
            return
        for task_id, task in list(self._waiting.items()):
            if self.tick - task.arrival_time >= self.config.max_wait:
                self._waiting.pop(task_id)
                task.expired_time = self.tick
                self._emit("order_expired", task_id=task_id)
                amount = apply_timeout_penalty(task, task.expired_time, "expired")
                if amount > 0:
                    self._emit("order_penalized", task_id=task_id, amount=amount,
                               reason=task.penalty_reason)

    def _release_commitments(self) -> None:
        for drone in self.drones:
            if drone.task_id is None or drone.picked_up:
                continue
            task = self._tasks[drone.task_id]
            if task.commitment_expiry_tick is None or self.tick < task.commitment_expiry_tick:
                continue
            drone.task_id = None
            drone.path.clear()
            self._emit("route_invalidated", task_id=task.task_id, drone_id=drone.drone_id,
                       reason="commitment_expired")
            task.assigned_time = None
            task.drone_id = None
            task.commitment_expiry_tick = None
            self._waiting[task.task_id] = task
            self._cooldown_until[task.task_id] = self.tick + self.cooldown_ticks
            self._emit("commitment_expired", task_id=task.task_id, drone_id=drone.drone_id,
                       cooldown_until=self._cooldown_until[task.task_id])

    def _dispatch(self) -> None:
        eligible = [task for task_id, task in self._waiting.items()
                    if self.tick >= self._cooldown_until.get(task_id, 0)]
        assignments = assign_tasks(self.drones, eligible, self.grid, self.tick,
                                    getattr(self.config, "solver", "python"))
        for drone_id, task_id in assignments:
            task = self._waiting.pop(task_id)
            if task_id in self._ever_assigned:
                task.reassignment_count += 1
                self._reassignments += 1
                self._emit("order_reassigned", task_id=task_id, drone_id=drone_id,
                           reassignment_count=task.reassignment_count)
            self._ever_assigned.add(task_id)
            task.assigned_time = self.tick
            task.drone_id = drone_id
            task.commitment_expiry_tick = self.tick + self.commitment_ticks
            self._emit("order_assigned", task_id=task_id, drone_id=drone_id,
                       commitment_expiry_tick=task.commitment_expiry_tick,
                       assignment_cost=task.pickup_shortest_length,
                       eta=task.pickup_shortest_length)

    @property
    def session_log(self) -> dict[str, Any]:
        return {
            "schema_version": 1,
            "config": asdict(self.config),
            "grid": {"width": self.grid.width, "height": self.grid.height,
                     "obstacles": sorted(self.grid.obstacles)},
            "starts": [drone.trail[0] for drone in self.drones],
            "commitment_ticks": self.commitment_ticks,
            "cooldown_ticks": self.cooldown_ticks,
            "inputs": [dict(row) for row in self._input_log],
            "engine_events": self.event_log,
        }

    def cancel_order(self, task_id: int, *, reason: str = "user") -> int:
        if not isinstance(reason, str) or not reason:
            raise ValueError("reason must be non-empty")
        task = self._tasks.get(task_id)
        pending = any(k == "order" and i == task_id for _, k, i, _ in self._pending)
        if task is None and not pending:
            raise KeyError(task_id)
        if task is not None and (task.pickup_time is not None or task.status in
                                 ("completed", "cancelled", "expired", "rejected")):
            raise ValueError("only queued or pre-pickup orders may be cancelled")
        return self._queue("cancel", task_id, reason)

    def step(self) -> dict[str, Any]:
        # External cancellation/order events precede expiry and commitment checks.
        self._apply_external()
        self._expire_waiting()
        self._release_commitments()
        limit = self._limit()
        resume = self.config.resume_at if self.config.resume_at is not None else limit // 2
        if self._admission_paused and (limit == 0 or len(self._waiting) <= resume):
            self._admission_paused = False
        self._dispatch()

        horizon = self.config.planning_horizon or max(
            40, 3 * (self.grid.width + self.grid.height) + 4 * len(self.drones)
        )
        failed, plans = plan_fleet(self.drones, self._tasks, self.grid, self.tick, horizon,
                                   stats=self._stats, reuse=True, yield_idle=True)
        for drone_id in sorted(failed):
            self._emit("blocked", drone_id=drone_id)
        for drone in self.drones:
            if drone.task_id is None:
                if drone.drone_id in plans:
                    previous = drone.position
                    drone.position = plans[drone.drone_id][1]
                    if previous != drone.position:
                        self._emit("idle_repositioned", drone_id=drone.drone_id,
                                   origin=previous, destination=drone.position)
                drone.trail.append(drone.position)
                continue
            route = plans.get(drone.drone_id, [drone.position])
            next_position = route[1] if len(route) > 1 else drone.position
            task = self._tasks[drone.task_id]
            if next_position != drone.position:
                if drone.picked_up:
                    task.delivery_path_length += 1
                else:
                    task.pickup_path_length += 1
            drone.position = next_position
            drone.trail.append(next_position)
            drone.path = route[1:]
            if not drone.picked_up and drone.position == task.origin:
                drone.picked_up = True
                task.pickup_time = self.tick
                task.delivery_shortest_length = self.grid.distance(task.origin, task.destination) or 0
                task.commitment_expiry_tick = None
                drone.path.clear()
                self._emit("order_picked_up", task_id=task.task_id, drone_id=drone.drone_id)
            if drone.picked_up and drone.position == task.destination:
                task.completion_time = self.tick + 1
                drone.task_id = None
                drone.picked_up = False
                drone.path.clear()
                self._emit("order_completed", task_id=task.task_id, drone_id=drone.drone_id)
                amount = apply_timeout_penalty(task, task.completion_time, "late_completion")
                if amount > 0:
                    self._emit("order_penalized", task_id=task.task_id, amount=amount,
                               reason=task.penalty_reason)
        self.tick += 1
        self._emit("tick_completed", completed=self.result()["completed_tasks"])
        return self.snapshot()

    def snapshot(self) -> dict[str, Any]:
        return {
            "tick": self.tick,
            "orders": [asdict(task) | {"status": task.status} for task in self._tasks.values()],
            "drones": [{
                "drone_id": drone.drone_id, "position": drone.position, "task_id": drone.task_id,
                "status": "idle" if drone.task_id is None else ("delivering" if drone.picked_up else "to_pickup"),
                "path": list(drone.path),
            } for drone in self.drones],
            "waiting": list(self._waiting), "summary": self.result(), "stats": dict(self._stats),
            "recent_events": self._event_log[-20:],
        }

    def result(self) -> dict[str, Any]:
        tasks = list(self._tasks.values())
        completed = [task for task in tasks if task.status == "completed"]
        revenue = sum(task.reward for task in completed)
        penalties = sum(task.penalty_applied for task in tasks)
        return {
            "generated_tasks": len(tasks),
            "completed_tasks": sum(t.status == "completed" for t in tasks),
            "rejected_tasks": sum(t.status == "rejected" for t in tasks),
            "expired_tasks": sum(t.status == "expired" for t in tasks),
            "cancelled_tasks": sum(t.status == "cancelled" for t in tasks),
            "reassigned_tasks": sum(t.reassignment_count for t in tasks),
            "in_service_tasks": sum(t.status in ("to_pickup", "delivering") for t in tasks),
            "waiting_tasks": len(self._waiting),
            "ticks": self.tick,
            "revenue": revenue,
            "penalties": penalties,
            "net_profit": revenue - penalties,
            "late_completed_tasks": sum(
                is_task_late(task, task.completion_time) for task in completed),
            "penalized_tasks": sum(task.penalty_applied > 0 for task in tasks),
            **self._stats,
        }

    @classmethod
    def from_event_log(cls, config: SimulationConfig, records: list[dict[str, Any]], *,
                       grid: Grid | None = None, starts: list[Position] | None = None,
                       ticks: int | None = None, commitment_ticks: int = 24,
                       cooldown_ticks: int = 5) -> "SimulationEngine":
        engine = cls(config, grid=grid, starts=starts, commitment_ticks=commitment_ticks,
                     cooldown_ticks=cooldown_ticks)
        events = sorted((r for r in records if r.get("type") in ("order_created", "order_cancelled")),
                        key=lambda r: (r.get("tick", 0), r.get("seq", 0)))
        i = 0
        while i < len(events):
            tick = events[i].get("tick", 0)
            while engine.tick < tick:
                engine.step()
            while i < len(events) and events[i].get("tick", 0) == tick:
                event = events[i]
                if event["type"] == "order_created":
                    engine.add_order(tuple(event["origin"]), tuple(event["destination"]),
                                     task_id=event["task_id"], priority=event.get("priority", 0),
                                     reward=event.get("reward", 0.0),
                                     deadline_ticks=event.get("deadline_ticks"),
                                     late_penalty=event.get("late_penalty", 0.0),
                                     weight_kg=event.get("weight_kg", 0.0))
                else:
                    engine.cancel_order(event["task_id"], reason=event.get("reason", "user"))
                i += 1
            engine.step()
        target = ticks if ticks is not None else max((r.get("tick", 0) for r in records), default=-1) + 1
        while engine.tick < target:
            engine.step()
        return engine

    @classmethod
    def from_session_log(cls, log: dict[str, Any], *, ticks: int | None = None) -> "SimulationEngine":
        if log.get("schema_version") != 1:
            raise ValueError("unsupported session log schema")
        grid_data = log["grid"]
        grid = Grid(grid_data["width"], grid_data["height"], set(map(tuple, grid_data["obstacles"])))
        config = SimulationConfig(**log["config"])
        engine = cls(config, grid=grid, starts=list(map(tuple, log["starts"])),
                     commitment_ticks=log["commitment_ticks"], cooldown_ticks=log["cooldown_ticks"])
        inputs = sorted(log["inputs"], key=lambda row: (row["effective_tick"], row["input_seq"]))
        index = 0
        while index < len(inputs):
            tick = inputs[index]["effective_tick"]
            while engine.tick < tick:
                engine.step()
            while index < len(inputs) and inputs[index]["effective_tick"] == tick:
                row = inputs[index]
                if row["type"] == "order":
                    engine.add_order(tuple(row["origin"]), tuple(row["destination"]),
                                     task_id=row["task_id"], priority=row["priority"],
                                     reward=row.get("reward", 0.0),
                                     deadline_ticks=row.get("deadline_ticks"),
                                     late_penalty=row.get("late_penalty", 0.0),
                                     weight_kg=row.get("weight_kg", 0.0))
                else:
                    engine.cancel_order(row["task_id"], reason=row["reason"])
                index += 1
            engine.step()
        target = ticks if ticks is not None else max(
            (event["tick"] + (1 if event["type"] == "tick_completed" else 0)
             for event in log.get("engine_events", [])), default=engine.tick)
        if ticks is None and log.get("engine_events"):
            target = max(event["tick"] for event in log["engine_events"]
                         if event["type"] == "tick_completed")
        while engine.tick < target:
            engine.step()
        return engine


def replay_session(config: SimulationConfig, event_log: list[dict[str, Any]], *,
                   grid: Grid | None = None, starts: list[Position] | None = None,
                   ticks: int | None = None, commitment_ticks: int = 24,
                   cooldown_ticks: int = 5) -> SimulationEngine:
    return SimulationEngine.from_event_log(
        config, event_log, grid=grid, starts=starts, ticks=ticks,
        commitment_ticks=commitment_ticks, cooldown_ticks=cooldown_ticks
    )


def replay_session_log(log: dict[str, Any], *, ticks: int | None = None) -> SimulationEngine:
    return SimulationEngine.from_session_log(log, ticks=ticks)
