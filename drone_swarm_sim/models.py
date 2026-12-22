"""Data models shared by the dispatcher, planner, and simulator."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import isfinite
from typing import Optional

Position = tuple[int, int]


def validate_reward(value) -> float:
    """Validate a task reward: a finite, nonnegative real number (not bool)."""
    if type(value) not in (int, float) or not isfinite(value) or value < 0:
        raise ValueError("reward must be a finite nonnegative number")
    return float(value)


def validate_deadline(value) -> Optional[int]:
    """Validate a relative order deadline: a nonnegative integer or ``None``."""
    if value is None:
        return None
    if type(value) is not int or value < 0:
        raise ValueError("deadline_ticks must be a nonnegative integer or None")
    return value


def validate_penalty(value) -> float:
    """Validate a flat late penalty: a finite, nonnegative real number (not bool)."""
    if type(value) not in (int, float) or not isfinite(value) or value < 0:
        raise ValueError("late_penalty must be a finite nonnegative number")
    return float(value)


def validate_weight(value) -> float:
    """Validate an order weight: a finite, nonnegative real number (not bool)."""
    if type(value) not in (int, float) or not isfinite(value) or value < 0:
        raise ValueError("weight_kg must be a finite nonnegative number")
    return float(value)


def validate_economics(deadline_ticks=None, late_penalty=0.0) -> tuple[Optional[int], float]:
    """Validate the per-order deadline/penalty pair.

    A positive penalty requires a deadline; default values remain valid without
    either field so older orders behave exactly as before.
    """
    deadline = validate_deadline(deadline_ticks)
    penalty = validate_penalty(late_penalty)
    if penalty > 0 and deadline is None:
        raise ValueError("late_penalty requires deadline_ticks")
    return deadline, penalty


@dataclass
class Task:
    task_id: int
    arrival_time: int
    origin: Position
    destination: Position
    assigned_time: Optional[int] = None
    pickup_time: Optional[int] = None
    completion_time: Optional[int] = None
    drone_id: Optional[int] = None
    pickup_path_length: int = 0
    delivery_path_length: int = 0
    pickup_shortest_length: int = 0
    delivery_shortest_length: int = 0
    rejected_time: Optional[int] = None
    expired_time: Optional[int] = None
    cancelled_time: Optional[int] = None
    commitment_expiry_tick: Optional[int] = None
    reassignment_count: int = 0
    reward: float = 0.0
    deadline_ticks: Optional[int] = None
    late_penalty: float = 0.0
    penalty_applied: float = 0.0
    penalty_reason: Optional[str] = None
    weight_kg: float = 0.0
    # Actual continuous-world distance (metres) moved by the assigned drone
    # while this task was in its pickup / delivery leg.  Only the continuous
    # 3D engine accumulates these; legacy 2D/voxel tasks and task records
    # created directly keep the zero defaults.  They are the distance basis of
    # the opt-in per-order settlement ledger (see settlement.py).
    pickup_distance_m: float = 0.0
    delivery_distance_m: float = 0.0

    @property
    def status(self) -> str:
        if self.cancelled_time is not None:
            return "cancelled"
        if self.rejected_time is not None:
            return "rejected"
        if self.expired_time is not None:
            return "expired"
        if self.completion_time is not None:
            return "completed"
        if self.pickup_time is not None:
            return "delivering"
        if self.assigned_time is not None:
            return "to_pickup"
        return "waiting"


def task_deadline(task: Task) -> Optional[int]:
    """Return the absolute deadline tick, or ``None`` when unrestricted."""
    if task.deadline_ticks is None:
        return None
    return task.arrival_time + task.deadline_ticks


def is_task_late(task: Task, when: Optional[int]) -> bool:
    """Completion/expiry exactly at the deadline is on time; later is late."""
    deadline = task_deadline(task)
    return deadline is not None and when is not None and when > deadline


def apply_timeout_penalty(task: Task, when: Optional[int], reason: str) -> float:
    """Charge the flat penalty at most once when ``when`` is past the deadline.

    Returns the amount charged by this call (0.0 when on time, already charged,
    or when no positive penalty is configured).
    """
    if not is_task_late(task, when):
        return 0.0
    if task.penalty_applied > 0 or task.late_penalty <= 0:
        return 0.0
    task.penalty_applied = float(task.late_penalty)
    task.penalty_reason = reason
    return task.penalty_applied


@dataclass
class Drone:
    drone_id: int
    position: Position
    task_id: Optional[int] = None
    picked_up: bool = False
    waiting_steps: int = 0
    path: list[Position] = field(default_factory=list)
    trail: list[Position] = field(default_factory=list)


@dataclass
class SimulationConfig:
    width: int = 16
    height: int = 12
    drone_count: int = 5
    ticks: int = 240
    arrival_rate: float = 0.12
    seed: int = 7
    planning_horizon: Optional[int] = None
    queue_limit: Optional[int] = None
    resume_at: Optional[int] = None
    max_wait: Optional[int] = None
    solver: str = "python"
    reuse_routes: bool = True
    yield_idle: bool = True
