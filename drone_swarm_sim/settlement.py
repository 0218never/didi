"""Configurable per-order cost/settlement foundation (MKT-04, opt-in).

This module is a deliberately small, standard-library-only accounting layer
for the continuous 3D engine.  It is **not** a real financial model: the
default rates are illustrative ``sim_currency`` units, there are no taxes,
no market-based insurance premiums, no platform operating costs, no
time-varying electricity prices and no maintenance-scheduling or fault
downtime costs.  Its purpose is to make the accounting *configurable,
deterministic and auditable*.

Registered models
-----------------
``none`` (default)
    Disabled.  The engine does not add any settlement result fields and the
    settlement ledger has no records.  Legacy/voxel engines are untouched.
``basic``
    Per-order settlement using the rate table below.  All rates are finite,
    nonnegative numbers in simulation currency units (``currency``);
    ``commission_rate`` is a fraction in ``[0, 1]``.

Cost items (``basic``)
----------------------
====================================  =========================================
rate key                              meaning / formula for a completed order
====================================  =========================================
``energy_per_meter``                  ``energy_cost = energy_per_meter * distance``
``battery_depreciation_per_meter``    ``battery_depreciation_cost = rate * distance``
``charging_fee_per_order``            fixed per completed order
``maintenance_fee_per_order``         fixed per completed order
``pad_fee_per_order``                 fixed per completed order (pad/vertiport)
``insurance_fee_per_order``           fixed per completed order
``labor_fee_per_order``               fixed per completed order (labor/monitoring)
``commission_rate``                   ``platform_commission = rate * reward``
====================================  =========================================

``distance`` is the actual distance moved by the continuous engine while the
order was active: ``pickup_distance_m + delivery_distance_m`` (metres).  For a
completed order ``reward`` is the order reward actually recognised.  A task
only earns its reward on completion.

Record equations
----------------
``direct_cost = energy_cost + charging_cost + maintenance_cost
              + battery_depreciation_cost + pad_fee_cost + insurance_cost
              + labor_cost``

``platform_commission = commission_rate * reward``

``total_cost = direct_cost + platform_commission``

``owner_net = reward - penalties - direct_cost - platform_commission``

``platform_profit = platform_commission`` (no platform operating cost model)

``overall_profit = reward - penalties - direct_cost
                 = owner_net + platform_profit``

``penalties`` is the task's applied late/expiry penalty (at most one flat
penalty per task, exactly as charged by the engine's timeout rule).

Non-completed tasks
-------------------
Only terminal tasks are settled; tasks still waiting/assigned/delivering are
excluded until they reach a terminal state.  For ``completed=False`` records
(``cancelled``, ``expired``, ``rejected``):

* ``reward = 0`` - no revenue is recognised, so ``platform_commission = 0``;
* the distance-variable items (energy and battery depreciation) are charged
  on the distance actually flown while the task was active;
* the five per-order fixed fees (charging, maintenance, pad, insurance,
  labor) are **not** charged;
* any incurred ``penalties`` are still charged;
* ``owner_net = overall_profit = -penalties - direct_cost`` and
  ``platform_profit = 0``.

No wall-clock value enters the settlement ledger; it is a pure function of
the task records and the resolved rate table.
"""
from __future__ import annotations

from collections.abc import Mapping
from copy import deepcopy
from math import isfinite

SETTLEMENT_SCHEMA_VERSION = 1
SETTLEMENT_MODEL_NAMES = ("none", "basic")
SETTLEMENT_TERMINAL_STATUSES = ("completed", "cancelled", "expired", "rejected")
SETTLEMENT_CURRENCY = "sim_currency"

#: Rate table of the ``basic`` model.  Defaults are illustrative, finite and
#: nonnegative; the same defaults are used by the engine, service and CLI.
DEFAULT_SETTLEMENT_RATES = {
    "energy_per_meter": 0.002,
    "battery_depreciation_per_meter": 0.001,
    "charging_fee_per_order": 0.25,
    "maintenance_fee_per_order": 0.30,
    "pad_fee_per_order": 0.20,
    "insurance_fee_per_order": 0.10,
    "labor_fee_per_order": 0.40,
    "commission_rate": 0.15,
}

#: Order in which the cost items are listed in records/ledgers.
SETTLEMENT_RATE_NAMES = tuple(DEFAULT_SETTLEMENT_RATES)
SETTLEMENT_COST_ITEMS = (
    "energy", "charging", "maintenance", "battery_depreciation", "pad_fee",
    "insurance", "labor",
)
SETTLEMENT_RATE_UNITS = {
    "energy_per_meter": "sim_currency per metre",
    "battery_depreciation_per_meter": "sim_currency per metre",
    "charging_fee_per_order": "sim_currency per completed order",
    "maintenance_fee_per_order": "sim_currency per completed order",
    "pad_fee_per_order": "sim_currency per completed order",
    "insurance_fee_per_order": "sim_currency per completed order",
    "labor_fee_per_order": "sim_currency per completed order",
    "commission_rate": "fraction of recognised reward in [0, 1]",
}

#: Cost terms that are charged per completed order only, in record order.
FIXED_FEE_RATE_BY_COST = {
    "charging_cost": "charging_fee_per_order",
    "maintenance_cost": "maintenance_fee_per_order",
    "pad_fee_cost": "pad_fee_per_order",
    "insurance_cost": "insurance_fee_per_order",
    "labor_cost": "labor_fee_per_order",
}
DISTANCE_RATE_BY_COST = {
    "energy_cost": "energy_per_meter",
    "battery_depreciation_cost": "battery_depreciation_per_meter",
}

FORMULAS = {
    "reward": "quoted_reward if completed else 0",
    "penalties": "task.penalty_applied (flat late/expiry penalty, at most once)",
    "distance_m": "pickup_distance_m + delivery_distance_m",
    "energy_cost": "energy_per_meter * distance_m",
    "battery_depreciation_cost": "battery_depreciation_per_meter * distance_m",
    "charging_cost": "charging_fee_per_order if completed else 0",
    "maintenance_cost": "maintenance_fee_per_order if completed else 0",
    "pad_fee_cost": "pad_fee_per_order if completed else 0",
    "insurance_cost": "insurance_fee_per_order if completed else 0",
    "labor_cost": "labor_fee_per_order if completed else 0",
    "direct_cost": (
        "energy_cost + charging_cost + maintenance_cost + "
        "battery_depreciation_cost + pad_fee_cost + insurance_cost + "
        "labor_cost"),
    "platform_commission": "commission_rate * reward",
    "total_cost": "direct_cost + platform_commission",
    "owner_net": "reward - penalties - direct_cost - platform_commission",
    "platform_profit": "platform_commission",
    "overall_profit": "reward - penalties - direct_cost",
}

#: Summary/metric keys derived from the settlement records.  ``revenue`` and
#: ``penalties`` intentionally match the legacy result fields; the engine only
#: adds the keys it does not already publish when settlement is enabled.
SETTLEMENT_SUMMARY_FIELDS = (
    "settled_tasks", "settled_completed_tasks", "settled_distance_m",
    "revenue", "penalties",
    "energy_cost", "charging_cost", "maintenance_cost",
    "battery_depreciation_cost", "pad_fee_cost", "insurance_cost",
    "labor_cost", "direct_cost", "platform_commission", "total_cost",
    "owner_net", "platform_profit", "overall_profit",
)
_COUNT_SUMMARY_FIELDS = ("settled_tasks", "settled_completed_tasks")

SETTLEMENT_TREATMENT = {
    "active": (
        "waiting/to_pickup/delivering tasks are not settled until they reach "
        "a terminal state"),
    "completed": (
        "revenue is recognised; all distance-variable and per-order fixed "
        "cost items apply; commission is charged on reward; penalties are "
        "charged"),
    "non_completed": (
        "reward and commission are 0; energy and battery depreciation are "
        "charged on distance actually flown; per-order fixed fees are 0; "
        "incurred penalties are charged"),
}

SETTLEMENT_NOTES = (
    "Simplified deterministic accounting in simulation currency units, not a "
    "real financial model.",
    "No taxes, market insurance premiums, electricity tariffs, financing, "
    "platform operating costs, or maintenance/fault downtime costs are "
    "modelled.",
    "No wall-clock values enter settlement; records depend only on task "
    "state/distances and the configured rates.",
)

_NONE_SUMMARY = {
    key: (0 if key in _COUNT_SUMMARY_FIELDS else 0.0)
    for key in SETTLEMENT_SUMMARY_FIELDS
}


def validate_settlement_model(name) -> str:
    """Return ``name`` if it is a registered settlement model, else raise."""
    if not isinstance(name, str) or name not in SETTLEMENT_MODEL_NAMES:
        raise ValueError(
            "settlement_model must be one of: " + ", ".join(SETTLEMENT_MODEL_NAMES))
    return name


def validate_settlement_rates(
        *, energy_per_meter=DEFAULT_SETTLEMENT_RATES["energy_per_meter"],
        battery_depreciation_per_meter=(
            DEFAULT_SETTLEMENT_RATES["battery_depreciation_per_meter"]),
        charging_fee_per_order=(
            DEFAULT_SETTLEMENT_RATES["charging_fee_per_order"]),
        maintenance_fee_per_order=(
            DEFAULT_SETTLEMENT_RATES["maintenance_fee_per_order"]),
        pad_fee_per_order=DEFAULT_SETTLEMENT_RATES["pad_fee_per_order"],
        insurance_fee_per_order=(
            DEFAULT_SETTLEMENT_RATES["insurance_fee_per_order"]),
        labor_fee_per_order=DEFAULT_SETTLEMENT_RATES["labor_fee_per_order"],
        commission_rate=DEFAULT_SETTLEMENT_RATES["commission_rate"]):
    """Validate and normalize the settlement rate table.

    Every rate must be a real number (``bool`` is rejected), finite and
    nonnegative.  Zero is valid and simply disables that cost item.
    ``commission_rate`` must additionally be at most 1.  Returns a fresh
    dictionary of floats keyed by the rate names in
    :data:`DEFAULT_SETTLEMENT_RATES`.
    """
    values = {
        "energy_per_meter": energy_per_meter,
        "battery_depreciation_per_meter": battery_depreciation_per_meter,
        "charging_fee_per_order": charging_fee_per_order,
        "maintenance_fee_per_order": maintenance_fee_per_order,
        "pad_fee_per_order": pad_fee_per_order,
        "insurance_fee_per_order": insurance_fee_per_order,
        "labor_fee_per_order": labor_fee_per_order,
        "commission_rate": commission_rate,
    }
    result = {}
    for name, value in values.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(
                f"settlement {name} must be a finite nonnegative number")
        number = float(value)
        if not isfinite(number) or number < 0:
            raise ValueError(
                f"settlement {name} must be a finite nonnegative number")
        result[name] = number
    if result["commission_rate"] > 1.0:
        raise ValueError("settlement commission_rate must be between 0 and 1")
    return result


def _task_value(task, name, default=None):
    if isinstance(task, Mapping):
        return task.get(name, default)
    return getattr(task, name, default)


def _nonnegative_number(value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return 0.0
    number = float(value)
    return number if isfinite(number) and number >= 0 else 0.0


def _task_status(task):
    status = _task_value(task, "status")
    if isinstance(status, str):
        return status
    if _task_value(task, "cancelled_time") is not None:
        return "cancelled"
    if _task_value(task, "rejected_time") is not None:
        return "rejected"
    if _task_value(task, "expired_time") is not None:
        return "expired"
    if _task_value(task, "completion_time") is not None:
        return "completed"
    if _task_value(task, "pickup_time") is not None:
        return "delivering"
    if _task_value(task, "assigned_time") is not None:
        return "to_pickup"
    return "waiting"


def _task_sort_key(task_id):
    if isinstance(task_id, int) and not isinstance(task_id, bool):
        return (0, task_id, "")
    if isinstance(task_id, str):
        return (1, 0, task_id)
    return (2, 0, repr(task_id))


def _task_values(tasks):
    if tasks is None:
        return []
    if isinstance(tasks, Mapping):
        return list(tasks.values())
    if isinstance(tasks, (str, bytes)):
        return []
    try:
        return list(tasks)
    except TypeError:
        return [tasks]


class NoneSettlementModel:
    """The default disabled model: no records and no costs."""

    name = "none"
    enabled = False
    rates: dict = {}

    def settle(self, task):
        return None


class BasicSettlementModel:
    """Configurable per-order settlement model (see module docstring)."""

    name = "basic"
    enabled = True

    def __init__(self, **rates):
        self.rates = validate_settlement_rates(**rates)
        for name, value in self.rates.items():
            setattr(self, name, value)

    def settle(self, task):
        """Return a settlement record for a terminal task, else ``None``."""
        status = _task_status(task)
        if status not in SETTLEMENT_TERMINAL_STATUSES:
            return None
        completed = status == "completed"
        quoted_reward = _nonnegative_number(_task_value(task, "reward", 0.0))
        reward = quoted_reward if completed else 0.0
        penalties = _nonnegative_number(
            _task_value(task, "penalty_applied", 0.0))
        pickup_distance = _nonnegative_number(
            _task_value(task, "pickup_distance_m", 0.0))
        delivery_distance = _nonnegative_number(
            _task_value(task, "delivery_distance_m", 0.0))
        distance = pickup_distance + delivery_distance

        record = {
            "task_id": _task_value(task, "task_id"),
            "status": status,
            "completed": completed,
            "settled": True,
            "model": self.name,
            "quoted_reward": quoted_reward,
            "reward": reward,
            "penalties": penalties,
            "pickup_distance_m": pickup_distance,
            "delivery_distance_m": delivery_distance,
            "distance_m": distance,
        }
        for cost_key, rate_key in DISTANCE_RATE_BY_COST.items():
            record[cost_key] = self.rates[rate_key] * distance
        for cost_key, rate_key in FIXED_FEE_RATE_BY_COST.items():
            record[cost_key] = self.rates[rate_key] if completed else 0.0
        record["direct_cost"] = sum(
            record[cost_key] for cost_key in (
                "energy_cost", "charging_cost", "maintenance_cost",
                "battery_depreciation_cost", "pad_fee_cost", "insurance_cost",
                "labor_cost"))
        record["platform_commission"] = self.rates["commission_rate"] * reward
        record["platform_commission_rate"] = self.rates["commission_rate"]
        record["total_cost"] = (
            record["direct_cost"] + record["platform_commission"])
        record["owner_net"] = (
            reward - penalties - record["direct_cost"]
            - record["platform_commission"])
        record["platform_profit"] = record["platform_commission"]
        record["overall_profit"] = (
            reward - penalties - record["direct_cost"])
        record["formulas"] = deepcopy(FORMULAS)
        return record


SETTLEMENT_MODELS = {
    "none": NoneSettlementModel,
    "basic": BasicSettlementModel,
}


def resolve_settlement_model(name, rates=None):
    """Build the registered model for ``name`` with validated ``rates``."""
    validate_settlement_model(name)
    if rates is None:
        normalized = validate_settlement_rates()
    else:
        normalized = validate_settlement_rates(**rates)
    if name == "none":
        return NoneSettlementModel()
    return SETTLEMENT_MODELS[name](**normalized)


def _empty_summary():
    return deepcopy(_NONE_SUMMARY)


def _summary(records):
    summary = _empty_summary()
    summary["settled_tasks"] = len(records)
    summary["settled_completed_tasks"] = sum(
        bool(record["completed"]) for record in records)
    summary["settled_distance_m"] = float(
        sum(record["distance_m"] for record in records))
    for key in SETTLEMENT_SUMMARY_FIELDS:
        if key in _COUNT_SUMMARY_FIELDS or key == "settled_distance_m":
            continue
        record_key = "reward" if key == "revenue" else key
        summary[key] = float(sum(record[record_key] for record in records))
    return summary


def build_settlement_ledger(tasks, model):
    """Derive the settlement ledger from task records and a resolved model.

    Pure/read-only: the task inputs and model are never modified.  Records
    are sorted by task id.  Active (non-terminal) tasks are omitted.
    """
    records = []
    if getattr(model, "enabled", False):
        iterable = _task_values(tasks)
        for task in iterable:
            record = model.settle(task)
            if record is not None:
                records.append(record)
        records.sort(key=lambda record: _task_sort_key(record["task_id"]))
    return {
        "schema_version": SETTLEMENT_SCHEMA_VERSION,
        "model": getattr(model, "name", "none"),
        "enabled": bool(getattr(model, "enabled", False)),
        "currency": SETTLEMENT_CURRENCY,
        "rates": deepcopy(dict(getattr(model, "rates", {}) or {})),
        "rate_units": deepcopy(SETTLEMENT_RATE_UNITS),
        "cost_items": list(SETTLEMENT_COST_ITEMS),
        "records": records,
        "summary": _summary(records) if records else _empty_summary(),
        "formulas": deepcopy(FORMULAS) if getattr(model, "enabled", False) else {},
        "treatment": deepcopy(SETTLEMENT_TREATMENT),
        "notes": list(SETTLEMENT_NOTES),
    }
