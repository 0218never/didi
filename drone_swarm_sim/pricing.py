"""Optional modular order pricing layer for the 3D session.

Models are selected by name from a small registry. The default ``"manual"``
model keeps legacy behavior: the reward supplied by the caller is used as-is.
The built-in ``"ride_hailing"`` model computes a simplified Didi-like quote
from the static delivery-leg distance, the order weight and the order priority.

The ride-hailing model defines:

* ``base_fare`` -- a fixed amount per order;
* ``per_meter`` -- fare per metre of the delivery leg origin -> destination;
* ``weight_fee_per_kg`` -- surcharge per kilogram of order weight;
* ``priority_surcharge`` -- multiplicative surcharge per priority unit.

Its quote is::

    reward = max(0, (base_fare + per_meter * delivery_distance_m
                     + weight_fee_per_kg * weight_kg)
                    * (1 + priority_surcharge * priority))

The returned value is a plain Python float and is never rounded here, so any
serialization rounding happens at the caller's boundary. Pricing is stateless
and deterministic and never mutates engine state.

This is a simplified quote model for experiments, not a real market-clearing
mechanism: it uses the static shortest delivery leg only, ignores pickup
distance, waiting time, traffic, time of day, surge multipliers, competition
and congestion, and does not model matching or willingness to pay.
"""
from __future__ import annotations

import math

#: Settings accepted by the built-in configurable pricing models.
PRICING_SETTING_NAMES = (
    "base_fare",
    "per_meter",
    "weight_fee_per_kg",
    "priority_surcharge",
)

DEFAULT_BASE_FARE = 5.0
DEFAULT_PER_METER = 0.2
DEFAULT_WEIGHT_FEE_PER_KG = 2.0
DEFAULT_PRIORITY_SURCHARGE = 0.2


def _finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return value


def _nonnegative_number(value, name):
    value = _finite_number(value, name)
    if value < 0:
        raise ValueError(f"{name} must be a finite nonnegative number")
    return value


def _nonnegative_priority(value):
    if type(value) is not int or value < 0:
        raise ValueError("priority must be a nonnegative integer")
    return value


def validate_pricing_settings(
    *,
    base_fare=DEFAULT_BASE_FARE,
    per_meter=DEFAULT_PER_METER,
    weight_fee_per_kg=DEFAULT_WEIGHT_FEE_PER_KG,
    priority_surcharge=DEFAULT_PRIORITY_SURCHARGE,
) -> dict:
    """Validate and normalize the built-in pricing settings.

    Every setting must be a finite nonnegative number; booleans, NaN and
    infinities are rejected.
    """
    return {
        "base_fare": _nonnegative_number(base_fare, "base_fare"),
        "per_meter": _nonnegative_number(per_meter, "per_meter"),
        "weight_fee_per_kg": _nonnegative_number(weight_fee_per_kg,
                                                 "weight_fee_per_kg"),
        "priority_surcharge": _nonnegative_number(priority_surcharge,
                                                  "priority_surcharge"),
    }


class ManualPricingModel:
    """Default model: return the caller-supplied reward unchanged."""

    def __init__(self, **settings):
        validate_pricing_settings(**settings)

    def configured(self, **settings):
        unknown = set(settings) - set(PRICING_SETTING_NAMES)
        if unknown:
            raise ValueError(f"Unknown pricing setting: {sorted(unknown)[0]}")
        return ManualPricingModel(**settings)

    def quote(self, delivery_distance_m, weight_kg, priority,
              supplied_reward=0.0):
        """Return the caller-supplied reward; distance and priority are ignored."""
        from .models import validate_reward

        return validate_reward(supplied_reward)


class RideHailingPricingModel:
    """Simplified ride-hailing quote based on the delivery leg."""

    def __init__(
        self,
        *,
        base_fare=DEFAULT_BASE_FARE,
        per_meter=DEFAULT_PER_METER,
        weight_fee_per_kg=DEFAULT_WEIGHT_FEE_PER_KG,
        priority_surcharge=DEFAULT_PRIORITY_SURCHARGE,
    ):
        settings = validate_pricing_settings(
            base_fare=base_fare,
            per_meter=per_meter,
            weight_fee_per_kg=weight_fee_per_kg,
            priority_surcharge=priority_surcharge,
        )
        for name, value in settings.items():
            setattr(self, name, value)

    def configured(self, **settings):
        values = {name: getattr(self, name) for name in PRICING_SETTING_NAMES}
        unknown = set(settings) - set(PRICING_SETTING_NAMES)
        if unknown:
            raise ValueError(f"Unknown pricing setting: {sorted(unknown)[0]}")
        values.update(settings)
        return RideHailingPricingModel(**values)

    def quote(self, delivery_distance_m, weight_kg, priority,
              supplied_reward=0.0):
        """Return the unrounded ride-hailing quote for one order.

        ``supplied_reward`` is accepted for interface compatibility and
        ignored. All inputs are validated: the distance and weight must be
        finite nonnegative numbers and the priority a nonnegative integer.
        """
        distance = _nonnegative_number(delivery_distance_m,
                                       "delivery_distance_m")
        weight = _nonnegative_number(weight_kg, "weight_kg")
        priority = _nonnegative_priority(priority)
        value = (self.base_fare
                 + self.per_meter * distance
                 + self.weight_fee_per_kg * weight) * (
                     1.0 + self.priority_surcharge * priority)
        if not math.isfinite(value):
            raise ValueError("computed reward must be finite")
        return max(0.0, value)


_pricing_models: dict[str, object] = {}


def _validate_name(name: object, kind: str) -> None:
    if not isinstance(name, str) or not name:
        raise ValueError(f"{kind} name must be a nonempty string")


def register_pricing_model(name: str, model) -> None:
    """Register a pricing model under a nonempty name."""
    _validate_name(name, "pricing model")
    if not callable(getattr(model, "quote", None)):
        raise TypeError("pricing model must provide a callable quote() method")
    _pricing_models[name] = model


def unregister_pricing_model(name: str) -> None:
    if not isinstance(name, str):
        raise ValueError("Unknown pricing model")
    try:
        del _pricing_models[name]
    except KeyError:
        raise ValueError("Unknown pricing model") from None


def get_pricing_model(name: str):
    if not isinstance(name, str) or name not in _pricing_models:
        raise ValueError("Unknown pricing model")
    return _pricing_models[name]


def pricing_model_names() -> list[str]:
    return list(_pricing_models)


def resolve_pricing_model(name: str, **settings):
    """Resolve ``name`` and apply validated built-in settings when supported."""
    normalized = validate_pricing_settings(**settings)
    model = get_pricing_model(name)
    configure = getattr(model, "configured", None)
    if callable(configure):
        model = configure(**normalized)
    return model


register_pricing_model("manual", ManualPricingModel())
register_pricing_model("ride_hailing", RideHailingPricingModel())
