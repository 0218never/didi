"""Opt-in low-battery emergency return / alternate-landing model (P0 subset).

``emergency_model="none"`` (the default) disables every emergency decision and
keeps the historical continuous engine behaviour byte-for-byte.  ``"basic"``
enables the deterministic emergency policy implemented by
:class:`drone_swarm_sim.continuous_session.ContinuousUrbanSimulationEngine`:

* dispatch feasibility adds an estimated empty return leg from the delivery
  destination to a usable pad (own home pad first, otherwise the nearest
  available, statically reachable pad);
* active pre-pickup orders are requeued when the estimated remaining mission
  plus reserve plus return leg exceeds the current battery, and the drone is
  sent to a usable pad;
* picked-up deliveries continue while the battery can cover the remaining
  delivery, the configured reserve and the return leg; otherwise the drone
  lands at the nearest usable pad, keeps order ownership and the package, and
  resumes the delivery after recharging if the pad allows charging;
* idle drones that cannot reach their home pad are diverted to the nearest
  usable alternate pad, or held in place with an event when none is usable.

``"basic"`` requires an enabled resource model and ``facility_model="basic"``.
The model is an energy-budget approximation only: it does not model weather,
airspace, faults, battery chemistry, charger queues or real flight safety.
"""
from __future__ import annotations

EMERGENCY_MODEL_NAMES = ("none", "basic")

#: Event types emitted by the basic emergency model.  ``emergency_pad_arrived``
#: is the arrival counterpart of the two diversion decisions
#: (``emergency_return`` for idle/pre-pickup and ``emergency_landing`` for
#: picked-up deliveries).  ``emergency_hold`` means no usable pad was reachable.
EMERGENCY_EVENTS = (
    "emergency_return",
    "emergency_landing",
    "emergency_pad_arrived",
    "emergency_hold",
)


def validate_emergency_model(name) -> str:
    """Return ``name`` when it selects a supported emergency model."""
    if not isinstance(name, str) or name not in EMERGENCY_MODEL_NAMES:
        raise ValueError(
            f"Unknown emergency model: {name!r}; expected one of "
            + ", ".join(repr(item) for item in EMERGENCY_MODEL_NAMES))
    return name


def emergency_model_names() -> list[str]:
    """Return the built-in emergency model names in registry order."""
    return list(EMERGENCY_MODEL_NAMES)
