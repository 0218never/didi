"""Optional modular payload and battery resource layer for the 3D session.

Models are selected by name from a small registry. The default ``"none"`` model
disables all resource enforcement and keeps legacy behavior unchanged. The
built-in ``"basic"`` model is a lightweight, documented payload/battery
accounting model; it is not a full battery chemistry or power-system model.

The basic model defines:

* payload capacity in kilograms;
* battery capacity in watt-hours;
* base energy consumption in Wh per metre flown with an empty payload;
* a payload energy factor so the loaded multiplier is
  ``1 + payload_energy_factor * weight_kg``;
* a reserve fraction of battery capacity required by dispatch feasibility;
* idle recharge in Wh per tick for stationary drones.

Mission energy is the empty pickup leg plus the loaded delivery leg::

    mission_energy = energy_per_meter_wh * (
        pickup_m + delivery_m * (1 + payload_energy_factor * weight_kg))

Dispatch feasibility requires ``weight_kg <= payload_capacity_kg`` and
``battery_wh >= mission_energy + reserve_fraction * battery_capacity_wh``.
The continuous engine's opt-in ``emergency_model="basic"`` adds an estimated
empty return leg from the delivery destination to a usable pad on top of that
budget (see ``drone_swarm_sim/emergency.py`` and the continuous-session
documentation); the resource model itself is unchanged.
Actual detours can still exceed the estimate and trigger the engine's runtime
resource guard; a held step recharges stationary drones so they can recover.
"""
from __future__ import annotations

import math
from collections.abc import Mapping

#: Settings accepted by the built-in configurable resource model.
RESOURCE_SETTING_NAMES = (
    "payload_capacity_kg",
    "battery_capacity_wh",
    "energy_per_meter_wh",
    "payload_energy_factor",
    "battery_reserve_fraction",
    "idle_recharge_wh_per_tick",
)

#: Optional informational label accepted in a per-drone profile.
DRONE_PROFILE_LABEL = "label"

#: All fields accepted in a per-drone resource profile.
DRONE_PROFILE_FIELDS = frozenset(RESOURCE_SETTING_NAMES + (DRONE_PROFILE_LABEL,))

DEFAULT_PAYLOAD_CAPACITY_KG = 5.0
DEFAULT_BATTERY_CAPACITY_WH = 500.0
DEFAULT_ENERGY_PER_METER_WH = 1.0
DEFAULT_PAYLOAD_ENERGY_FACTOR = 0.1
DEFAULT_BATTERY_RESERVE_FRACTION = 0.1
DEFAULT_IDLE_RECHARGE_WH_PER_TICK = 2.0

# Absolute tolerance used so exactly nominal configurations are not rejected
# by floating-point noise.
_ENERGY_TOLERANCE_WH = 1e-9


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


def _weight_kg(value):
    value = _finite_number(value, "weight_kg")
    if value < 0:
        raise ValueError("weight_kg must be a finite nonnegative number")
    return value


def validate_resource_settings(
    *,
    payload_capacity_kg=DEFAULT_PAYLOAD_CAPACITY_KG,
    battery_capacity_wh=DEFAULT_BATTERY_CAPACITY_WH,
    energy_per_meter_wh=DEFAULT_ENERGY_PER_METER_WH,
    payload_energy_factor=DEFAULT_PAYLOAD_ENERGY_FACTOR,
    battery_reserve_fraction=DEFAULT_BATTERY_RESERVE_FRACTION,
    idle_recharge_wh_per_tick=DEFAULT_IDLE_RECHARGE_WH_PER_TICK,
) -> dict:
    """Validate and normalize all built-in resource settings.

    Capacities, energy per metre, payload factor and recharge must be finite
    and nonnegative; the reserve fraction must be finite and in ``[0, 1]``.
    """
    payload = _nonnegative_number(payload_capacity_kg, "payload_capacity_kg")
    battery = _nonnegative_number(battery_capacity_wh, "battery_capacity_wh")
    energy = _nonnegative_number(energy_per_meter_wh, "energy_per_meter_wh")
    factor = _nonnegative_number(payload_energy_factor, "payload_energy_factor")
    reserve = _finite_number(battery_reserve_fraction, "battery_reserve_fraction")
    if not 0.0 <= reserve <= 1.0:
        raise ValueError("battery_reserve_fraction must be between 0 and 1")
    recharge = _nonnegative_number(idle_recharge_wh_per_tick,
                                   "idle_recharge_wh_per_tick")
    return {
        "payload_capacity_kg": payload,
        "battery_capacity_wh": battery,
        "energy_per_meter_wh": energy,
        "payload_energy_factor": factor,
        "battery_reserve_fraction": reserve,
        "idle_recharge_wh_per_tick": recharge,
    }


def _profile_fields(profile, index):
    """Return a public-field mapping for one profile mapping/object."""
    if isinstance(profile, Mapping):
        return dict(profile)
    if profile is None or isinstance(
            profile, (str, bytes, bytearray, int, float, bool)):
        raise ValueError(
            f"drone_profiles[{index}] must be a mapping or attribute object")
    state = getattr(profile, "__dict__", None)
    if isinstance(state, Mapping):
        return {key: value for key, value in state.items()
                if not str(key).startswith("_")}
    fields = {name: getattr(profile, name) for name in DRONE_PROFILE_FIELDS
              if hasattr(profile, name)}
    if not fields:
        raise ValueError(
            f"drone_profiles[{index}] must be a mapping or attribute object "
            "with resource profile fields")
    return fields


def normalize_drone_profiles(profiles, *, drone_count, defaults=None):
    """Validate per-drone profiles and inherit missing settings from defaults.

    ``profiles`` is a sequence of mappings or attribute objects, one per drone
    in drone index order.  Each profile may override any subset of the six
    :data:`RESOURCE_SETTING_NAMES`; missing fields are copied from
    ``defaults`` (the engine-level resource settings).  An optional string
    ``label`` is kept for informational purposes only.  Unknown fields are
    rejected.  The result is a list of fully resolved profile dictionaries
    (all six settings plus ``label`` when supplied), or ``None`` when no
    profiles were supplied.
    """
    if type(drone_count) is not int or drone_count < 1:
        raise ValueError("drone_count must be a positive integer")
    base = validate_resource_settings(**dict(defaults or {}))
    if profiles is None:
        return None
    if isinstance(profiles, (str, bytes, bytearray, Mapping)):
        raise ValueError(
            "drone_profiles must be a sequence of profile mappings or "
            "objects, one per drone")
    try:
        items = list(profiles)
    except TypeError:
        raise ValueError(
            "drone_profiles must be a sequence of profile mappings or "
            "objects, one per drone") from None
    if len(items) != drone_count:
        raise ValueError(
            f"drone_profiles must contain exactly {drone_count} profiles "
            f"(one per drone); got {len(items)}")
    normalized = []
    for index, profile in enumerate(items):
        fields = _profile_fields(profile, index)
        unknown = sorted((str(key) for key in fields
                          if key not in DRONE_PROFILE_FIELDS))
        if unknown:
            raise ValueError(
                f"drone_profiles[{index}] has unknown field(s): "
                + ", ".join(unknown))
        merged = dict(base)
        for name in RESOURCE_SETTING_NAMES:
            if name in fields:
                merged[name] = fields[name]
        try:
            settings = validate_resource_settings(**merged)
        except ValueError as exc:
            raise ValueError(f"drone_profiles[{index}]: {exc}") from None
        entry = {name: settings[name] for name in RESOURCE_SETTING_NAMES}
        if DRONE_PROFILE_LABEL in fields:
            label = fields[DRONE_PROFILE_LABEL]
            if not isinstance(label, str):
                raise ValueError(
                    f"drone_profiles[{index}].label must be a string")
            entry[DRONE_PROFILE_LABEL] = label
        normalized.append(entry)
    return normalized


class _NoneResourceModel:
    """Default model: resource accounting disabled, every mission feasible."""

    enabled = False
    payload_capacity_kg = DEFAULT_PAYLOAD_CAPACITY_KG
    battery_capacity_wh = DEFAULT_BATTERY_CAPACITY_WH
    energy_per_meter_wh = DEFAULT_ENERGY_PER_METER_WH
    payload_energy_factor = DEFAULT_PAYLOAD_ENERGY_FACTOR
    battery_reserve_fraction = DEFAULT_BATTERY_RESERVE_FRACTION
    idle_recharge_wh_per_tick = DEFAULT_IDLE_RECHARGE_WH_PER_TICK

    def configured(self, **settings):
        # Validate settings even when disabled so invalid configurations are
        # rejected consistently; the settings themselves have no effect.
        validate_resource_settings(**settings)
        return self

    def loaded_energy_multiplier(self, weight_kg):
        _weight_kg(weight_kg)
        return 1.0

    def mission_energy(self, pickup_m, delivery_m, weight_kg):
        return 0.0

    def can_mission(self, battery_wh, pickup_m, delivery_m, weight_kg):
        return True

    def step_energy(self, distance_m, weight_kg):
        return 0.0

    def can_step(self, battery_wh, distance_m, weight_kg):
        return True

    def recharge(self, battery_wh, ticks=1):
        return battery_wh


class BasicResourceModel:
    """Configurable payload/battery model with a linear energy relation.

    The loaded movement multiplier is ``1 + payload_energy_factor * weight_kg``
    and depends only on the payload currently carried. Pickup legs are flown
    empty (weight zero); delivery legs use the task weight. Energy is linear in
    distance. The model ignores wind, altitude, speed, battery chemistry and
    charge efficiency; those are intentionally out of scope.
    """

    enabled = True

    def __init__(
        self,
        *,
        payload_capacity_kg=DEFAULT_PAYLOAD_CAPACITY_KG,
        battery_capacity_wh=DEFAULT_BATTERY_CAPACITY_WH,
        energy_per_meter_wh=DEFAULT_ENERGY_PER_METER_WH,
        payload_energy_factor=DEFAULT_PAYLOAD_ENERGY_FACTOR,
        battery_reserve_fraction=DEFAULT_BATTERY_RESERVE_FRACTION,
        idle_recharge_wh_per_tick=DEFAULT_IDLE_RECHARGE_WH_PER_TICK,
    ):
        settings = validate_resource_settings(
            payload_capacity_kg=payload_capacity_kg,
            battery_capacity_wh=battery_capacity_wh,
            energy_per_meter_wh=energy_per_meter_wh,
            payload_energy_factor=payload_energy_factor,
            battery_reserve_fraction=battery_reserve_fraction,
            idle_recharge_wh_per_tick=idle_recharge_wh_per_tick,
        )
        for name, value in settings.items():
            setattr(self, name, value)

    def configured(self, **settings):
        values = {name: getattr(self, name) for name in RESOURCE_SETTING_NAMES}
        unknown = set(settings) - set(RESOURCE_SETTING_NAMES)
        if unknown:
            raise ValueError(f"Unknown resource setting: {sorted(unknown)[0]}")
        values.update(settings)
        return BasicResourceModel(**values)

    def loaded_energy_multiplier(self, weight_kg):
        """Return the movement energy multiplier for ``weight_kg``."""
        weight = _weight_kg(weight_kg)
        return 1.0 + self.payload_energy_factor * weight

    def mission_energy(self, pickup_m, delivery_m, weight_kg):
        """Energy for an empty pickup leg plus a loaded delivery leg, in Wh."""
        pickup = _nonnegative_number(pickup_m, "pickup_m")
        delivery = _nonnegative_number(delivery_m, "delivery_m")
        weight = _weight_kg(weight_kg)
        return self.energy_per_meter_wh * (
            pickup + delivery * self.loaded_energy_multiplier(weight))

    def can_mission(self, battery_wh, pickup_m, delivery_m, weight_kg):
        """Whether dispatch should consider the estimated mission feasible.

        Requires payload capacity and enough battery for the empty pickup leg,
        the loaded delivery leg and the configured reserve fraction of the
        battery capacity. The estimate uses static shortest distances, so a
        later detour may still trigger a safe runtime hold.
        """
        weight = _weight_kg(weight_kg)
        battery = _nonnegative_number(battery_wh, "battery_wh")
        pickup = _nonnegative_number(pickup_m, "pickup_m")
        delivery = _nonnegative_number(delivery_m, "delivery_m")
        if weight > self.payload_capacity_kg:
            return False
        required = (self.mission_energy(pickup, delivery, weight)
                    + self.battery_reserve_fraction * self.battery_capacity_wh)
        return battery + _ENERGY_TOLERANCE_WH >= required

    def step_energy(self, distance_m, weight_kg):
        """Energy for one committed movement of ``distance_m`` metres, in Wh."""
        distance = _nonnegative_number(distance_m, "distance_m")
        weight = _weight_kg(weight_kg)
        return (distance * self.energy_per_meter_wh
                * self.loaded_energy_multiplier(weight))

    def can_step(self, battery_wh, distance_m, weight_kg):
        """Whether the drone can carry ``weight_kg`` over ``distance_m`` now.

        Runtime movement only requires the step's own energy (the dispatch
        reserve is not re-applied here) and the payload capacity. No negative
        battery is allowed.
        """
        battery = _nonnegative_number(battery_wh, "battery_wh")
        weight = _weight_kg(weight_kg)
        if weight > self.payload_capacity_kg:
            return False
        required = self.step_energy(distance_m, weight)
        return battery + _ENERGY_TOLERANCE_WH >= required

    def recharge(self, battery_wh, ticks=1):
        """Recharge a stationary drone, capped at the battery capacity."""
        battery = _nonnegative_number(battery_wh, "battery_wh")
        if type(ticks) is not int or ticks < 0:
            raise ValueError("ticks must be a nonnegative integer")
        return min(self.battery_capacity_wh,
                   battery + self.idle_recharge_wh_per_tick * ticks)


_resource_models: dict[str, object] = {}


def _validate_name(name: object, kind: str) -> None:
    if not isinstance(name, str) or not name:
        raise ValueError(f"{kind} name must be a nonempty string")


def register_resource_model(name: str, model) -> None:
    """Register a resource model under a nonempty name."""
    _validate_name(name, "resource model")
    for method in ("mission_energy", "can_mission", "step_energy", "can_step",
                   "recharge"):
        if not callable(getattr(model, method, None)):
            raise TypeError(
                f"resource model must provide a callable {method}() method")
    _resource_models[name] = model


def unregister_resource_model(name: str) -> None:
    if not isinstance(name, str):
        raise ValueError("Unknown resource model")
    try:
        del _resource_models[name]
    except KeyError:
        raise ValueError("Unknown resource model") from None


def get_resource_model(name: str):
    if not isinstance(name, str) or name not in _resource_models:
        raise ValueError("Unknown resource model")
    return _resource_models[name]


def resource_model_names() -> list[str]:
    return list(_resource_models)


def resolve_resource_model(name: str, **settings):
    """Resolve ``name`` and apply validated built-in settings when supported."""
    normalized = validate_resource_settings(**settings)
    model = get_resource_model(name)
    configure = getattr(model, "configured", None)
    if callable(configure):
        model = configure(**normalized)
    return model


register_resource_model("none", _NoneResourceModel())
register_resource_model("basic", BasicResourceModel())
