"""Opt-in pad/charger facility state for the continuous 3D engine.

The facility layer is a small, deterministic P0 operations model built from
``UrbanScene.pads``.  It is selected by the engine / service keyword
``facility_model``: ``"none"`` (the default) leaves every existing behaviour
unchanged, ``"basic"`` enables home-pad assignment, pad occupancy and charging.

A normalized pad is a plain dictionary with:

``id``
    Nonempty string.  When a scene pad omits ``id`` a deterministic
    ``pad-<index>`` identifier (index in ``scene.pads``) is generated.
    Duplicate identifiers are rejected.
``position``
    Finite ``(x, y, altitude)`` tuple in world metres.
``capacity``
    Positive integer number of home/occupancy slots.  Defaults to the engine
    ``pad_capacity`` (itself default 1).  An explicit pad value wins.
``available``
    Boolean, default ``True``.  Unavailable pads are never assigned as homes
    and can never be used for charging.
``charging``
    Boolean, default ``True``.  When false the pad can still be a home (idle
    drones may dock there) but no drone charges there.

The normalizer validates the known fields strictly (bool is not accepted as a
number; positions must be finite; capacity must be a positive ``int``; flags
must be real ``bool`` values).  Unknown fields are ignored, not copied into
the normalized state and never interpreted, so scene metadata such as labels
is harmless.  A pad mapping must provide ``x``, ``y`` and ``altitude``.

Capacity beyond one is an assignment/reservation bound.  Continuous physical
separation (``2 * radius_m``) remains authoritative: only one drone can be at
a pad's single world point at a time.  Extra home holders queue (wait) for the
physical pad; see ``docs/URBAN_SIMULATION.md``.
"""
from __future__ import annotations

from collections.abc import Mapping
from math import isfinite

FACILITY_MODEL_NAMES = ("none", "basic")
DEFAULT_PAD_CAPACITY = 1

#: Fields interpreted by the facility layer.  Other pad fields are ignored.
KNOWN_PAD_FIELDS = frozenset(
    ("id", "x", "y", "altitude", "capacity", "charging", "available"))


def validate_facility_model(name) -> str:
    """Return ``name`` when it selects a supported facility model."""
    if not isinstance(name, str) or name not in FACILITY_MODEL_NAMES:
        raise ValueError(
            f"Unknown facility model: {name!r}; expected one of "
            + ", ".join(repr(item) for item in FACILITY_MODEL_NAMES))
    return name


def facility_model_names() -> list[str]:
    """Return the built-in facility model names in registry order."""
    return list(FACILITY_MODEL_NAMES)


def validate_pad_capacity(value, label: str = "pad_capacity") -> int:
    """Validate a positive integer pad capacity / default slot count."""
    if type(value) is not int or value < 1:
        raise ValueError(f"{label} must be a positive integer")
    return value


def _finite_coordinate(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} must be a finite number")
    number = float(value)
    if not isfinite(number):
        raise ValueError(f"{label} must be a finite number")
    return number


def normalize_facilities(pads, *, default_capacity: int = DEFAULT_PAD_CAPACITY):
    """Validate and normalize ``scene.pads`` for the basic facility model.

    Returns a new list of dicts with keys ``id``, ``position``, ``capacity``,
    ``available`` and ``charging`` in scene-pad order.  Unknown fields are
    ignored.  Malformed pads raise ``ValueError`` with the pad index context.
    """
    default_capacity = validate_pad_capacity(default_capacity)
    if pads is None:
        return []
    if isinstance(pads, (str, bytes, bytearray, Mapping)):
        raise ValueError("scene pads must be a sequence of pad mappings")
    try:
        items = list(pads)
    except TypeError:
        raise ValueError(
            "scene pads must be a sequence of pad mappings") from None
    normalized = []
    seen_ids = set()
    for index, pad in enumerate(items):
        if not isinstance(pad, Mapping):
            raise ValueError(f"scene pads[{index}] must be a mapping")
        for key in ("x", "y", "altitude"):
            if key not in pad:
                raise ValueError(
                    f"scene pads[{index}] must provide x, y and altitude")
        x = _finite_coordinate(pad["x"], f"scene pads[{index}].x")
        y = _finite_coordinate(pad["y"], f"scene pads[{index}].y")
        altitude = _finite_coordinate(
            pad["altitude"], f"scene pads[{index}].altitude")
        if "id" in pad:
            pad_id = pad["id"]
            if not isinstance(pad_id, str) or not pad_id:
                raise ValueError(
                    f"scene pads[{index}].id must be a nonempty string")
        else:
            pad_id = f"pad-{index}"
        if pad_id in seen_ids:
            raise ValueError(
                f"scene pads[{index}].id duplicates pad id {pad_id!r}")
        seen_ids.add(pad_id)
        capacity = validate_pad_capacity(
            pad.get("capacity", default_capacity),
            f"scene pads[{index}].capacity")
        flags = {}
        for name, default in (("charging", True), ("available", True)):
            value = pad.get(name, default)
            if type(value) is not bool:
                raise ValueError(
                    f"scene pads[{index}].{name} must be a boolean")
            flags[name] = value
        normalized.append({
            "id": pad_id,
            "position": (x, y, altitude),
            "capacity": capacity,
            "available": flags["available"],
            "charging": flags["charging"],
        })
    return normalized


def facility_pad_records(pads):
    """Return JSON-friendly copies of normalized pads (position as a list)."""
    return [{
        "id": pad["id"],
        "position": list(pad["position"]),
        "capacity": pad["capacity"],
        "available": pad["available"],
        "charging": pad["charging"],
    } for pad in pads]
