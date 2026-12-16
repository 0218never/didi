"""Small, dependency-free wire contracts for simulation events and snapshots."""

from __future__ import annotations

from dataclasses import dataclass
import json
from typing import Any, Mapping, Sequence


CURRENT_VERSION = 1


def canonical_json(value: Any) -> str:
    """Return deterministic JSON suitable for persistence and comparisons."""
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


def canonical_equal(left: Any, right: Any) -> bool:
    """Compare JSON-compatible values using their canonical representation."""
    return canonical_json(left) == canonical_json(right)


@dataclass(frozen=True)
class EventRecord:
    version: int
    seq: int
    tick: int
    type: str
    payload: dict[str, Any]
    source: str | None = None

    def __init__(self, seq: int, tick: int, type: str, payload: Mapping[str, Any], source: str | None = None, version: int = CURRENT_VERSION):
        if version != CURRENT_VERSION:
            raise ValueError(f"unsupported version: {version!r}")
        if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
            raise ValueError("seq must be a non-negative integer")
        if isinstance(tick, bool) or not isinstance(tick, int) or tick < 0:
            raise ValueError("tick must be a non-negative integer")
        if not isinstance(type, str) or not type:
            raise ValueError("type must be a non-empty string")
        if not isinstance(payload, Mapping):
            raise ValueError("payload must be a mapping")
        if source is not None and (not isinstance(source, str) or not source):
            raise ValueError("source must be a non-empty string or None")
        object.__setattr__(self, "version", version)
        object.__setattr__(self, "seq", seq)
        object.__setattr__(self, "tick", tick)
        object.__setattr__(self, "type", type)
        object.__setattr__(self, "payload", dict(payload))
        object.__setattr__(self, "source", source)

    def to_dict(self) -> dict[str, Any]:
        result = {"version": self.version, "seq": self.seq, "tick": self.tick, "type": self.type, "payload": self.payload}
        if self.source is not None:
            result["source"] = self.source
        return result

    @classmethod
    def from_dict(cls, value: Mapping[str, Any]) -> "EventRecord":
        if not isinstance(value, Mapping):
            raise ValueError("event record must be a mapping")
        required = {"version", "seq", "tick", "type", "payload"}
        if set(value) - required - {"source"} or not required.issubset(value):
            raise ValueError("malformed event record fields")
        return cls(value["seq"], value["tick"], value["type"], value["payload"], value.get("source"), value["version"])


@dataclass(frozen=True)
class Snapshot:
    version: int
    tick: int
    state: dict[str, Any]

    def __init__(self, tick: int, state: Mapping[str, Any], version: int = CURRENT_VERSION):
        if version != CURRENT_VERSION or not isinstance(tick, int) or isinstance(tick, bool) or tick < 0:
            raise ValueError("invalid snapshot")
        if not isinstance(state, Mapping):
            raise ValueError("state must be a mapping")
        object.__setattr__(self, "version", version); object.__setattr__(self, "tick", tick); object.__setattr__(self, "state", dict(state))

    def to_dict(self) -> dict[str, Any]:
        return {"version": self.version, "tick": self.tick, "state": self.state}


def validate_monotonic_sequence(records: Sequence[EventRecord]) -> None:
    previous = -1
    for record in records:
        if not isinstance(record, EventRecord) or record.seq <= previous:
            raise ValueError("event sequence must be strictly increasing")
        previous = record.seq

