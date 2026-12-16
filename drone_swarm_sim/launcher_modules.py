"""Extension registry for optional launcher modules with their own CLI flags.

The launcher page discovers assignment policies, fleet planners, admission
policies, trajectory smoothers and dynamics models directly from their own
registries.  This small registry is only for *additional* switches that do not
fit those categories and need their own ``run_session_server.py`` flag.  Plugins
imported through ``run_launcher.py --plugin-module`` may call
:func:`register_launcher_module` so their switches appear on the page without
editing the launcher.

A spec is a mapping with:

``id``
    Unique nonempty identifier used as the checkbox value and by
    :func:`run_launcher.build_command`.
``label`` / ``description``
    Human-readable text rendered on the page (``label`` defaults to ``id``).
``flag`` / ``arg``
    The server flag to append and an optional argument value.  ``flag`` must be
    nonempty even for an unavailable stub, so it can be enabled later without
    changing the spec shape.
``available``
    When false the checkbox is rendered disabled with an "未实现" badge and
    selecting it raises ``ValueError``.  Defaults to true.

The module depends only on the standard library and does not touch simulation
logic.
"""
from __future__ import annotations

from typing import Any, Mapping

_launcher_modules: dict[str, dict[str, Any]] = {}


def _nonempty_string(value: object, kind: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{kind} must be a nonempty string")
    return value.strip()


def register_launcher_module(spec: Mapping[str, Any]) -> dict[str, Any]:
    """Register (or replace) a launcher module spec and return a copy of it.

    Raises ``ValueError`` for a malformed spec.  ``available=False`` specs are
    accepted so future modules can be shown as disabled placeholders.
    """
    if not isinstance(spec, Mapping):
        raise ValueError("launcher module spec must be a mapping")
    identifier = _nonempty_string(spec.get("id"), "launcher module id")
    flag = _nonempty_string(spec.get("flag"), "launcher module flag")
    label_value = spec.get("label", identifier)
    label = _nonempty_string(label_value, "launcher module label")
    description = spec.get("description", "")
    if description is None:
        description = ""
    if not isinstance(description, str):
        raise ValueError("launcher module description must be a string")
    available_value = spec.get("available", True)
    if not isinstance(available_value, bool):
        raise ValueError("launcher module available must be a boolean")
    arg = spec.get("arg")
    if isinstance(arg, bool) or isinstance(arg, (list, tuple, dict, set)):
        raise ValueError("launcher module arg must be a string, number or None")
    arg = None if arg is None else str(arg)
    if arg == "":
        arg = None
    normalized: dict[str, Any] = {
        "id": identifier,
        "label": label,
        "description": description,
        "flag": flag,
        "arg": arg,
        "available": available_value,
    }
    for key in ("order", "category"):
        if key in spec:
            normalized[key] = spec[key]
    _launcher_modules[identifier] = normalized
    return dict(normalized)


def unregister_launcher_module(identifier: str) -> None:
    """Remove a launcher module; raise ``ValueError`` when it is unknown."""
    if not isinstance(identifier, str):
        raise ValueError("Unknown launcher module")
    try:
        del _launcher_modules[identifier]
    except KeyError:
        raise ValueError("Unknown launcher module") from None


def launcher_module_specs() -> list[dict[str, Any]]:
    """Return copies of registered launcher module specs in insertion order."""
    return [dict(spec) for spec in _launcher_modules.values()]
