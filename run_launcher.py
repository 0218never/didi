"""Dependency-free local launcher for the drone swarm session server.

Run ``python run_launcher.py`` and open http://127.0.0.1:8090.  The launcher
only discovers local scenes, builds an argv for ``run_session_server.py`` and
spawns it as a subprocess; it never touches simulation logic itself.
"""
from __future__ import annotations

import argparse
import html
import http.client
import importlib
import json
import math
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import webbrowser
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Mapping
from urllib.parse import parse_qs, urlsplit

from drone_swarm_sim import (
    collision,
    dynamics,
    emergency,
    facilities,
    policies,
    pricing,
    resources,
    settlement,
    trajectory,
)
from drone_swarm_sim.cityjson import cityjson_to_scene, is_cityjson_data
from drone_swarm_sim.launcher_modules import launcher_module_specs

ROOT = Path(__file__).resolve().parent
SCENARIOS_DIR = ROOT / "scenarios"
SERVER_SCRIPT = ROOT / "run_session_server.py"
DEFAULT_HOST = "127.0.0.1"
DEFAULT_LAUNCHER_PORT = 8090
DEFAULT_SESSION_PORT = 8080
READY_TIMEOUT_S = 30.0
PLUGIN_MODULES: list[str] = []

DEFAULT_NUMBERS = {
    "port": DEFAULT_SESSION_PORT,
    "drones": 5,
    "hz": 2.0,
    "voxel_size": 1.0,
    "max_altitude": 20.0,
    "queue_limit": 32,
    "max_wait": 120,
}

# Values that mean "use the server default" and therefore omit the CLI flag.
# Every other choice is validated against the live registries at build time.
DEFAULT_TRAJECTORY = "linear"
DEFAULT_DYNAMICS = "none"
DEFAULT_COLLISION = "voxel"
DEFAULT_RESOURCE = "none"
DEFAULT_PRICING = "manual"

# The graphical launcher defaults 3D sessions to the continuous map engine.
# ``voxel`` remains available as an explicit legacy compatibility option; 2D
# sessions always use the legacy grid engine.
DEFAULT_MAP_MODE = "continuous"
LEGACY_MAP_MODE = "voxel"

# Continuous engine defaults and CLI flags (kept in sync with
# run_session_server.py).  These options are only sent to the server when a
# continuous session is selected and the value differs from the server default.
DEFAULT_TICK_SECONDS = 1.0
DEFAULT_MAX_SPEED_M_S = 2.0
DEFAULT_PLANNER_SAMPLE_COUNT = 384
DEFAULT_PLANNER_SEED = 0
DEFAULT_DYNAMICS_MAX_SPEED_M_S = 2.0
DEFAULT_DYNAMICS_MAX_ACCELERATION_M_S2 = 4.0
DEFAULT_FACILITY_MODEL = "none"
DEFAULT_EMERGENCY_MODEL = "none"
DEFAULT_SETTLEMENT_MODEL = "none"
DEFAULT_PAD_CAPACITY = facilities.DEFAULT_PAD_CAPACITY

# (option key, server flag, label, default, minimum, maximum) for the built-in
# resource model settings.  Defaults come from the resource module so the
# launcher and the session server stay in sync.
RESOURCE_NUMERIC_FIELDS: tuple[tuple[str, str, str, float, float, float], ...] = (
    ("resource_payload_capacity_kg", "--resource-payload-capacity-kg",
     "载荷容量 (kg)", resources.DEFAULT_PAYLOAD_CAPACITY_KG, 0.0, 1_000_000_000.0),
    ("resource_battery_capacity_wh", "--resource-battery-capacity-wh",
     "电池容量 (Wh)", resources.DEFAULT_BATTERY_CAPACITY_WH, 0.0, 1_000_000_000.0),
    ("resource_energy_per_meter_wh", "--resource-energy-per-meter-wh",
     "空载能耗 (Wh/m)", resources.DEFAULT_ENERGY_PER_METER_WH, 0.0, 1_000_000_000.0),
    ("resource_payload_energy_factor", "--resource-payload-energy-factor",
     "载荷能耗系数 (1/kg)", resources.DEFAULT_PAYLOAD_ENERGY_FACTOR, 0.0, 1_000_000_000.0),
    ("resource_battery_reserve_fraction", "--resource-battery-reserve-fraction",
     "电量储备比例 (0–1)", resources.DEFAULT_BATTERY_RESERVE_FRACTION, 0.0, 1.0),
    ("resource_idle_recharge_wh_per_tick", "--resource-idle-recharge-wh-per-tick",
     "静止充电 (Wh/时步)", resources.DEFAULT_IDLE_RECHARGE_WH_PER_TICK, 0.0, 1_000_000_000.0),
)

# (option key, server flag, label, default, minimum, maximum) for the built-in
# order pricing settings.  Defaults come from the pricing module so the
# launcher and the session server stay in sync.  The settings are only sent
# when a non-default (non-manual) pricing model is selected.
PRICING_NUMERIC_FIELDS: tuple[tuple[str, str, str, float, float, float], ...] = (
    ("pricing_base_fare", "--pricing-base-fare",
     "基础价", pricing.DEFAULT_BASE_FARE, 0.0, float("inf")),
    ("pricing_per_meter", "--pricing-per-meter",
     "每米价格", pricing.DEFAULT_PER_METER, 0.0, float("inf")),
    ("pricing_weight_fee_per_kg", "--pricing-weight-fee-per-kg",
     "每千克重量附加费", pricing.DEFAULT_WEIGHT_FEE_PER_KG, 0.0, float("inf")),
    ("pricing_priority_surcharge", "--pricing-priority-surcharge",
     "每单位优先级附加比例", pricing.DEFAULT_PRIORITY_SURCHARGE, 0.0, float("inf")),
)

# (option key, server flag, label, default, minimum, maximum) for the optional
# continuous-engine settlement/cost model.  Defaults come from the settlement
# module so the launcher, server, engine and CLI stay in sync.  The rates are
# only validated and forwarded when a non-default settlement model is chosen.
SETTLEMENT_NUMERIC_FIELDS: tuple[tuple[str, str, str, float, float, float], ...] = (
    ("settlement_energy_per_meter", "--settlement-energy-per-meter",
     "能源成本 (每米)", settlement.DEFAULT_SETTLEMENT_RATES["energy_per_meter"],
     0.0, float("inf")),
    ("settlement_battery_depreciation_per_meter",
     "--settlement-battery-depreciation-per-meter",
     "电池折旧 (每米)",
     settlement.DEFAULT_SETTLEMENT_RATES["battery_depreciation_per_meter"],
     0.0, float("inf")),
    ("settlement_charging_fee_per_order", "--settlement-charging-fee-per-order",
     "充电费 (每完成单)",
     settlement.DEFAULT_SETTLEMENT_RATES["charging_fee_per_order"],
     0.0, float("inf")),
    ("settlement_maintenance_fee_per_order",
     "--settlement-maintenance-fee-per-order",
     "维护费 (每完成单)",
     settlement.DEFAULT_SETTLEMENT_RATES["maintenance_fee_per_order"],
     0.0, float("inf")),
    ("settlement_pad_fee_per_order", "--settlement-pad-fee-per-order",
     "起降位费 (每完成单)",
     settlement.DEFAULT_SETTLEMENT_RATES["pad_fee_per_order"],
     0.0, float("inf")),
    ("settlement_insurance_fee_per_order", "--settlement-insurance-fee-per-order",
     "保险费 (每完成单)",
     settlement.DEFAULT_SETTLEMENT_RATES["insurance_fee_per_order"],
     0.0, float("inf")),
    ("settlement_labor_fee_per_order", "--settlement-labor-fee-per-order",
     "人工/监控费 (每完成单)",
     settlement.DEFAULT_SETTLEMENT_RATES["labor_fee_per_order"],
     0.0, float("inf")),
    ("settlement_commission_rate", "--settlement-commission-rate",
     "平台佣金比例 (0–1)",
     settlement.DEFAULT_SETTLEMENT_RATES["commission_rate"], 0.0, 1.0),
)


def facility_model_names() -> list[str]:
    """Return facility/charging model names from the live registry."""
    return facilities.facility_model_names()


def emergency_model_names() -> list[str]:
    """Return emergency model names from the live registry."""
    return emergency.emergency_model_names()


def settlement_model_names() -> list[str]:
    """Return settlement model names from the live registry."""
    return list(settlement.SETTLEMENT_MODEL_NAMES)


class LaunchError(RuntimeError):
    """Raised when the session subprocess fails to become ready."""

    def __init__(self, message: str, log_path: str = "", stderr_tail: str = "") -> None:
        super().__init__(message)
        self.log_path = log_path
        self.stderr_tail = stderr_tail


@dataclass
class SessionHandle:
    port: int
    url: str
    log_path: str
    process: Any = None


# ---------------------------------------------------------------------------
# Pure helpers (easy to test, no I/O except scene discovery/validation)
# ---------------------------------------------------------------------------

def is_urban_scene_data(data: Any) -> bool:
    """Return True when *data* looks like an UrbanScene JSON object."""
    if not isinstance(data, dict):
        return False
    if not all(key in data for key in ("width", "height", "buildings")):
        return False
    if not isinstance(data.get("buildings"), list):
        return False
    for key in ("width", "height"):
        value = data[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return False
        if not math.isfinite(value) or value <= 0:
            return False
    return True


def _is_geojson(data: Any) -> bool:
    return (
        isinstance(data, dict)
        and data.get("type") in ("FeatureCollection", "Feature")
        and not is_cityjson_data(data)
    )


def _display_path(path: Path) -> str:
    path = path.resolve()
    try:
        return path.relative_to(ROOT).as_posix()
    except ValueError:
        return str(path)


def discover_scenes(directory: str | Path | None = None) -> list[str]:
    """List scene JSON files under ``scenarios/`` that look like UrbanScene data.

    Files are returned as project-relative POSIX paths (``scenarios/...``),
    with ``urban_demo.json`` first, then sorted by name.  Malformed JSON,
    provenance files and 2D scenarios are skipped.
    """
    base = Path(directory) if directory is not None else SCENARIOS_DIR
    if not base.is_absolute():
        base = (ROOT / base).resolve()
    try:
        entries = sorted(base.glob("*.json"))
    except OSError:
        return []
    scenes: list[str] = []
    for path in entries:
        try:
            data = json.loads(path.read_text(encoding="utf-8-sig"))
        except (OSError, ValueError):
            continue
        if is_urban_scene_data(data):
            scenes.append(_display_path(path))
    scenes.sort(key=lambda value: (Path(value).name != "urban_demo.json", value))
    return scenes


def resolve_scene(value: Any) -> str | None:
    """Validate a scene option and return the argv value, or None for default.

    ``""``, ``"default"`` and ``"默认"`` all mean "let run_session_server.py use
    its own default scene".  A custom path may be project-relative, relative to
    ``scenarios/``, or absolute, and must be an UrbanScene, GeoJSON or
    CityJSON-family object (including a 3DBAG OGC API FeatureCollection).
    """
    raw = "" if value is None else str(value).strip()
    if not raw or raw == "默认" or raw.lower() == "default":
        return None
    path = Path(raw)
    if not path.is_absolute():
        candidate = ROOT / path
        if not candidate.exists():
            candidate = SCENARIOS_DIR / path
        path = candidate
    try:
        path = path.resolve()
    except OSError as exc:  # pragma: no cover - unusual filesystem failures
        raise ValueError(f"无法解析场景路径：{raw}") from exc
    if not path.is_file():
        raise ValueError(f"场景文件不存在：{raw}")
    if path.suffix.lower() not in (".json", ".geojson", ".cityjson"):
        raise ValueError("场景文件必须是 .json、.geojson 或 .cityjson")
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        raise ValueError(f"场景文件不是有效的 JSON：{raw}") from exc
    if not (is_urban_scene_data(data) or _is_geojson(data) or is_cityjson_data(data)):
        raise ValueError("场景文件不是 UrbanScene、GeoJSON 或 CityJSON 数据")
    return _display_path(path)


def _scene_path(value: Any) -> Path | None:
    """Resolve a launcher scene option to a readable scene file."""
    scene = resolve_scene(value)
    if scene is None:
        candidate = SCENARIOS_DIR / "urban_demo.json"
        return candidate if candidate.is_file() else None
    path = Path(scene)
    return path if path.is_absolute() else ROOT / path


def _recommendation_values(mapping: Any) -> dict[str, Any]:
    """Extract launcher-relevant recommended options from a metadata mapping."""
    if not isinstance(mapping, dict):
        return {}
    result: dict[str, Any] = {}
    aliases = {
        "voxel_size": ("voxel_size", "voxel_size_m"),
        "max_altitude": ("max_altitude", "max_altitude_m"),
        "drones": ("drones", "drone_count"),
    }
    for target, keys in aliases.items():
        for key in keys:
            if key not in mapping:
                continue
            value = mapping[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                continue
            value = float(value)
            if not math.isfinite(value) or value <= 0:
                continue
            result[target] = int(value) if target == "drones" and value.is_integer() else value
            break
    return result


def scene_recommendations(scene: Any) -> dict[str, Any]:
    """Return recommended launcher values for a scene, when its metadata provides them.

    Recommendations are read from the scene JSON, an embedded provenance block,
    and sibling ``*_import.json`` / ``*_provenance.json`` files.  Missing or
    malformed metadata simply yields an empty mapping.
    """
    path = _scene_path(scene)
    if path is None or not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return {}
    if not isinstance(data, dict):
        return {}
    candidates: list[Any] = [
        data.get("recommended_options"),
        data.get("recommended_session"),
    ]
    provenance = data.get("provenance")
    if isinstance(provenance, dict):
        candidates.extend((provenance.get("recommended_options"),
                           provenance.get("recommended_session")))
    for sibling_suffix in ("_import.json", "_provenance.json"):
        sibling = path.with_name(path.stem + sibling_suffix)
        if not sibling.is_file():
            continue
        try:
            meta = json.loads(sibling.read_text(encoding="utf-8-sig"))
        except (OSError, ValueError):
            continue
        if isinstance(meta, dict):
            candidates.extend((meta.get("recommended_options"),
                               meta.get("recommended_session")))
    result: dict[str, Any] = {}
    for candidate in candidates:
        result.update(_recommendation_values(candidate))
    return result


def scene_dimensions(scene: Any) -> tuple[float, float] | None:
    """Return scene width/height in metres for volume validation when available."""
    path = _scene_path(scene)
    if path is None or not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return None
    try:
        if is_urban_scene_data(data):
            return float(data["width"]), float(data["height"])
        if is_cityjson_data(data):
            scene_dict, _ = cityjson_to_scene(data)
            return float(scene_dict["width"]), float(scene_dict["height"])
    except (KeyError, TypeError, ValueError):
        return None
    return None


def _integer_option(value: Any, label: str, default: int, minimum: int, maximum: int) -> int:
    if value is None or (isinstance(value, str) and not value.strip()):
        number = default
    elif isinstance(value, bool):
        raise ValueError(f"{label}必须是整数")
    elif isinstance(value, int):
        number = value
    elif isinstance(value, float):
        if not math.isfinite(value) or not value.is_integer():
            raise ValueError(f"{label}必须是整数")
        number = int(value)
    elif isinstance(value, str):
        try:
            number = int(value.strip())
        except ValueError as exc:
            raise ValueError(f"{label}必须是整数") from exc
    else:
        raise ValueError(f"{label}必须是整数")
    if not minimum <= number <= maximum:
        raise ValueError(f"{label}必须在 {minimum} 到 {maximum} 之间")
    return number


def _float_option(value: Any, label: str, default: float, minimum: float, maximum: float) -> float:
    if value is None or (isinstance(value, str) and not value.strip()):
        number = default
    elif isinstance(value, bool):
        raise ValueError(f"{label}必须是数字")
    elif isinstance(value, (int, float)):
        number = float(value)
    elif isinstance(value, str):
        try:
            number = float(value.strip())
        except ValueError as exc:
            raise ValueError(f"{label}必须是数字") from exc
    else:
        raise ValueError(f"{label}必须是数字")
    if not math.isfinite(number):
        raise ValueError(f"{label}必须是有限数字")
    if not minimum <= number <= maximum:
        raise ValueError(f"{label}必须在 {minimum:g} 到 {maximum:g} 之间")
    return number


def _choice_option(value: Any, label: str, default: str, names: list[str]) -> str:
    name = default if value is None or (isinstance(value, str) and not value.strip()) else str(value).strip()
    if name not in names:
        raise ValueError(f"未知的{label}：{name}")
    return name


def _resource_settings(options: Mapping[str, Any]) -> dict[str, float]:
    """Validate the six built-in resource settings from *options*."""
    settings: dict[str, float] = {}
    for key, _flag, label, default, minimum, maximum in RESOURCE_NUMERIC_FIELDS:
        settings[key] = _float_option(
            options.get(key), label, default, minimum, maximum
        )
    return settings


def _pricing_settings(options: Mapping[str, Any]) -> dict[str, float]:
    """Validate the four built-in order pricing settings from *options*."""
    settings: dict[str, float] = {}
    for key, _flag, label, default, minimum, maximum in PRICING_NUMERIC_FIELDS:
        settings[key] = _float_option(
            options.get(key), label, default, minimum, maximum
        )
    return settings


def _settlement_settings(options: Mapping[str, Any]) -> dict[str, float]:
    """Validate the eight settlement/cost rates from *options*."""
    settings: dict[str, float] = {}
    for key, _flag, label, default, minimum, maximum in SETTLEMENT_NUMERIC_FIELDS:
        settings[key] = _float_option(
            options.get(key), label, default, minimum, maximum
        )
    return settings


def resolve_drone_profiles_file(value: Any) -> str | None:
    """Validate an optional per-drone profile JSON file and return its argv value.

    Blank values mean "not provided".  Relative paths are resolved against the
    project root (the working directory of the session subprocess).  The file
    must be readable JSON containing a list of profile objects; deeper field
    validation and the drone-count check remain the session server's job.
    """
    raw = "" if value is None else str(value).strip()
    if not raw:
        return None
    path = Path(raw)
    if not path.is_absolute():
        path = ROOT / path
    try:
        path = path.resolve()
    except OSError as exc:  # pragma: no cover - unusual filesystem failures
        raise ValueError(f"无法解析无人机配置文件路径：{raw}") from exc
    if not path.is_file():
        raise ValueError(f"无人机配置文件不存在：{raw}")
    try:
        text = path.read_text(encoding="utf-8-sig")
    except OSError as exc:
        raise ValueError(f"无法读取无人机配置文件：{raw}") from exc
    try:
        data = json.loads(text)
    except ValueError as exc:
        raise ValueError(f"无人机配置文件不是有效的 JSON：{raw}") from exc
    if not isinstance(data, list):
        raise ValueError("无人机配置文件必须是 JSON 列表，每个元素是一架无人机的 profile 对象")
    for index, row in enumerate(data):
        if not isinstance(row, dict):
            raise ValueError(f"无人机配置文件的第 {index} 项必须是 JSON 对象")
    return _display_path(path)


def _continuous_settings(options: Mapping[str, Any]) -> dict[str, Any]:
    """Validate the continuous-engine settings from *options*."""
    tick_seconds = _float_option(
        options.get("tick_seconds"), "连续时步 (秒)", DEFAULT_TICK_SECONDS,
        0.001, 1_000_000.0,
    )
    max_speed = _float_option(
        options.get("max_speed_m_s"), "最大速度 (m/s)", DEFAULT_MAX_SPEED_M_S,
        0.001, 1_000_000.0,
    )
    planner_sample_count = _integer_option(
        options.get("planner_sample_count"), "规划采样数",
        DEFAULT_PLANNER_SAMPLE_COUNT, 0, 1_000_000,
    )
    planner_seed = _integer_option(
        options.get("planner_seed"), "规划随机种子",
        DEFAULT_PLANNER_SEED, -(2 ** 31), 2 ** 31 - 1,
    )
    dynamics_max_speed = _float_option(
        options.get("dynamics_max_speed_m_s"), "动力学最大速度 (m/s)",
        DEFAULT_DYNAMICS_MAX_SPEED_M_S, 0.001, 1_000_000.0,
    )
    dynamics_max_acceleration = _float_option(
        options.get("dynamics_max_acceleration_m_s2"), "动力学最大加速度 (m/s²)",
        DEFAULT_DYNAMICS_MAX_ACCELERATION_M_S2, 0.001, 1_000_000.0,
    )
    raw_horizon = options.get("planning_horizon")
    if raw_horizon is None or (isinstance(raw_horizon, str) and not raw_horizon.strip()):
        planning_horizon = None
    else:
        planning_horizon = _integer_option(
            raw_horizon, "规划时域", 1, 1, 1_000_000,
        )
    return {
        "tick_seconds": tick_seconds,
        "max_speed_m_s": max_speed,
        "planner_sample_count": planner_sample_count,
        "planner_seed": planner_seed,
        "planning_horizon": planning_horizon,
        "dynamics_max_speed_m_s": dynamics_max_speed,
        "dynamics_max_acceleration_m_s2": dynamics_max_acceleration,
    }


def _resolve_map_mode(options: Mapping[str, Any], mode: str, *,
                      has_legacy_voxel_options: bool) -> str:
    """Resolve the map mode from *options*, validating 2D/mode combinations.

    ``continuous`` is the default for 3D.  Programmatic callers from before the
    continuous default that omit ``map_mode`` but explicitly request a
    non-default voxel size or fleet planner keep the legacy voxel behavior; the
    web form always sends ``map_mode`` explicitly, so no user-facing form
    depends on that fallback.
    """
    raw = options.get("map_mode")
    explicit = "" if raw is None else str(raw).strip().lower()
    if explicit:
        if explicit not in (DEFAULT_MAP_MODE, LEGACY_MAP_MODE):
            raise ValueError("地图模式必须是 continuous（连续地图）或 voxel（旧版体素）")
        if mode == "2d" and explicit == DEFAULT_MAP_MODE:
            raise ValueError(
                "2D 模式仅支持体素地图（map-mode voxel）；连续地图仅支持 3D 模式"
            )
        return explicit
    if mode == "2d":
        return LEGACY_MAP_MODE
    if has_legacy_voxel_options:
        return LEGACY_MAP_MODE
    return DEFAULT_MAP_MODE


def _format_number(value: int | float) -> str:
    number = float(value)
    if number.is_integer() and abs(number) < 1e16:
        return str(int(number))
    return repr(number)


def _session_port(options: Mapping[str, Any]) -> int:
    if "port" in options:
        raw = options.get("port")
    else:
        raw = options.get("session_port")
    return _integer_option(raw, "会话端口", DEFAULT_SESSION_PORT, 1, 65535)


def _selected_modules(options: Mapping[str, Any]) -> list[str]:
    modules = options.get("modules") or []
    if isinstance(modules, str):
        modules = [modules]
    return [str(module).strip() for module in modules if str(module).strip()]


def build_command(options: Mapping[str, Any]) -> list[str]:
    """Map launcher options to a ``run_session_server.py`` argv (no shell)."""
    mode = str(options.get("mode") or "3d").strip().lower()
    if mode not in ("3d", "2d"):
        raise ValueError("运行模式必须是 3d 或 2d")

    port = _session_port(options)
    drones = _integer_option(options.get("drones"), "无人机数量", 5, 1, 64)
    hz = _float_option(options.get("hz"), "仿真频率 (Hz)", 2.0, 0.01, 120.0)
    voxel_size = _float_option(options.get("voxel_size"), "体素尺寸", 1.0, 0.25, 100.0)
    max_altitude = _float_option(options.get("max_altitude"), "最大高度", 20.0, 0.25, 200.0)
    queue_min = 1 if mode == "3d" else 0
    queue_limit = _integer_option(options.get("queue_limit"), "队列上限", 32, queue_min, 1_000_000)
    max_wait = _integer_option(options.get("max_wait"), "最大等待", 120, 0, 1_000_000)

    solver = _choice_option(options.get("solver"), "求解器", "python", policies.assignment_policy_names())
    fleet_planner = _choice_option(
        options.get("fleet_planner"), "机队规划器", "space_time_astar", policies.fleet_planner_names()
    )
    admission_policy = _choice_option(
        options.get("admission_policy"), "准入策略", "hysteresis", policies.admission_policy_names()
    )
    trajectory_choice = _choice_option(
        options.get("trajectory"), "轨迹平滑器", DEFAULT_TRAJECTORY,
        trajectory.trajectory_smoother_names(),
    )
    dynamics_choice = _choice_option(
        options.get("dynamics"), "动力学模型", DEFAULT_DYNAMICS,
        dynamics.dynamics_model_names(),
    )
    collision_choice = _choice_option(
        options.get("collision_model"), "碰撞模型", DEFAULT_COLLISION,
        collision.collision_model_names(),
    )
    resource_choice = _choice_option(
        options.get("resource_model"), "资源模型", DEFAULT_RESOURCE,
        resources.resource_model_names(),
    )
    resource_settings = (
        _resource_settings(options) if resource_choice != DEFAULT_RESOURCE else None
    )
    pricing_choice = _choice_option(
        options.get("pricing_model"), "定价模型", DEFAULT_PRICING,
        pricing.pricing_model_names(),
    )
    pricing_settings = (
        _pricing_settings(options) if pricing_choice != DEFAULT_PRICING else None
    )
    facility_choice = _choice_option(
        options.get("facility_model"), "设施/充电模型", DEFAULT_FACILITY_MODEL,
        facility_model_names(),
    )
    pad_capacity = _integer_option(
        options.get("pad_capacity"), "起降位默认容量", DEFAULT_PAD_CAPACITY,
        1, 1_000_000,
    )
    emergency_choice = _choice_option(
        options.get("emergency_model"), "应急模型", DEFAULT_EMERGENCY_MODEL,
        emergency_model_names(),
    )
    settlement_choice = _choice_option(
        options.get("settlement_model"), "结算模型", DEFAULT_SETTLEMENT_MODEL,
        settlement_model_names(),
    )
    settlement_settings = (
        _settlement_settings(options)
        if settlement_choice != DEFAULT_SETTLEMENT_MODEL else None
    )
    raw_profiles_file = str(options.get("drone_profiles_file") or "").strip()

    # Backward compatibility for programmatic callers from before continuous
    # became the default: an explicit non-default voxel size or fleet planner
    # without ``map_mode`` still selects the legacy voxel engine.
    has_legacy_voxel_options = (
        voxel_size != 1.0
        or fleet_planner != "space_time_astar"
    )
    map_mode = _resolve_map_mode(
        options, mode, has_legacy_voxel_options=has_legacy_voxel_options
    )
    continuous_settings: dict[str, Any] | None = None
    drone_profiles_file: str | None = None
    if map_mode == "continuous":
        if fleet_planner != "space_time_astar":
            raise ValueError(
                "连续地图模式不支持机队规划器切换；请使用 space_time_astar "
                "或改用 voxel 地图模式"
            )
        if admission_policy != "hysteresis":
            raise ValueError(
                "连续地图模式不支持准入策略切换；请使用 hysteresis "
                "或改用 voxel 地图模式"
            )
        if collision_choice not in (DEFAULT_COLLISION, "continuous"):
            raise ValueError(
                "连续地图模式仅支持 voxel 或 continuous 碰撞模型"
            )
        if emergency_choice == "basic":
            if resource_choice == DEFAULT_RESOURCE:
                raise ValueError(
                    "emergency_model basic 需要启用 resource_model（不能为 none）"
                )
            if facility_choice != "basic":
                raise ValueError(
                    "emergency_model basic 需要 facility_model basic（启用设施/充电）"
                )
        if raw_profiles_file and resource_choice == DEFAULT_RESOURCE:
            raise ValueError(
                "drone_profiles_file 需要启用 resource_model（不能为 none）"
            )
        if raw_profiles_file:
            drone_profiles_file = resolve_drone_profiles_file(raw_profiles_file)
        continuous_settings = _continuous_settings(options)
    else:
        selected_continuous_only = [
            name for name, selected in (
                ("facility_model", facility_choice != DEFAULT_FACILITY_MODEL),
                ("pad_capacity", pad_capacity != DEFAULT_PAD_CAPACITY),
                ("emergency_model", emergency_choice != DEFAULT_EMERGENCY_MODEL),
                ("settlement_model",
                 settlement_choice != DEFAULT_SETTLEMENT_MODEL),
                ("drone_profiles_file", bool(raw_profiles_file)),
            ) if selected
        ]
        if selected_continuous_only:
            raise ValueError(
                "运营与结算选项（" + "、".join(selected_continuous_only)
                + "）仅支持连续地图模式（3D + continuous）；voxel/2D 模式不支持"
            )

    command = [
        sys.executable,
        str(SERVER_SCRIPT),
        "--mode", mode,
        "--map-mode", map_mode,
    ]
    scene = resolve_scene(options.get("scene"))
    if mode == "3d" and map_mode == "voxel":
        dimensions = scene_dimensions(options.get("scene"))
        if dimensions is not None:
            width, height = dimensions
            nx = math.ceil(width / voxel_size)
            ny = math.ceil(height / voxel_size)
            nz = math.ceil(max_altitude / voxel_size)
            volume = nx * ny * nz
            if volume > 200_000:
                recommendation = scene_recommendations(options.get("scene"))
                hint = ""
                if recommendation.get("voxel_size") or recommendation.get("max_altitude"):
                    parts = []
                    if recommendation.get("voxel_size"):
                        parts.append(f"体素尺寸 {recommendation['voxel_size']:g} m")
                    if recommendation.get("max_altitude"):
                        parts.append(f"最大高度 {recommendation['max_altitude']:g} m")
                    hint = "；该场景推荐：" + "、".join(parts)
                raise ValueError(
                    f"当前场景需要 {nx}×{ny}×{nz} = {volume} 个体素，超过 200000 上限；"
                    f"请增大体素尺寸或降低最大高度{hint}"
                )
    if scene is not None:
        command += ["--scene", scene]
    command += [
        "--port", str(port),
        "--drones", str(drones),
        "--hz", _format_number(hz),
        "--max-altitude", _format_number(max_altitude),
        "--queue-limit", str(queue_limit),
        "--max-wait", str(max_wait),
        "--solver", solver,
        "--fleet-planner", fleet_planner,
        "--admission-policy", admission_policy,
    ]
    if map_mode == "voxel":
        command += ["--voxel-size", _format_number(voxel_size)]
        if trajectory_choice != DEFAULT_TRAJECTORY:
            command += ["--trajectory", trajectory_choice]
        if dynamics_choice != DEFAULT_DYNAMICS:
            command += ["--dynamics", dynamics_choice]
    else:
        assert continuous_settings is not None
        if trajectory_choice != DEFAULT_TRAJECTORY:
            command += ["--trajectory", trajectory_choice]
        if dynamics_choice != DEFAULT_DYNAMICS:
            command += ["--dynamics", dynamics_choice]
        if continuous_settings["tick_seconds"] != DEFAULT_TICK_SECONDS:
            command += ["--tick-seconds", _format_number(continuous_settings["tick_seconds"])]
        if continuous_settings["max_speed_m_s"] != DEFAULT_MAX_SPEED_M_S:
            command += ["--max-speed", _format_number(continuous_settings["max_speed_m_s"])]
        if continuous_settings["dynamics_max_speed_m_s"] != DEFAULT_DYNAMICS_MAX_SPEED_M_S:
            command += [
                "--dynamics-max-speed",
                _format_number(continuous_settings["dynamics_max_speed_m_s"]),
            ]
        if (continuous_settings["dynamics_max_acceleration_m_s2"]
                != DEFAULT_DYNAMICS_MAX_ACCELERATION_M_S2):
            command += [
                "--dynamics-max-acceleration",
                _format_number(continuous_settings["dynamics_max_acceleration_m_s2"]),
            ]
        if continuous_settings["planner_sample_count"] != DEFAULT_PLANNER_SAMPLE_COUNT:
            command += [
                "--planner-sample-count",
                str(continuous_settings["planner_sample_count"]),
            ]
        if continuous_settings["planner_seed"] != DEFAULT_PLANNER_SEED:
            command += ["--planner-seed", str(continuous_settings["planner_seed"])]
        if continuous_settings["planning_horizon"] is not None:
            command += [
                "--planning-horizon", str(continuous_settings["planning_horizon"]),
            ]
    if collision_choice != DEFAULT_COLLISION:
        command += ["--collision-model", collision_choice]
    if resource_choice != DEFAULT_RESOURCE:
        command += ["--resource-model", resource_choice]
        assert resource_settings is not None
        for key, flag, _label, _default, _minimum, _maximum in RESOURCE_NUMERIC_FIELDS:
            command += [flag, _format_number(resource_settings[key])]
    if pricing_choice != DEFAULT_PRICING:
        command += ["--pricing-model", pricing_choice]
        assert pricing_settings is not None
        for key, flag, _label, _default, _minimum, _maximum in PRICING_NUMERIC_FIELDS:
            command += [flag, _format_number(pricing_settings[key])]
    if facility_choice != DEFAULT_FACILITY_MODEL:
        command += ["--facility-model", facility_choice]
    if pad_capacity != DEFAULT_PAD_CAPACITY:
        command += ["--pad-capacity", str(pad_capacity)]
    if emergency_choice != DEFAULT_EMERGENCY_MODEL:
        command += ["--emergency-model", emergency_choice]
    if settlement_choice != DEFAULT_SETTLEMENT_MODEL:
        command += ["--settlement-model", settlement_choice]
        assert settlement_settings is not None
        for key, flag, _label, _default, _minimum, _maximum in SETTLEMENT_NUMERIC_FIELDS:
            command += [flag, _format_number(settlement_settings[key])]
    if drone_profiles_file is not None:
        command += ["--drone-profiles-file", drone_profiles_file]
    for module_name in PLUGIN_MODULES:
        command += ["--plugin-module", module_name]

    modules = {spec.get("id"): spec for spec in launcher_module_specs()}
    for module_id in _selected_modules(options):
        spec = modules.get(module_id)
        if spec is None:
            raise ValueError(f"未知的可选模块：{module_id}")
        flag = spec.get("flag") if spec.get("available") else None
        if not flag:
            raise ValueError(f"可选模块尚未实现，服务端不支持：{module_id}")
        command.append(str(flag))
        argument = spec.get("arg")
        if argument not in (None, ""):
            command.append(str(argument))
    return command


# ---------------------------------------------------------------------------
# Subprocess management
# ---------------------------------------------------------------------------

_sessions_lock = threading.Lock()
_sessions: dict[int, SessionHandle] = {}


def session_log_path(port: int) -> Path:
    """Return the log file for a session port (default port keeps the short name)."""
    directory = ROOT / "outputs"
    directory.mkdir(parents=True, exist_ok=True)
    name = "launcher_session.log" if port == DEFAULT_SESSION_PORT else f"launcher_session_{port}.log"
    return directory / name


def _read_log_tail(path: str | Path, max_lines: int = 40, max_chars: int = 8000) -> str:
    try:
        text = Path(path).read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""
    tail = "\n".join(text.splitlines()[-max_lines:])
    return tail[-max_chars:]


def port_in_use(port: int, host: str = "127.0.0.1") -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(0.2)
        return sock.connect_ex((host, port)) == 0


def wait_for_session(port: int, process: Any, *, timeout: float = READY_TIMEOUT_S,
                     interval: float = 0.25) -> bool:
    """Poll ``/api/state`` until it answers 200, the process exits, or timeout."""
    deadline = time.monotonic() + max(0.0, timeout)
    url = f"http://127.0.0.1:{port}/api/state"
    while True:
        if process is not None and process.poll() is not None:
            return False
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False
        try:
            with urllib.request.urlopen(url, timeout=min(1.0, max(0.05, remaining))) as response:
                if getattr(response, "status", 200) == 200:
                    return True
        except (urllib.error.URLError, OSError, ValueError, http.client.HTTPException):
            pass
        time.sleep(min(interval, max(0.0, deadline - time.monotonic())))


def stop_process(process: Any, *, timeout: float = 5.0) -> None:
    if process is None or process.poll() is not None:
        return
    try:
        process.terminate()
        process.wait(timeout=timeout)
        return
    except (OSError, subprocess.TimeoutExpired):
        pass
    try:
        process.kill()
        process.wait(timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        pass


def start_session(options: Mapping[str, Any], *, timeout: float = READY_TIMEOUT_S) -> SessionHandle:
    """Spawn run_session_server.py, wait for readiness, and track the session.

    Raises :class:`LaunchError` with the log path and output tail on failure.
    """
    command = build_command(options)
    port = _session_port(options)
    log_path = session_log_path(port)
    if port_in_use(port):
        raise LaunchError(
            f"端口 {port} 已被占用，请更换会话端口或先停止已有会话。", str(log_path), ""
        )
    try:
        log_file = open(log_path, "wb")
    except OSError as exc:
        raise LaunchError(f"无法写入会话日志文件：{exc}", str(log_path), "") from exc
    try:
        header = (
            f"# launcher {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
            f"# {subprocess.list2cmdline(command)}\n"
        )
        log_file.write(header.encode("utf-8"))
        log_file.flush()
        process = subprocess.Popen(
            command,
            cwd=str(ROOT),
            stdin=subprocess.DEVNULL,
            stdout=log_file,
            stderr=subprocess.STDOUT,
            shell=False,
        )
    except OSError as exc:
        log_file.close()
        raise LaunchError(
            f"无法启动会话服务器进程：{exc}", str(log_path), _read_log_tail(log_path)
        ) from exc
    else:
        log_file.close()

    try:
        ready = wait_for_session(port, process, timeout=timeout)
    except Exception as exc:  # pragma: no cover - defensive around polling
        stop_process(process)
        raise LaunchError(
            f"等待会话就绪时出错：{exc}", str(log_path), _read_log_tail(log_path)
        ) from exc
    if not ready:
        exit_code = process.poll()
        tail = _read_log_tail(log_path)
        stop_process(process)
        if exit_code is not None:
            reason = f"会话服务器在就绪前退出（退出码 {exit_code}）"
        else:
            reason = f"等待 {timeout:g} 秒后 /api/state 仍未就绪"
        raise LaunchError(f"会话服务器启动失败：{reason}。", str(log_path), tail)

    handle = SessionHandle(
        port=port,
        url=f"http://127.0.0.1:{port}/",
        log_path=str(log_path),
        process=process,
    )
    with _sessions_lock:
        _sessions[port] = handle
    return handle


def list_sessions() -> list[SessionHandle]:
    with _sessions_lock:
        handles = list(_sessions.values())
    alive: list[SessionHandle] = []
    for handle in handles:
        if handle.process is not None and handle.process.poll() is not None:
            with _sessions_lock:
                if _sessions.get(handle.port) is handle:
                    _sessions.pop(handle.port, None)
        else:
            alive.append(handle)
    return sorted(alive, key=lambda handle: handle.port)


def stop_session(port: int, *, timeout: float = 5.0) -> bool:
    with _sessions_lock:
        handle = _sessions.pop(port, None)
    if handle is None:
        return False
    if handle.process is not None:
        stop_process(handle.process, timeout=timeout)
    return True


# ---------------------------------------------------------------------------
# HTML rendering (all embedded, no CDN/npm)
# ---------------------------------------------------------------------------

_CSS = """
:root{color-scheme:light;--bg:#f4f6fb;--card:#fff;--ink:#1f2937;--muted:#6b7280;--line:#dbe3ef;--accent:#2563eb;--accent-dark:#1d4ed8;--soft:#eff6ff;--warn:#fef3c7;--warn-ink:#92400e}
*{box-sizing:border-box}
body{margin:0;padding:28px 16px 48px;background:var(--bg);color:var(--ink);font:15px/1.55 "Segoe UI","Microsoft YaHei",system-ui,sans-serif}
.card{max-width:920px;margin:0 auto;background:var(--card);border:1px solid var(--line);border-radius:14px;padding:26px 30px;box-shadow:0 12px 34px rgba(31,41,55,.08)}
h1{margin:0 0 6px;font-size:26px}h2{font-size:18px;margin:18px 0 8px}
.muted{color:var(--muted)}
.hint{display:block;color:var(--muted);font-size:12.5px;margin-top:3px;font-weight:400}
fieldset{border:1px solid var(--line);border-radius:10px;padding:14px 16px 16px;margin:18px 0}
legend{font-weight:600;padding:0 6px}
.row{display:grid;grid-template-columns:150px minmax(0,1fr);gap:8px 12px;align-items:center;margin:10px 0}
.row .hint{grid-column:2}
label{font-weight:500}
select,input[type=text],input[type=number]{width:100%;padding:9px 10px;border:1px solid #c7d2e3;border-radius:8px;background:#fff;color:var(--ink);font:inherit}
select:focus,input:focus{outline:2px solid #bfdbfe;border-color:var(--accent)}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:12px 16px}
.field{display:flex;flex-direction:column;gap:4px;font-weight:500}
.field .hint{margin-top:0}
.module{display:block;padding:10px 12px;border:1px solid var(--line);border-radius:8px;margin:8px 0;background:#fafcff}
.module.disabled{background:#f8fafc;color:#64748b}
.module input{margin-right:6px}
.badge{display:inline-block;margin-left:6px;padding:1px 8px;border-radius:999px;background:var(--warn);color:var(--warn-ink);font-size:12px;font-weight:600}
button{font:inherit;cursor:pointer}
button.primary{background:var(--accent);color:#fff;border:0;padding:12px 22px;border-radius:9px;font-weight:600}
button.primary:hover{background:var(--accent-dark)}
button.stop{padding:3px 10px;border:1px solid #fca5a5;background:#fff;color:#b91c1c;border-radius:6px;font-size:12.5px}
.stop-form{display:inline}
.running{background:var(--soft);border:1px solid #bfdbfe;border-radius:10px;padding:12px 14px;margin:16px 0}
.running ul{margin:6px 0 0;padding-left:18px}
.running li{margin:6px 0}
.error{background:#fff1f2;border-color:#fecdd3}
pre{background:#0f172a;color:#e2e8f0;padding:12px 14px;border-radius:8px;overflow:auto;white-space:pre-wrap;word-break:break-word;max-height:360px;font-size:12.5px}
a{color:var(--accent)}
code{background:#f1f5f9;padding:1px 5px;border-radius:4px}
@media(max-width:620px){.row{grid-template-columns:1fr}.row .hint{grid-column:1}.card{padding:18px}}
"""


def _option_tags(names: list[str], selected: str,
                 labels: Mapping[str, str] | None = None) -> str:
    labels = labels or {}
    return "".join(
        f'<option value="{html.escape(name, quote=True)}"'
        f'{" selected" if name == selected else ""}>'
        f'{html.escape(labels.get(name, name))}</option>'
        for name in names
    )


def _default_choice(names: list[str], preferred: str) -> str:
    if preferred in names:
        return preferred
    return names[0] if names else ""


def _number_input(name: str, label: str, value: int | float | str, minimum: float,
                  maximum: float, step: str, hint: str = "", *,
                  required: bool = True, placeholder: str = "") -> str:
    hint_html = f'<span class="hint">{html.escape(hint)}</span>' if hint else ""
    max_attribute = f' max="{maximum:g}"' if math.isfinite(maximum) else ""
    required_attribute = " required" if required else ""
    placeholder_attribute = (
        f' placeholder="{html.escape(placeholder, quote=True)}"' if placeholder else ""
    )
    return (
        f'<label class="field" for="{name}"><span>{html.escape(label)}</span>'
        f'<input id="{name}" name="{name}" type="number" value="{value}" '
        f'min="{minimum:g}"{max_attribute} step="{step}"{placeholder_attribute}'
        f'{required_attribute}>{hint_html}</label>'
    )


def _render_modules() -> str:
    parts: list[str] = []
    for spec in launcher_module_specs():
        identifier = str(spec.get("id", ""))
        available = bool(spec.get("available")) and bool(spec.get("flag"))
        label = html.escape(str(spec.get("label") or identifier))
        description = html.escape(str(spec.get("description") or ""))
        disabled = "" if available else " disabled"
        css = "module" if available else "module disabled"
        note = "" if available else '<span class="badge">未实现</span>'
        parts.append(
            f'<label class="{css}"><input type="checkbox" name="modules" '
            f'value="{html.escape(identifier, quote=True)}"{disabled}> '
            f"<strong>{label}</strong>{note}"
            f'<span class="hint">{description}</span></label>'
        )
    return "".join(parts) or '<p class="hint">暂无已注册的扩展模块。</p>'


def _render_running() -> str:
    handles = list_sessions()
    if not handles:
        return ""
    items = "".join(
        f'<li><a href="{html.escape(handle.url, quote=True)}">{html.escape(handle.url)}</a> '
        f'<form class="stop-form" method="post" action="/stop">'
        f'<input type="hidden" name="port" value="{handle.port}">'
        f'<button type="submit" class="stop">停止</button></form></li>'
        for handle in handles
    )
    return f'<div class="running"><strong>运行中的会话</strong><ul>{items}</ul></div>'


def _page_shell(title: str, body: str) -> str:
    return (
        "<!doctype html>\n<html lang=\"zh-CN\">\n<head>\n<meta charset=\"utf-8\">\n"
        "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"
        f"<title>{html.escape(title)}</title>\n<style>{_CSS}</style>\n</head>\n<body>\n"
        f"{body}\n</body>\n</html>\n"
    )


def render_page() -> str:
    scenes = discover_scenes()
    def scene_option(scene: str) -> str:
        recommendation = scene_recommendations(scene)
        attributes: list[str] = []
        if recommendation.get("voxel_size"):
            attributes.append(
                f' data-voxel-size="{html.escape(_format_number(recommendation["voxel_size"]), quote=True)}"'
            )
        if recommendation.get("max_altitude"):
            attributes.append(
                f' data-max-altitude="{html.escape(_format_number(recommendation["max_altitude"]), quote=True)}"'
            )
        if recommendation.get("drones"):
            attributes.append(
                f' data-drones="{html.escape(_format_number(recommendation["drones"]), quote=True)}"'
            )
        label = scene
        notes = []
        if recommendation.get("voxel_size"):
            notes.append(f"体素 {recommendation['voxel_size']:g} m")
        if recommendation.get("max_altitude"):
            notes.append(f"高度 {recommendation['max_altitude']:g} m")
        if notes:
            label += "（推荐 " + " / ".join(notes) + "）"
        return (
            f'<option value="{html.escape(scene, quote=True)}"{"".join(attributes)}>'
            f'{html.escape(label)}</option>'
        )

    scene_options = '<option value="">默认（scenarios/urban_demo.json）</option>' + "".join(
        scene_option(scene) for scene in scenes
    )
    solvers = policies.assignment_policy_names()
    planners = policies.fleet_planner_names()
    admissions = policies.admission_policy_names()
    smoothers = trajectory.trajectory_smoother_names()
    dynamics_models = dynamics.dynamics_model_names()
    collision_models = collision.collision_model_names()
    resource_models = resources.resource_model_names()
    pricing_models = pricing.pricing_model_names()
    solver_options = _option_tags(solvers, _default_choice(solvers, "python"))
    planner_options = _option_tags(planners, _default_choice(planners, "space_time_astar"))
    admission_options = _option_tags(admissions, _default_choice(admissions, "hysteresis"))
    trajectory_options = _option_tags(
        smoothers, _default_choice(smoothers, DEFAULT_TRAJECTORY),
        {DEFAULT_TRAJECTORY: f"{DEFAULT_TRAJECTORY}（不启用）"},
    )
    dynamics_options = _option_tags(
        dynamics_models, _default_choice(dynamics_models, DEFAULT_DYNAMICS),
        {DEFAULT_DYNAMICS: f"{DEFAULT_DYNAMICS}（不启用）"},
    )
    collision_options = _option_tags(
        collision_models, _default_choice(collision_models, DEFAULT_COLLISION),
        {
            DEFAULT_COLLISION: f"{DEFAULT_COLLISION}（不启用 / 体素）",
            "continuous": "continuous（连续 AABB）",
        },
    )
    resource_options = _option_tags(
        resource_models, _default_choice(resource_models, DEFAULT_RESOURCE),
        {DEFAULT_RESOURCE: f"{DEFAULT_RESOURCE}（不启用）"},
    )
    pricing_options = _option_tags(
        pricing_models, _default_choice(pricing_models, DEFAULT_PRICING),
        {DEFAULT_PRICING: f"{DEFAULT_PRICING}（不启用/手动）"},
    )
    facility_models = facility_model_names()
    emergency_models = emergency_model_names()
    settlement_models = settlement_model_names()
    facility_options = _option_tags(
        facility_models, _default_choice(facility_models, DEFAULT_FACILITY_MODEL),
        {
            DEFAULT_FACILITY_MODEL: f"{DEFAULT_FACILITY_MODEL}（不启用设施/充电）",
            "basic": "basic（启用设施/充电）",
        },
    )
    emergency_options = _option_tags(
        emergency_models, _default_choice(emergency_models, DEFAULT_EMERGENCY_MODEL),
        {
            DEFAULT_EMERGENCY_MODEL: f"{DEFAULT_EMERGENCY_MODEL}（不启用）",
            "basic": "basic（低电量应急返航/备降）",
        },
    )
    settlement_options = _option_tags(
        settlement_models, _default_choice(settlement_models, DEFAULT_SETTLEMENT_MODEL),
        {
            DEFAULT_SETTLEMENT_MODEL: f"{DEFAULT_SETTLEMENT_MODEL}（不启用）",
            "basic": "basic（按单成本结算）",
        },
    )

    numeric = "".join([
        _number_input("port", "会话端口", DEFAULT_NUMBERS["port"], 1, 65535, "1", "会话服务器监听端口"),
        _number_input("drones", "无人机数量", DEFAULT_NUMBERS["drones"], 1, 64, "1", "1–64"),
        _number_input("hz", "仿真频率 (Hz)", 2, 0.01, 120, "any", "墙钟每秒推进的时步数"),
        _number_input("voxel_size", "体素尺寸 (m)", DEFAULT_NUMBERS["voxel_size"], 0.25, 100, "any", "0.25–100；连续地图模式不使用体素尺寸，此输入在连续模式下禁用"),
        _number_input("max_altitude", "最大高度 (m)", DEFAULT_NUMBERS["max_altitude"], 0.25, 200, "any", "0.25–200"),
        _number_input("queue_limit", "队列上限", DEFAULT_NUMBERS["queue_limit"], 0, 1_000_000, "1", "3D 模式必须 ≥ 1"),
        _number_input("max_wait", "最大等待", DEFAULT_NUMBERS["max_wait"], 0, 1_000_000, "1", "订单最长等待时步数"),
    ])
    resource_numeric = "".join(
        _number_input(
            key,
            label,
            int(default) if float(default).is_integer() else default,
            minimum,
            maximum,
            "any",
        )
        for key, _flag, label, default, minimum, maximum in RESOURCE_NUMERIC_FIELDS
    )
    pricing_numeric = "".join(
        _number_input(
            key,
            label,
            int(default) if float(default).is_integer() else default,
            minimum,
            maximum,
            "any",
            "仅在选择非 manual 定价模型时生效",
        )
        for key, _flag, label, default, minimum, maximum in PRICING_NUMERIC_FIELDS
    )
    settlement_numeric = "".join(
        _number_input(
            key,
            label,
            int(default) if float(default).is_integer() else default,
            minimum,
            maximum,
            "any",
            f"对应 {_flag}；仅在选择非 none 结算模型时校验并传入",
        )
        for key, _flag, label, default, minimum, maximum in SETTLEMENT_NUMERIC_FIELDS
    )
    continuous_numeric = "".join([
        _number_input(
            "tick_seconds", "连续时步 (s)", DEFAULT_TICK_SECONDS, 0.001, 1_000_000,
            "any", "每个时步代表的秒数；默认 1.0",
        ),
        _number_input(
            "max_speed_m_s", "最大速度 (m/s)", DEFAULT_MAX_SPEED_M_S, 0.001, 1_000_000,
            "any", "连续引擎最大飞行速度；默认 2.0",
        ),
        _number_input(
            "dynamics_max_speed_m_s", "动力学最大速度 (m/s)", DEFAULT_DYNAMICS_MAX_SPEED_M_S,
            0.001, 1_000_000, "any", "仅在选择非 none 动力学模型时生效；默认 2.0",
        ),
        _number_input(
            "dynamics_max_acceleration_m_s2", "动力学最大加速度 (m/s²)",
            DEFAULT_DYNAMICS_MAX_ACCELERATION_M_S2, 0.001, 1_000_000, "any",
            "仅在选择非 none 动力学模型时生效；默认 4.0",
        ),
        _number_input(
            "planner_sample_count", "规划采样数", DEFAULT_PLANNER_SAMPLE_COUNT,
            0, 1_000_000, "1", "连续路径规划自由空间采样数；默认 384",
        ),
        _number_input(
            "planner_seed", "规划随机种子", DEFAULT_PLANNER_SEED,
            -(2 ** 31), 2 ** 31 - 1, "1", "连续规划确定性种子；默认 0",
        ),
        _number_input(
            "planning_horizon", "规划时域 (ticks，可选)", "", 1, 1_000_000, "1",
            "留空使用默认规划时域；仅连续模式生效", required=False,
            placeholder="留空使用默认",
        ),
    ])
    map_mode_options = (
        f'<option value="{DEFAULT_MAP_MODE}" selected>'
        f'{DEFAULT_MAP_MODE}（默认，连续地图）</option>'
        f'<option value="{LEGACY_MAP_MODE}">'
        f'{LEGACY_MAP_MODE}（旧版 3D 体素兼容）</option>'
    )

    body = (
        '<main class="card">'
        "<h1>无人机仿真启动器</h1>"
        '<p class="muted">选择模式、场景与策略后一键启动 <code>run_session_server.py</code>。'
        "启动器只负责组织参数与等待会话就绪，不改变仿真算法与默认配置。</p>"
        f"{_render_running()}"
        '<form method="post" action="/launch" autocomplete="off">'
        "<fieldset><legend>基础</legend>"
        '<div class="row"><label for="mode">运行模式</label>'
        '<select id="mode" name="mode">'
        '<option value="3d" selected>3D（城市体素场景）</option>'
        '<option value="2d">2D（内置二维网格）</option>'
        "</select>"
        '<span class="hint">3D 默认使用连续地图引擎并加载城市场景；2D 使用内置二维网格、默认场景与旧版体素模式。</span></div>'
        '<div class="row"><label for="map_mode">地图模式</label>'
        f'<select id="map_mode" name="map_mode">{map_mode_options}</select>'
        '<span class="hint">3D 默认 continuous（世界米制坐标的连续地图）；voxel 为旧版体素兼容模式，保留体素尺寸与规划器切换。轨迹平滑器与动力学模型在 continuous 与 voxel 三维模式下均可用。2D 模式仅支持 voxel，切换时会自动禁用本项。</span></div>'
        '<div class="row"><label for="scene">三维场景</label>'
        f'<select id="scene" name="scene">{scene_options}</select>'
        '<span class="hint">仅列出 scenarios/ 中形如 UrbanScene 的 JSON；“默认”沿用服务端默认场景。连续模式会自动填入最大高度与推荐无人机数量；体素尺寸推荐仅在 voxel 模式生效。</span></div>'
        '<div class="row"><label for="scene_custom">自定义场景路径</label>'
        '<input id="scene_custom" name="scene_custom" type="text" placeholder="scenarios/custom_scene.json">'
        '<span class="hint">非空时优先于上面的下拉选择；相对路径相对于项目根目录或 scenarios/ 目录，支持 UrbanScene JSON、GeoJSON 与 CityJSON（含 3DBAG FeatureCollection）。</span></div>'
        "</fieldset>"
        "<fieldset><legend>策略</legend>"
        '<div class="row"><label for="solver">分派求解器</label>'
        f'<select id="solver" name="solver">{solver_options}</select>'
        '<span class="hint">可选项来自服务端策略注册表，包含 python、greedy 与市场化 auction / contract_net 等；scipy、ortools 需要相应可选依赖已安装。新注册的分派策略会自动出现在此下拉中。</span></div>'
        '<div class="row"><label for="fleet_planner">机队规划器</label>'
        f'<select id="fleet_planner" name="fleet_planner">{planner_options}</select>'
        '<span class="hint">对应 run_session_server.py 的 --fleet-planner；可选项来自机队规划器注册表，新注册的规划器会自动出现。连续地图模式固定为 space_time_astar，此下拉在连续模式下禁用；仅 voxel 模式可切换。</span></div>'
        '<div class="row"><label for="admission_policy">准入策略</label>'
        f'<select id="admission_policy" name="admission_policy">{admission_options}</select>'
        '<span class="hint">对应 run_session_server.py 的 --admission-policy；可选项来自准入策略注册表，新注册的策略会自动出现。连续地图模式固定为 hysteresis，此下拉在连续模式下禁用；仅 voxel 模式可切换。</span></div>'
        '<div class="row"><label for="trajectory">轨迹平滑器</label>'
        f'<select id="trajectory" name="trajectory">{trajectory_options}</select>'
        f'<span class="hint">对应 --trajectory；选项来自平滑器注册表，新注册的平滑器会自动出现。默认 {DEFAULT_TRAJECTORY}（不启用），仅在选择非默认项时才传入 --trajectory。三维 continuous 与 voxel 模式均支持。</span></div>'
        '<div class="row"><label for="dynamics">动力学模型</label>'
        f'<select id="dynamics" name="dynamics">{dynamics_options}</select>'
        f'<span class="hint">对应 --dynamics；选项来自动力学模型注册表，新注册的模型会自动出现。默认 {DEFAULT_DYNAMICS}（不启用），仅在选择非默认项时才传入 --dynamics。三维 continuous 与 voxel 模式均支持。</span></div>'
        '<div class="row"><label for="collision_model">碰撞模型</label>'
        f'<select id="collision_model" name="collision_model">{collision_options}</select>'
        '<span class="hint">对应 --collision-model；选项来自碰撞模型注册表，新注册的名称会自动出现。默认 voxel（不启用，仅体素网格）；continuous 为连续 AABB 查询层。当前它只用于轨迹/物理运动校验，规划器仍基于体素网格；仅在选择非默认项时才传入 --collision-model。连续地图模式仅接受 voxel/continuous，此下拉在连续模式下禁用；仅 voxel 模式可切换。</span></div>'
        "</fieldset>"
        "<fieldset><legend>数值参数</legend>"
        f'<div class="grid">{numeric}</div>'
        "</fieldset>"
        "<fieldset><legend>连续地图参数（仅连续模式生效）</legend>"
        f'<div class="grid">{continuous_numeric}</div>'
        '<p class="hint">以上参数分别对应服务端 --tick-seconds、--max-speed、--dynamics-max-speed、--dynamics-max-acceleration、--planner-sample-count、--planner-seed 与可选的 --planning-horizon；仅在 continuous 模式且取值不同于服务端默认值时传入。voxel/2D 模式下这些输入被禁用且不会传给会话服务器。</p>'
        "</fieldset>"
        "<fieldset><legend>资源模型（载荷 / 电池）</legend>"
        '<div class="row"><label for="resource_model">资源模型</label>'
        f'<select id="resource_model" name="resource_model">{resource_options}</select>'
        '<span class="hint">对应 --resource-model；选项来自资源模型注册表，新注册的模型会自动出现。默认 none（不启用）保持旧版行为；选择其他模型（如 basic）时才会传入 --resource-model 与下面的六项参数。二维模式仅支持 none。</span></div>'
        f'<div class="grid">{resource_numeric}</div>'
        '<p class="hint">以上参数对应服务端 --resource-payload-capacity-kg、--resource-battery-capacity-wh、--resource-energy-per-meter-wh、--resource-payload-energy-factor、--resource-battery-reserve-fraction 与 --resource-idle-recharge-wh-per-tick；仅在资源模型非 none 时生效并传给会话服务器。</p>'
        "</fieldset>"
        "<fieldset><legend>订单定价（可选）</legend>"
        '<div class="row"><label for="pricing_model">定价模型</label>'
        f'<select id="pricing_model" name="pricing_model">{pricing_options}</select>'
        '<span class="hint">对应 --pricing-model；选项来自定价模型注册表，新注册的模型会自动出现。默认 manual（不启用/手动）保持旧版行为；仅在选择非默认项时才传入 --pricing-model 与下面的四项参数。二维模式仅支持 manual。</span></div>'
        f'<div class="grid">{pricing_numeric}</div>'
        '<p class="hint">以上参数对应服务端 --pricing-base-fare、--pricing-per-meter、--pricing-weight-fee-per-kg 与 --pricing-priority-surcharge；仅在选择非 manual 定价模型时校验并传给会话服务器。启用自动定价后会用公式计算值覆盖订单传入的 reward。</p>'
        "</fieldset>"
        "<fieldset><legend>运营与结算（连续地图）</legend>"
        '<div class="row"><label for="facility_model">设施/充电模型</label>'
        f'<select id="facility_model" name="facility_model">{facility_options}</select>'
        '<span class="hint">对应 --facility-model；选项来自 facility_model_names()。默认 none（不启用设施/充电）保持旧版行为；选择 basic 启用 home pad、占用与充电，仅连续 3D 模式支持，非默认时传入。</span></div>'
        f'<div class="grid">{_number_input("pad_capacity", "起降位默认容量", DEFAULT_PAD_CAPACITY, 1, 1_000_000, "1", "正整数，默认 1；场景 pad 未显式声明 capacity 时使用；仅连续模式生效，非默认时传 --pad-capacity")}</div>'
        '<div class="row"><label for="emergency_model">应急模型</label>'
        f'<select id="emergency_model" name="emergency_model">{emergency_options}</select>'
        '<span class="hint">对应 --emergency-model；选项来自 emergency_model_names()。默认 none（不启用）；basic 启用低电量应急返航/备降，需要同时启用资源模型（resource_model 非 none）和 basic 设施/充电模型。</span></div>'
        '<div class="row"><label for="settlement_model">结算/成本模型</label>'
        f'<select id="settlement_model" name="settlement_model">{settlement_options}</select>'
        '<span class="hint">对应 --settlement-model；选项来自结算模型名称（none/basic）。默认 none（不启用）保持旧版收入/罚金口径；选择非 none 时同时传入下面的八项费率，仅连续 3D 模式支持。</span></div>'
        f'<div class="grid">{settlement_numeric}</div>'
        '<div class="row"><label for="drone_profiles_file">无人机 profile 文件（可选）</label>'
        '<input id="drone_profiles_file" name="drone_profiles_file" type="text" placeholder="例如 profiles.json">'
        '<span class="hint">对应 --drone-profiles-file；仅连续 3D 模式且资源模型非 none 时可用。文件必须是 JSON 列表：每个元素是一架无人机的 profile 对象，顺序对应无人机编号，元素数必须等于无人机数量；可覆盖 payload_capacity_kg、battery_capacity_wh、energy_per_meter_wh、payload_energy_factor、battery_reserve_fraction、idle_recharge_wh_per_tick，并可选字符串 label。省略的字段继承资源模型参数，未知字段会被服务端拒绝；相对路径相对于项目根目录。</span></div>'
        '<p class="hint">以上运营与结算选项仅连续 3D 模式可用；voxel/2D 模式下这些控件被禁用且不会传参。'
        '对应服务端 --facility-model、--pad-capacity、--emergency-model、--settlement-model、八项 --settlement-* 费率与 --drone-profiles-file；'
        '默认 none / pad 容量 1 时不传对应开关，结算模型为 none 时不校验也不传费率。'
        'emergency basic 的前置条件（资源模型非 none 且设施模型 basic）与 profile 文件的资源模型前置条件会在启动前校验。</p>'
        "</fieldset>"
        '<fieldset><legend>扩展模块（Launcher modules）</legend>'
        '<p class="hint">分派策略、机队规划器、准入策略、轨迹平滑器与动力学模型已在上方下拉中选择，'
        "其选项由代码中的注册表自动发现；在 run_session_server.py 中新增已注册的模型后刷新本页即可，无需修改启动器。"
        "以下为通过 drone_swarm_sim.launcher_modules.register_launcher_module 注册的额外参数开关（也可由 --plugin-module 导入的插件注册）："
        "已实现的模块会按 flag/arg 加入启动参数，未实现项禁用并标注“未实现”。</p>"
        f"{_render_modules()}"
        "</fieldset>"
        '<button type="submit" class="primary">一键启动会话</button>'
        "</form>"
        "<script>"
        "(function(){"
        "const mode=document.getElementById('mode');"
        "const mapMode=document.getElementById('map_mode');"
        "const scene=document.getElementById('scene');"
        "const custom=document.getElementById('scene_custom');"
        "const voxel=document.getElementById('voxel_size');"
        "const altitude=document.getElementById('max_altitude');"
        "const drones=document.getElementById('drones');"
        "const continuousControls=['tick_seconds','max_speed_m_s','dynamics_max_speed_m_s','dynamics_max_acceleration_m_s2','planner_sample_count','planner_seed','planning_horizon',"
        "'facility_model','pad_capacity','emergency_model','settlement_model',"
        "'settlement_energy_per_meter','settlement_battery_depreciation_per_meter','settlement_charging_fee_per_order','settlement_maintenance_fee_per_order','settlement_pad_fee_per_order','settlement_insurance_fee_per_order','settlement_labor_fee_per_order','settlement_commission_rate',"
        "'drone_profiles_file']"
        ".map(function(id){return document.getElementById(id);}).filter(Boolean);"
        "const voxelOnly=['voxel_size','fleet_planner','admission_policy','collision_model']"
        ".map(function(id){return document.getElementById(id);}).filter(Boolean);"
        "if(!scene)return;"
        "function effectiveMapMode(){"
        "if(mode&&mode.value==='2d')return 'voxel';"
        "return mapMode?mapMode.value:'continuous';"
        "}"
        "function apply(){"
        "if(custom&&custom.value.trim())return;"
        "const option=scene.selectedOptions&&scene.selectedOptions[0];"
        "if(!option)return;"
        "const voxelMode=effectiveMapMode()==='voxel';"
        "if(voxelMode&&option.dataset.voxelSize&&voxel)voxel.value=option.dataset.voxelSize;"
        "if(option.dataset.maxAltitude&&altitude)altitude.value=option.dataset.maxAltitude;"
        "if(option.dataset.drones&&drones)drones.value=option.dataset.drones;"
        "}"
        "function syncMapMode(){"
        "const is2d=mode&&mode.value==='2d';"
        "if(mapMode){"
        "if(is2d){"
        "if(!mapMode.dataset.saved3d)mapMode.dataset.saved3d=mapMode.value;"
        "mapMode.value='voxel';mapMode.disabled=true;"
        "}else{"
        "mapMode.disabled=false;"
        "if(mapMode.dataset.saved3d){mapMode.value=mapMode.dataset.saved3d;delete mapMode.dataset.saved3d;}"
        "}"
        "}"
        "const continuous=effectiveMapMode()==='continuous';"
        "voxelOnly.forEach(function(el){el.disabled=!continuous;});"
        "continuousControls.forEach(function(el){el.disabled=!continuous;});"
        "apply();"
        "}"
        "if(mode)mode.addEventListener('change',syncMapMode);"
        "if(mapMode)mapMode.addEventListener('change',function(){"
        "if(mode&&mode.value==='3d')mapMode.dataset.saved3d=mapMode.value;"
        "syncMapMode();"
        "});"
        "scene.addEventListener('change',apply);"
        "if(custom)custom.addEventListener('input',apply);"
        "syncMapMode();"
        "})();"
        "</script>"
        "</main>"
    )
    return _page_shell("无人机仿真启动器", body)


def render_error(title: str, message: str, *, log_path: str | Path | None = None,
                 tail: str = "") -> str:
    details = ""
    if log_path:
        details += f"<p>日志文件：<code>{html.escape(str(log_path))}</code></p>"
    if tail:
        details += f"<h2>日志末尾</h2><pre>{html.escape(tail)}</pre>"
    body = (
        '<main class="card error">'
        f"<h1>{html.escape(title)}</h1>"
        f"<p>{html.escape(message)}</p>"
        f"{details}"
        '<p><a href="/">返回启动器</a></p>'
        "</main>"
    )
    return _page_shell(title, body)


# ---------------------------------------------------------------------------
# HTTP server
# ---------------------------------------------------------------------------

def options_from_form(form: Mapping[str, list[str]]) -> dict[str, Any]:
    """Convert parsed POST form data into build_command-compatible options."""
    def first(key: str) -> str:
        values = form.get(key)
        return str(values[0]).strip() if values else ""

    mode = first("mode") or "3d"
    default_map_mode = LEGACY_MAP_MODE if mode == "2d" else DEFAULT_MAP_MODE
    options: dict[str, Any] = {
        "mode": mode,
        "map_mode": first("map_mode") or default_map_mode,
        "scene": first("scene_custom") or first("scene"),
        "solver": first("solver") or "python",
        "fleet_planner": first("fleet_planner") or "space_time_astar",
        "admission_policy": first("admission_policy") or "hysteresis",
        "trajectory": first("trajectory") or DEFAULT_TRAJECTORY,
        "dynamics": first("dynamics") or DEFAULT_DYNAMICS,
        "collision_model": first("collision_model") or DEFAULT_COLLISION,
        "resource_model": first("resource_model") or DEFAULT_RESOURCE,
        "resource_payload_capacity_kg": first("resource_payload_capacity_kg")
        or _format_number(resources.DEFAULT_PAYLOAD_CAPACITY_KG),
        "resource_battery_capacity_wh": first("resource_battery_capacity_wh")
        or _format_number(resources.DEFAULT_BATTERY_CAPACITY_WH),
        "resource_energy_per_meter_wh": first("resource_energy_per_meter_wh")
        or _format_number(resources.DEFAULT_ENERGY_PER_METER_WH),
        "resource_payload_energy_factor": first("resource_payload_energy_factor")
        or _format_number(resources.DEFAULT_PAYLOAD_ENERGY_FACTOR),
        "resource_battery_reserve_fraction": first("resource_battery_reserve_fraction")
        or _format_number(resources.DEFAULT_BATTERY_RESERVE_FRACTION),
        "resource_idle_recharge_wh_per_tick": first("resource_idle_recharge_wh_per_tick")
        or _format_number(resources.DEFAULT_IDLE_RECHARGE_WH_PER_TICK),
        "pricing_model": first("pricing_model") or DEFAULT_PRICING,
        "pricing_base_fare": first("pricing_base_fare")
        or _format_number(pricing.DEFAULT_BASE_FARE),
        "pricing_per_meter": first("pricing_per_meter")
        or _format_number(pricing.DEFAULT_PER_METER),
        "pricing_weight_fee_per_kg": first("pricing_weight_fee_per_kg")
        or _format_number(pricing.DEFAULT_WEIGHT_FEE_PER_KG),
        "pricing_priority_surcharge": first("pricing_priority_surcharge")
        or _format_number(pricing.DEFAULT_PRIORITY_SURCHARGE),
        "facility_model": first("facility_model") or DEFAULT_FACILITY_MODEL,
        "pad_capacity": first("pad_capacity") or str(DEFAULT_PAD_CAPACITY),
        "emergency_model": first("emergency_model") or DEFAULT_EMERGENCY_MODEL,
        "settlement_model": first("settlement_model") or DEFAULT_SETTLEMENT_MODEL,
        "drone_profiles_file": first("drone_profiles_file"),
        "port": first("port") or str(DEFAULT_SESSION_PORT),
        "drones": first("drones") or "5",
        "hz": first("hz") or "2",
        "voxel_size": first("voxel_size") or "1",
        "max_altitude": first("max_altitude") or "20",
        "queue_limit": first("queue_limit") or "32",
        "max_wait": first("max_wait") or "120",
        "tick_seconds": first("tick_seconds") or _format_number(DEFAULT_TICK_SECONDS),
        "max_speed_m_s": first("max_speed_m_s") or _format_number(DEFAULT_MAX_SPEED_M_S),
        "dynamics_max_speed_m_s": first("dynamics_max_speed_m_s")
        or _format_number(DEFAULT_DYNAMICS_MAX_SPEED_M_S),
        "dynamics_max_acceleration_m_s2": first("dynamics_max_acceleration_m_s2")
        or _format_number(DEFAULT_DYNAMICS_MAX_ACCELERATION_M_S2),
        "planner_sample_count": first("planner_sample_count") or str(DEFAULT_PLANNER_SAMPLE_COUNT),
        "planner_seed": first("planner_seed") or str(DEFAULT_PLANNER_SEED),
        "planning_horizon": first("planning_horizon"),
        "modules": [str(value) for value in form.get("modules", []) if str(value).strip()],
    }
    for key, _flag, _label, default, _minimum, _maximum in SETTLEMENT_NUMERIC_FIELDS:
        options[key] = first(key) or _format_number(default)
    return options


class LauncherHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, server_address: tuple[str, int], handler: type[BaseHTTPRequestHandler], *,
                 ready_timeout: float = READY_TIMEOUT_S, quiet: bool = False) -> None:
        super().__init__(server_address, handler)
        self.ready_timeout = ready_timeout
        self.quiet = quiet


class LauncherHandler(BaseHTTPRequestHandler):
    server_version = "DroneSwarmLauncher/1.0"

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002 - stdlib signature
        if getattr(self.server, "quiet", False):
            return
        super().log_message(format, *args)

    def _send_body(self, status: int, body: bytes, content_type: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if body:
            self.wfile.write(body)

    def _send_html(self, status: int, body: str) -> None:
        self._send_body(status, body.encode("utf-8"), "text/html; charset=utf-8")

    def _redirect(self, location: str) -> None:
        self.send_response(303)
        self.send_header("Location", location)
        self.send_header("Content-Length", "0")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()

    def _read_form(self) -> dict[str, list[str]]:
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError as exc:
            raise ValueError("Content-Length 无效") from exc
        if length < 0 or length > 1_000_000:
            raise ValueError("提交的数据过大或无效")
        raw = self.rfile.read(length) if length else b""
        try:
            text = raw.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ValueError("表单编码必须是 UTF-8") from exc
        return parse_qs(text, keep_blank_values=True, strict_parsing=False)

    def do_GET(self) -> None:  # noqa: N802 - stdlib naming
        path = urlsplit(self.path).path
        if path == "/":
            self._send_html(200, render_page())
        elif path == "/favicon.ico":
            self._send_body(204, b"", "image/x-icon")
        else:
            self._send_html(404, render_error("页面不存在", f"未知路径：{path}"))

    def do_POST(self) -> None:  # noqa: N802 - stdlib naming
        path = urlsplit(self.path).path
        if path not in ("/launch", "/stop"):
            self._send_html(404, render_error("页面不存在", f"未知路径：{path}"))
            return
        try:
            form = self._read_form()
            if path == "/stop":
                port_text = str((form.get("port") or [""])[0]).strip()
                try:
                    port = int(port_text)
                except ValueError as exc:
                    raise ValueError("停止请求缺少有效的端口") from exc
                stop_session(port)
                self._redirect("/")
                return
            options = options_from_form(form)
            # Validate (and build) the argv here so bad input is reported as a
            # form error before start_session ever spawns a subprocess.
            build_command(options)
            handle = start_session(options, timeout=float(getattr(self.server, "ready_timeout", READY_TIMEOUT_S)))
        except ValueError as exc:
            self._send_html(400, render_error("参数无效", str(exc)))
            return
        except LaunchError as exc:
            self._send_html(
                500,
                render_error("会话启动失败", str(exc), log_path=exc.log_path, tail=exc.stderr_tail),
            )
            return
        except Exception as exc:  # keep the launcher alive on unexpected errors
            self._send_html(500, render_error("启动器内部错误", f"{type(exc).__name__}: {exc}"))
            return
        self._redirect(handle.url)


def make_server(host: str = DEFAULT_HOST, port: int = DEFAULT_LAUNCHER_PORT, *,
                ready_timeout: float = READY_TIMEOUT_S, quiet: bool = False) -> LauncherHTTPServer:
    return LauncherHTTPServer((host, port), LauncherHandler, ready_timeout=ready_timeout, quiet=quiet)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Local drone-swarm launcher: choose scenes and modules, then start "
                    "run_session_server.py (standard library only)."
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help="bind address for the launcher (default 127.0.0.1)")
    parser.add_argument("--port", type=int, default=DEFAULT_LAUNCHER_PORT,
                        help="HTTP port for the launcher page (default 8090)")
    parser.add_argument("--no-browser", action="store_true", help="do not open the launcher page in a browser")
    parser.add_argument("--ready-timeout", type=float, default=READY_TIMEOUT_S,
                        help="seconds to wait for the session /api/state endpoint (default 30)")
    parser.add_argument("--plugin-module", action="append", default=[], metavar="MODULE",
                        help="import a Python module before serving so it can register policies, "
                             "smoothers, dynamics models, resource models, pricing models or "
                             "launcher modules (repeatable)")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not 0 <= args.port <= 65535:
        parser.error("--port must be between 0 and 65535")
    if not 0 < args.ready_timeout <= 600:
        parser.error("--ready-timeout must be between 0 and 600 seconds")
    for module_name in args.plugin_module:
        try:
            importlib.import_module(module_name)
        except Exception as exc:
            parser.error(f"cannot import plugin module {module_name!r}: {type(exc).__name__}: {exc}")
    PLUGIN_MODULES.clear()
    PLUGIN_MODULES.extend(args.plugin_module)
    try:
        server = make_server(args.host, args.port, ready_timeout=args.ready_timeout)
    except OSError as exc:
        parser.error(f"cannot listen on {args.host}:{args.port}: {exc}")
    host, port = server.server_address[:2]
    display_host = "127.0.0.1" if host in ("0.0.0.0", "::") else host
    url = f"http://{display_host}:{port}/"
    print(f"Launcher running at {url}")
    print("Press Ctrl+C to stop the launcher.")
    if not args.no_browser:
        threading.Timer(0.4, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        for handle in list_sessions():
            stop_session(handle.port)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
