"""Threaded local HTTP service for deterministic simulation sessions."""
from __future__ import annotations

import json
import math
import threading
from collections import deque
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from .grid import Grid
from .facilities import (
    DEFAULT_PAD_CAPACITY,
    validate_facility_model,
    validate_pad_capacity,
)
from .emergency import validate_emergency_model
from .ledger import build_ledgers
from .models import (Position, SimulationConfig, validate_economics, validate_reward,
                     validate_weight)
from .pricing import get_pricing_model, validate_pricing_settings
from .resources import validate_resource_settings
from .settlement import (
    DEFAULT_SETTLEMENT_RATES,
    SETTLEMENT_RATE_NAMES,
    validate_settlement_model,
    validate_settlement_rates,
)
from .session import SimulationEngine
from .urban import UrbanScene, demo_urban_scene, interpolate_polyline
from .voxel_planner import Voxel3DPlanner
from .voxel_fleet import plan_fleet_3d


def _number(value, name, minimum, maximum):
    if type(value) not in (int, float) or not minimum <= value <= maximum or not math.isfinite(value):
        raise ValueError(f"{name} must be finite and between {minimum} and {maximum}")
    return value


def _finite_float(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("nonfinite JSON number")
    return result


def _position(value) -> Position:
    if not isinstance(value, list) or len(value) != 2 or any(type(v) is not int for v in value):
        raise ValueError("positions must be [x, y] integer pairs")
    return tuple(value)


def _world_point(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("positions must be [x, y, z] finite world coordinates")
    result = []
    for coordinate in value:
        if type(coordinate) not in (int, float):
            raise ValueError("positions must be [x, y, z] finite world coordinates")
        try:
            number = float(coordinate)
        except OverflowError:
            raise ValueError("positions must be [x, y, z] finite world coordinates") from None
        if not math.isfinite(number):
            raise ValueError("positions must be [x, y, z] finite world coordinates")
        result.append(number)
    return tuple(result)


def _safe_world_curve(points):
    """Return a JSON-safe list of world-coordinate samples, or ``None``."""
    if not isinstance(points, (list, tuple)) or not points:
        return None
    result = []
    for point in points:
        if not isinstance(point, (list, tuple)) or len(point) != 3:
            return None
        row = []
        for coordinate in point:
            if type(coordinate) is bool or type(coordinate) not in (int, float):
                return None
            number = float(coordinate)
            if not math.isfinite(number):
                return None
            row.append(number)
        result.append(row)
    return result


def _voxel(value):
    if not isinstance(value, list) or len(value) != 3 or any(type(v) is not int for v in value):
        raise ValueError("voxels must be [x, y, altitude] integer triples")
    return tuple(value)


def _voxels(value):
    if not isinstance(value, list) or len(value) > 4096:
        raise ValueError("voxel list must contain at most 4096 entries")
    return {_voxel(v) for v in value}


def _drone_lifecycle_id(path):
    """Return the drone id for ``/api/drones/<id>/status`` or ``None``."""
    parts = path.split("/")
    if (len(parts) == 5 and parts[1] == "api" and parts[2] == "drones"
            and parts[4] == "status" and parts[3].isdigit()):
        return int(parts[3])
    return None


def create_server(config: SimulationConfig, *, grid: Grid | None = None,
                  starts=None, host: str = "127.0.0.1", port: int = 0,
                  urban_scene: UrbanScene | None = None, mode: str = "2d",
                  map_mode: str = "voxel",
                  clock_hz: float = 2, voxel_size_m: float = 1,
                  max_altitude_m: float = 20, radius_m: float = .15,
                  commitment_ticks: int = 24, cooldown_ticks: int = 5,
                  fleet_planner: str = "space_time_astar",
                  admission_policy: str = "hysteresis",
                  trajectory: str = "linear",
                  dynamics: str = "none",
                  dynamics_max_speed_m_s: float = 2.0,
                  dynamics_max_acceleration_m_s2: float = 4.0,
                  collision_model: str = "voxel",
                  resource_model: str = "none",
                  resource_payload_capacity_kg: float = 5.0,
                  resource_battery_capacity_wh: float = 500.0,
                  resource_energy_per_meter_wh: float = 1.0,
                  resource_payload_energy_factor: float = 0.1,
                  resource_battery_reserve_fraction: float = 0.1,
                  resource_idle_recharge_wh_per_tick: float = 2.0,
                  pricing_model: str = "manual",
                  pricing_base_fare: float = 5.0,
                  pricing_per_meter: float = 0.2,
                  pricing_weight_fee_per_kg: float = 2.0,
                  pricing_priority_surcharge: float = 0.2,
                  settlement_model: str = "none",
                  settlement_energy_per_meter: float = (
                      DEFAULT_SETTLEMENT_RATES["energy_per_meter"]),
                  settlement_battery_depreciation_per_meter: float = (
                      DEFAULT_SETTLEMENT_RATES[
                          "battery_depreciation_per_meter"]),
                  settlement_charging_fee_per_order: float = (
                      DEFAULT_SETTLEMENT_RATES["charging_fee_per_order"]),
                  settlement_maintenance_fee_per_order: float = (
                      DEFAULT_SETTLEMENT_RATES["maintenance_fee_per_order"]),
                  settlement_pad_fee_per_order: float = (
                      DEFAULT_SETTLEMENT_RATES["pad_fee_per_order"]),
                  settlement_insurance_fee_per_order: float = (
                      DEFAULT_SETTLEMENT_RATES["insurance_fee_per_order"]),
                  settlement_labor_fee_per_order: float = (
                      DEFAULT_SETTLEMENT_RATES["labor_fee_per_order"]),
                  settlement_commission_rate: float = (
                      DEFAULT_SETTLEMENT_RATES["commission_rate"]),
                  drone_profiles=None,
                  facility_model: str = "none",
                  pad_capacity: int = DEFAULT_PAD_CAPACITY,
                  emergency_model: str = "none",
                  tick_seconds: float = 1.0,
                  max_speed_m_s: float = 2.0,
                  planner_sample_count: int = 384,
                  planner_seed: int = 0,
                  planning_horizon: int | None = None) -> ThreadingHTTPServer:
    if mode not in ("2d", "3d"):
        raise ValueError("mode must be 2d or 3d")
    if map_mode not in ("voxel", "continuous"):
        raise ValueError("map_mode must be voxel or continuous")
    if drone_profiles is not None and map_mode != "continuous":
        raise ValueError(
            "drone_profiles are only supported in continuous map mode")
    validate_facility_model(facility_model)
    validate_pad_capacity(pad_capacity)
    validate_emergency_model(emergency_model)
    if facility_model != "none" and map_mode != "continuous":
        raise ValueError(
            "facility_model is only supported in continuous map mode")
    if emergency_model != "none" and map_mode != "continuous":
        raise ValueError(
            "emergency_model is only supported in continuous map mode")
    if emergency_model == "basic":
        if resource_model == "none":
            raise ValueError(
                "emergency_model='basic' requires an enabled "
                "resource_model other than 'none'")
        if facility_model != "basic":
            raise ValueError(
                "emergency_model='basic' requires facility_model='basic'")
    if map_mode == "continuous":
        if mode != "3d":
            raise ValueError("continuous map mode requires 3d mode")
        if collision_model not in ("voxel", "continuous"):
            raise ValueError("collision_model must be voxel or continuous")
        if fleet_planner != "space_time_astar":
            raise ValueError("fleet_planner is not supported in continuous map mode")
        if admission_policy != "hysteresis":
            raise ValueError("admission_policy is not supported in continuous map mode")
        if type(voxel_size_m) is bool or voxel_size_m != 1:
            raise ValueError("voxel_size_m is not used in continuous map mode")
    else:
        for name, value, default in (
                ("tick_seconds", tick_seconds, 1.0),
                ("max_speed_m_s", max_speed_m_s, 2.0),
                ("planner_sample_count", planner_sample_count, 384),
                ("planner_seed", planner_seed, 0)):
            if type(value) is bool or value != default:
                raise ValueError(f"{name} is only supported in continuous map mode")
        if planning_horizon is not None:
            raise ValueError("planning_horizon is only supported in continuous map mode")
    if mode == "2d" and resource_model != "none":
        raise ValueError("resource_model is only supported in 3d mode")
    if mode == "2d" and pricing_model != "manual":
        raise ValueError("pricing_model is only supported in 3d mode")
    validate_resource_settings(
        payload_capacity_kg=resource_payload_capacity_kg,
        battery_capacity_wh=resource_battery_capacity_wh,
        energy_per_meter_wh=resource_energy_per_meter_wh,
        payload_energy_factor=resource_payload_energy_factor,
        battery_reserve_fraction=resource_battery_reserve_fraction,
        idle_recharge_wh_per_tick=resource_idle_recharge_wh_per_tick)
    validate_pricing_settings(
        base_fare=pricing_base_fare,
        per_meter=pricing_per_meter,
        weight_fee_per_kg=pricing_weight_fee_per_kg,
        priority_surcharge=pricing_priority_surcharge)
    get_pricing_model(pricing_model)
    validate_settlement_model(settlement_model)
    settlement_settings = validate_settlement_rates(
        energy_per_meter=settlement_energy_per_meter,
        battery_depreciation_per_meter=(
            settlement_battery_depreciation_per_meter),
        charging_fee_per_order=settlement_charging_fee_per_order,
        maintenance_fee_per_order=settlement_maintenance_fee_per_order,
        pad_fee_per_order=settlement_pad_fee_per_order,
        insurance_fee_per_order=settlement_insurance_fee_per_order,
        labor_fee_per_order=settlement_labor_fee_per_order,
        commission_rate=settlement_commission_rate)
    if map_mode != "continuous":
        if settlement_model != "none":
            raise ValueError(
                "settlement_model is only supported in continuous map mode")
        for rate_name in SETTLEMENT_RATE_NAMES:
            if settlement_settings[rate_name] != \
                    DEFAULT_SETTLEMENT_RATES[rate_name]:
                raise ValueError(
                    f"settlement_{rate_name} is only supported in continuous "
                    "map mode")
    _number(clock_hz, "clock_hz", .01, 120)
    if type(config.drone_count) is not int or not 1 <= config.drone_count <= 64:
        raise ValueError("drone_count must be an integer from 1 to 64")
    for name, value in vars(config).items():
        if isinstance(value, float) and not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
    if mode == "2d":
        width, height = (grid.width, grid.height) if grid is not None else (config.width, config.height)
        if type(width) is not int or type(height) is not int or width < 1 or height < 1 or width * height > 200_000:
            raise ValueError("simulation grid must contain 1 to 200000 cells")
    lock = threading.RLock()
    gate = threading.Lock()
    stop = threading.Event()
    clock_wake = threading.Event()
    initial_starts = list(starts) if starts is not None else None
    scene = urban_scene if urban_scene is not None else (demo_urban_scene() if mode == "3d" else None)

    if mode == "3d" and map_mode == "voxel":
        _number(voxel_size_m, "voxel_size_m", .25, 100)
        _number(max_altitude_m, "max_altitude_m", .25, 200)
        volume = math.ceil(scene.width / voxel_size_m) * math.ceil(scene.height / voxel_size_m) * math.ceil(max_altitude_m / voxel_size_m)
        if volume > 200_000:
            raise ValueError("simulation volume exceeds 200000 voxels")

    def new_engine():
        if map_mode == "continuous":
            from .continuous_session import ContinuousUrbanSimulationEngine
            return ContinuousUrbanSimulationEngine(scene, config, starts=initial_starts,
                max_altitude_m=max_altitude_m, radius_m=radius_m,
                tick_seconds=tick_seconds, max_speed_m_s=max_speed_m_s,
                commitment_ticks=commitment_ticks, cooldown_ticks=cooldown_ticks,
                trajectory=trajectory, dynamics=dynamics,
                dynamics_max_speed_m_s=dynamics_max_speed_m_s,
                dynamics_max_acceleration_m_s2=dynamics_max_acceleration_m_s2,
                planner_sample_count=planner_sample_count, planner_seed=planner_seed,
                planning_horizon=planning_horizon,
                resource_model=resource_model,
                resource_payload_capacity_kg=resource_payload_capacity_kg,
                resource_battery_capacity_wh=resource_battery_capacity_wh,
                resource_energy_per_meter_wh=resource_energy_per_meter_wh,
                resource_payload_energy_factor=resource_payload_energy_factor,
                resource_battery_reserve_fraction=resource_battery_reserve_fraction,
                resource_idle_recharge_wh_per_tick=resource_idle_recharge_wh_per_tick,
                pricing_model=pricing_model,
                pricing_base_fare=pricing_base_fare,
                pricing_per_meter=pricing_per_meter,
                pricing_weight_fee_per_kg=pricing_weight_fee_per_kg,
                pricing_priority_surcharge=pricing_priority_surcharge,
                settlement_model=settlement_model,
                settlement_energy_per_meter=settlement_settings[
                    "energy_per_meter"],
                settlement_battery_depreciation_per_meter=settlement_settings[
                    "battery_depreciation_per_meter"],
                settlement_charging_fee_per_order=settlement_settings[
                    "charging_fee_per_order"],
                settlement_maintenance_fee_per_order=settlement_settings[
                    "maintenance_fee_per_order"],
                settlement_pad_fee_per_order=settlement_settings[
                    "pad_fee_per_order"],
                settlement_insurance_fee_per_order=settlement_settings[
                    "insurance_fee_per_order"],
                settlement_labor_fee_per_order=settlement_settings[
                    "labor_fee_per_order"],
                settlement_commission_rate=settlement_settings[
                    "commission_rate"],
                drone_profiles=drone_profiles,
                facility_model=facility_model, pad_capacity=pad_capacity,
                emergency_model=emergency_model)
        if mode == "3d":
            from .urban_session import UrbanSimulationEngine
            return UrbanSimulationEngine(scene, config, starts=initial_starts,
                voxel_size_m=voxel_size_m, max_altitude_m=max_altitude_m, radius_m=radius_m,
                commitment_ticks=commitment_ticks, cooldown_ticks=cooldown_ticks,
                fleet_planner=fleet_planner, admission_policy=admission_policy,
                trajectory=trajectory, dynamics=dynamics,
                dynamics_max_speed_m_s=dynamics_max_speed_m_s,
                dynamics_max_acceleration_m_s2=dynamics_max_acceleration_m_s2,
                collision_model=collision_model,
                resource_model=resource_model,
                resource_payload_capacity_kg=resource_payload_capacity_kg,
                resource_battery_capacity_wh=resource_battery_capacity_wh,
                resource_energy_per_meter_wh=resource_energy_per_meter_wh,
                resource_payload_energy_factor=resource_payload_energy_factor,
                resource_battery_reserve_fraction=resource_battery_reserve_fraction,
                resource_idle_recharge_wh_per_tick=resource_idle_recharge_wh_per_tick,
                pricing_model=pricing_model,
                pricing_base_fare=pricing_base_fare,
                pricing_per_meter=pricing_per_meter,
                pricing_weight_fee_per_kg=pricing_weight_fee_per_kg,
                pricing_priority_surcharge=pricing_priority_surcharge)
        return SimulationEngine(config, grid=grid, starts=initial_starts,
                                commitment_ticks=commitment_ticks, cooldown_ticks=cooldown_ticks)

    state = {"engine": new_engine(), "paused": True, "epoch": 1, "clock_error": None,
             "motion_frames": deque(maxlen=256), "clock_hz": clock_hz}

    def world_positions(engine):
        if map_mode == "continuous":
            return {d.drone_id: [float(value) for value in d.position] for d in engine.drones}
        if mode == "3d":
            return {d.drone_id: list(engine.planner.to_world(d.position)) for d in engine.drones}
        return {d.drone_id: [float(d.position[0]), float(d.position[1]), 5.] for d in engine.drones}

    def commit_step():
        engine = state["engine"]
        before = world_positions(engine)
        engine.step(return_snapshot=False) if mode == "3d" else engine.step()
        after = world_positions(engine)
        curves = getattr(engine, "last_trajectories", None) if mode == "3d" else None
        drones = []
        for key in sorted(after):
            entry = {"drone_id": key, "from": before[key], "to": after[key]}
            if curves and key in curves:
                if map_mode == "continuous":
                    curve = _safe_world_curve(curves[key])
                    if curve is not None:
                        entry["curve"] = curve
                else:
                    entry["curve"] = [list(point) for point in curves[key]]
            drones.append(entry)
        state["motion_frames"].append({"tick": engine.tick, "drones": drones})

    def snapshot(*, after_tick=None, epoch=None, history_limit=None, frame_limit=None, trail_limit=None, include_scene=True):
        engine = state["engine"]
        value = (engine.snapshot(history_limit=history_limit, trail_limit=trail_limit, include_scene=include_scene)
                 if mode == "3d" else engine.snapshot())
        if mode == "2d" and history_limit is not None:
            terminal = {"completed", "rejected", "expired", "cancelled"}
            orders = value.get("orders", [])
            active = [order for order in orders if order.get("status") not in terminal]
            history = [order for order in orders if order.get("status") in terminal]
            shown = history[-history_limit:] if history_limit else []
            selected = {order["task_id"] for order in active + shown}
            value["orders"] = [order for order in orders if order["task_id"] in selected]
            value["order_window"] = dict(total=len(orders), active=len(active), history_shown=len(shown),
                                         history_limit=history_limit, truncated=len(shown) < len(history))
        frames = list(state["motion_frames"])
        if after_tick is not None and epoch == state["epoch"]:
            frames = [frame for frame in frames if frame["tick"] > after_tick]
        if frame_limit is not None:
            frames = frames[-frame_limit:]
        value.update(mode=mode, map_mode=map_mode, paused=state["paused"], epoch=state["epoch"], clock_hz=state["clock_hz"],
                     clock_motion_seconds=1 / state["clock_hz"], motion_frames=deepcopy(frames))
        if state["clock_error"]:
            value["clock_error"] = state["clock_error"]
        if mode == "2d":
            value["grid"] = {"width": engine.grid.width, "height": engine.grid.height,
                             "obstacles": sorted(engine.grid.obstacles)}
            if scene is not None:
                value["urban_scene"] = scene.to_dict()
                for drone in value["drones"]:
                    cells = [drone["position"]] + list(drone.get("path", []))
                    drone["world_position"] = [float(cells[0][0]), 5., float(cells[0][1])]
                    drone["world_path"] = [[float(c[0]), 5., float(c[1])] for c in cells]
                    drone["world_preview"] = ([interpolate_polyline(drone["world_path"], i / 12)
                                                for i in range(13)] if len(cells) > 1 else drone["world_path"])
        elif scene is not None and include_scene:
            value.setdefault("urban_scene", scene.to_dict())
        if map_mode == "continuous":
            for drone in value.get("drones", []):
                position = drone.get("position")
                previous = drone.get("previous_position")
                path = drone.get("path", [])
                if position is not None:
                    drone["world_position"] = [float(value) for value in position]
                if previous is not None:
                    drone["previous_world_position"] = [float(value) for value in previous]
                drone["world_path"] = [[float(value) for value in point] for point in path]
        return value

    class Handler(BaseHTTPRequestHandler):
        server_version = "DroneSwarm/2.0"

        def setup(self):
            super().setup()
            self.connection.settimeout(10)

        def _send(self, status, value, content_type="application/json"):
            body = value if isinstance(value, bytes) else json.dumps(value, allow_nan=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", content_type + ("; charset=utf-8" if content_type.startswith("text/") else ""))
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            if status == 429:
                self.send_header("Retry-After", "1")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def _body(self):
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1_000_000:
                raise ValueError("body must contain 1 to 1000000 bytes")
            payload = self.rfile.read(length)
            if len(payload) != length:
                raise ValueError("incomplete request body")
            value = json.loads(payload, parse_float=_finite_float, parse_constant=lambda x: (_ for _ in ()).throw(ValueError("nonfinite JSON number")))
            if not isinstance(value, dict):
                raise ValueError("JSON body must be an object")
            return value

        def do_GET(self):
            parsed = urlsplit(self.path)
            try:
                if parsed.path in ("/", "/static/three.module.js", "/static/city.js", "/static/THREE-LICENSE.txt"):
                    path = (Path(__file__).with_name("service_ui.html") if parsed.path == "/" else
                            Path(__file__).with_name("static") / parsed.path.rsplit("/", 1)[1])
                    if not path.is_file():
                        self._send(404, {"error": "not found"})
                        return
                    mime = "text/html" if parsed.path == "/" else ("text/javascript" if path.suffix == ".js" else "text/plain")
                    self._send(200, path.read_bytes(), mime)
                    return
                with lock:
                    engine = state["engine"]
                    if parsed.path == "/api/state":
                        query = parse_qs(parsed.query)
                        options = {}
                        if "include_scene" in query:
                            if query["include_scene"][0] not in ("0", "1"):
                                raise ValueError("include_scene must be 0 or 1")
                            options["include_scene"] = query["include_scene"][0] == "1"
                        for name, maximum in (("after_tick", None), ("epoch", None), ("history_limit", 1000), ("trail_limit", 512)):
                            if name in query:
                                number = int(query[name][0])
                                if number < 0 or (maximum is not None and number > maximum):
                                    raise ValueError(f"{name} is outside the supported range")
                                options[name] = number
                        value = snapshot(**options)
                    elif parsed.path == "/api/ledger":
                        ledger_method = getattr(engine, "ledger", None)
                        if callable(ledger_method):
                            value = ledger_method()
                        else:
                            # Minimal compatible ledger for legacy engines:
                            # derive from their existing event/task/stat data.
                            # The continuous engine is the only producer of
                            # dispatch/planning decision events and the only
                            # engine with a config fingerprint.
                            events = (engine.event_log
                                      if hasattr(engine, "event_log")
                                      else deepcopy(getattr(
                                          engine, "_events",
                                          getattr(engine, "_event_log", []))))
                            combined = build_ledgers(
                                events, tasks=getattr(engine, "_tasks", None),
                                ticks=getattr(engine, "tick", 0),
                                stats=getattr(engine, "_stats", None))
                            value = dict(
                                schema_version=combined["schema_version"],
                                mode=("3d_legacy" if mode == "3d"
                                      else "2d_legacy"),
                                engine_mode=map_mode if mode == "3d" else "2d",
                                tick=getattr(engine, "tick", 0),
                                config_fingerprint=None,
                                ledger_source="event_log",
                                order_ledger=combined["order_ledger"],
                                decision_ledger=combined["decision_ledger"],
                                safety_ledger=combined["safety_ledger"])
                    elif parsed.path.startswith("/api/drones/") and \
                            parsed.path.endswith("/status"):
                        drone_id = _drone_lifecycle_id(parsed.path)
                        if drone_id is None:
                            raise ValueError("invalid drone status path")
                        if map_mode != "continuous" or \
                                not callable(getattr(
                                    engine, "lifecycle_state", None)):
                            raise ValueError(
                                "drone status is only supported in continuous "
                                "map mode")
                        value = {"tick": engine.tick,
                                 "drone": engine.lifecycle_state(drone_id)}
                    elif parsed.path == "/api/session":
                        value = engine.session_log
                        if callable(value):
                            value = value()
                    elif parsed.path in ("/api/events", "/api/stream"):
                        query = parse_qs(parsed.query)
                        raw = self.headers.get("Last-Event-ID") or query.get("after", ["0"])[0]
                        requested_epoch = query.get("epoch", [str(state["epoch"])])[0]
                        if ":" in raw:
                            requested_epoch, raw = raw.split(":", 1)
                        after = int(raw)
                        epoch = int(requested_epoch)
                        if after < 0:
                            raise ValueError("after must be a nonnegative integer")
                        reset = epoch != state["epoch"]
                        if reset:
                            after = 0
                        if hasattr(engine, "events_since"):
                            events = engine.events_since(after, limit=512)
                        else:
                            log = getattr(engine, "_events", getattr(engine, "_event_log", []))
                            events = deepcopy(log[after:after + 512])
                        value = {"events": events, "next_after": events[-1]["seq"] if events else after,
                                 "epoch": state["epoch"], "reset": reset}
                        if parsed.path == "/api/stream":
                            if query.get("include_scene", ["1"])[0] not in ("0", "1"):
                                raise ValueError("include_scene must be 0 or 1")
                            value["state"] = snapshot(history_limit=100, frame_limit=8,
                                include_scene=query.get("include_scene", ["1"])[0] == "1")
                    else:
                        self._send(404, {"error": "not found"})
                        return
                # Serialize and write after releasing the state lock, including SSE batches.
                if parsed.path == "/api/stream":
                    lines = ["retry: 500\n"]
                    if value["reset"]:
                        lines.append("event: reset\ndata: " + json.dumps({"epoch": value["epoch"]}) + "\n")
                    for event in value["events"]:
                        lines.append(f'id: {value["epoch"]}:{event["seq"]}\nevent: simulation\ndata: {json.dumps(event)}\n')
                    lines.append(f'id: {value["epoch"]}:{value["next_after"]}\nevent: state\ndata: ' + json.dumps(value, allow_nan=False) + "\n")
                    self._send(200, ("\n".join(lines) + "\n").encode(), "text/event-stream")
                else:
                    self._send(200, value)
            except (ValueError, TypeError, UnicodeError) as exc:
                self._send(400, {"error": str(exc)})

        def _planner(self, body):
            if scene is None:
                raise ValueError("urban scene is not configured")
            size = _number(body.get("voxel_size_m", 1), "voxel_size_m", .25, 100)
            altitude = _number(body.get("max_altitude_m", 20), "max_altitude_m", .25, 200)
            clearance = _number(body.get("clearance_m", 0), "clearance_m", 0, 20)
            planner = Voxel3DPlanner(scene, voxel_size_m=size, max_altitude_m=altitude, clearance_m=clearance)
            if planner.nx * planner.ny * planner.nz > 200_000:
                raise ValueError("planning volume exceeds 200000 voxels")
            return planner

        def do_POST(self):
            try:
                body = self._body()
            except (ValueError, TypeError, UnicodeError, TimeoutError, OSError) as exc:
                self.close_connection = True
                self._send(400, {"error": str(exc), "code": "invalid_input"})
                return
            path = urlsplit(self.path).path
            control = path == "/api/control" and body.get("action") in ("pause", "resume", "reset", "speed")
            acquired = gate.acquire(timeout=.25) if control else gate.acquire(blocking=False)
            if not acquired:
                self._send(429, {"error": "simulation is busy", "code": "busy"})
                return
            try:
                with lock:
                    engine = state["engine"]
                    if path == "/api/quote":
                        if mode != "3d":
                            raise ValueError("order quotes require 3d mode")
                        priority = body.get("priority", 0)
                        if type(priority) is not int:
                            raise ValueError("priority must be an integer")
                        weight_kg = validate_weight(body.get("weight_kg", 0.0))
                        position = _world_point if map_mode == "continuous" else _voxel
                        quote = engine.quote_order(
                            position(body.get("origin")), position(body.get("destination")),
                            weight_kg=weight_kg, priority=priority)
                        if quote["manual"]:
                            status, value = 409, {
                                "error": "自动报价不可用：当前为手动定价模式，请填写订单收益。",
                                "code": "pricing_manual", **quote}
                        else:
                            status, value = 200, quote
                    elif path == "/api/orders":
                        if map_mode == "continuous":
                            position = _world_point
                        elif mode == "3d":
                            position = _voxel
                        else:
                            position = _position
                        task_id, priority = body.get("task_id"), body.get("priority", 0)
                        if (task_id is not None and type(task_id) is not int) or type(priority) is not int:
                            raise ValueError("task_id and priority must be integers")
                        reward = validate_reward(body.get("reward", 0.0))
                        deadline_ticks, late_penalty = validate_economics(
                            body.get("deadline_ticks"), body.get("late_penalty", 0.0))
                        weight_kg = validate_weight(body.get("weight_kg", 0.0))
                        if len(getattr(engine, "_pending", [])) >= 1024:
                            raise OverflowError("pending input capacity reached")
                        created = engine.add_order(position(body.get("origin")), position(body.get("destination")),
                                                   task_id=task_id, priority=priority, reward=reward,
                                                   deadline_ticks=deadline_ticks,
                                                   late_penalty=late_penalty,
                                                   weight_kg=weight_kg)
                        status, value = 202, {"task_id": created, "tick": engine.tick, "tick_received": engine.tick,
                                              "effective_tick": engine.tick, "status": "queued"}
                        if deadline_ticks is not None or late_penalty > 0:
                            value.update(deadline_ticks=deadline_ticks, late_penalty=late_penalty)
                        if "weight_kg" in body:
                            value["weight_kg"] = weight_kg
                        if getattr(engine, "pricing_model_name", "manual") != "manual":
                            value["pricing_model"] = engine.pricing_model_name
                            value["reward"] = engine._inputs[-1]["reward"]
                    elif path.startswith("/api/orders/") and path.endswith("/cancel"):
                        parts = path.split("/")
                        if len(parts) != 5 or not parts[3].isdigit():
                            raise ValueError("invalid cancellation task ID")
                        reason = body.get("reason", "user")
                        if not isinstance(reason, str) or len(reason) > 256:
                            raise ValueError("reason must be a string of at most 256 characters")
                        engine.cancel_order(int(parts[3]), reason=reason)
                        status, value = 202, {"task_id": int(parts[3]), "status": "cancellation_queued", "tick_received": engine.tick, "effective_tick": engine.tick}
                    elif path.startswith("/api/drones/") and \
                            path.endswith("/status"):
                        drone_id = _drone_lifecycle_id(path)
                        if drone_id is None:
                            raise ValueError("invalid drone status path")
                        if map_mode != "continuous" or not callable(
                                getattr(engine, "set_drone_status", None)):
                            raise ValueError(
                                "drone status is only supported in continuous "
                                "map mode")
                        engine.set_drone_status(
                            drone_id, body.get("status"),
                            duration_ticks=body.get("duration_ticks"),
                            reason=body.get("reason", ""))
                        queued = engine._inputs[-1]
                        status, value = 202, {
                            "drone_id": drone_id,
                            "status": "status_change_queued",
                            "requested_status": body.get("status"),
                            "operational_status": queued["status"],
                            "duration_ticks": queued["duration_ticks"],
                            "reason": queued["reason"],
                            "tick_received": engine.tick,
                            "effective_tick": engine.tick}
                    elif path == "/api/obstacles":
                        if mode != "3d":
                            raise ValueError("obstacle updates require 3d mode")
                        if map_mode == "continuous":
                            # World-coordinate AABB obstacles: add entries are
                            # {"id", "min": [x,y,z], "max": [x,y,z]}; remove
                            # entries are id strings (or {"id": ...}).  The
                            # engine validates everything and queues the
                            # command/schedule for the next tick.
                            add, remove = body.get("add", []), body.get("remove", [])
                        else:
                            add, remove = _voxels(body.get("add", [])), _voxels(body.get("remove", []))
                        if "effective_tick" in body:
                            tick = body["effective_tick"]
                            if type(tick) is not int:
                                raise ValueError("effective_tick must be an integer")
                            if map_mode == "continuous":
                                # Keep request order (and box mappings) intact;
                                # engine.schedule_obstacles validates and
                                # deduplicates removals itself.
                                scheduled_add, scheduled_remove = add, remove
                            else:
                                scheduled_add, scheduled_remove = sorted(add), sorted(remove)
                            engine.schedule_obstacles([{"effective_tick": tick, "add": scheduled_add, "remove": scheduled_remove}])
                            status, value = 202, {"tick": engine.tick, "status": "obstacle_schedule_queued", "tick_received": engine.tick, "effective_tick": tick}
                        else:
                            engine.update_obstacles(add=add, remove=remove)
                            status, value = 202, {"tick": engine.tick, "status": "obstacles_queued", "tick_received": engine.tick, "effective_tick": engine.tick}
                    elif path == "/api/control":
                        action = body.get("action")
                        if action == "step":
                            ticks = body.get("ticks", 1)
                            if type(ticks) is not int or not 1 <= ticks <= 100:
                                raise ValueError("ticks must be an integer from 1 to 100")
                            for _ in range(ticks):
                                commit_step()
                            value = {"tick": engine.tick, "steps": ticks, "state": snapshot()}
                        elif action in ("pause", "resume"):
                            state["paused"] = action == "pause"
                            clock_wake.set()
                            value = {"paused": state["paused"]}
                        elif action == "speed":
                            state["clock_hz"] = _number(body.get("hz"), "hz", .01, 120)
                            clock_wake.set()
                            value = {"clock_hz": state["clock_hz"], "paused": state["paused"]}
                        elif action == "reset":
                            state.update(engine=new_engine(), paused=True, epoch=state["epoch"] + 1, clock_error=None)
                            state["motion_frames"].clear()
                            clock_wake.set()
                            self.server.engine = state["engine"]
                            value = {"tick": 0, "reset": True, "paused": True, "epoch": state["epoch"], "state": snapshot()}
                        else:
                            raise ValueError("action must be step, pause, resume, speed, or reset")
                        status = 200
                    elif path == "/api/urban/plan":
                        if map_mode == "continuous":
                            raise ValueError("urban planning diagnostics are not supported in continuous map mode")
                        planner = self._planner(body)
                        blocked = _voxels(body.get("blocked", []))
                        expansions = body.get("max_expansions", 50000)
                        if type(expansions) is not int or not 1 <= expansions <= 50000:
                            raise ValueError("max_expansions must be an integer from 1 to 50000")
                        route = planner.plan(_voxel(body.get("start")), _voxel(body.get("goal")), blocked=blocked, max_expansions=expansions)
                        if route and len(route) > 10000:
                            raise ValueError("route exceeds smoothing workload limit")
                        smooth = planner.smooth_route(route, blocked=blocked) if route else None
                        status, value = 200, {"route": route, "world_path": planner.route_to_world(route) if route else [],
                            "smooth_world_path": smooth or [], "smooth_path_valid": smooth is not None,
                            "replanned": bool(blocked), "stats": {"volume_voxels": planner.nx * planner.ny * planner.nz,
                            "route_length": len(route) if route else 0}}
                    elif path == "/api/urban/fleet-plan":
                        if map_mode == "continuous":
                            raise ValueError("urban fleet-planning diagnostics are not supported in continuous map mode")
                        planner = self._planner(body)
                        requests = body.get("requests")
                        if not isinstance(requests, list) or not 1 <= len(requests) <= 16 or any(not isinstance(r, dict) for r in requests):
                            raise ValueError("requests must contain 1 to 16 objects")
                        horizon = body.get("horizon", 100)
                        if type(horizon) is not int or not 1 <= horizon <= 256:
                            raise ValueError("horizon must be an integer from 1 to 256")
                        if planner.nx * planner.ny * planner.nz * horizon * len(requests) > 20_000_000:
                            raise ValueError("fleet planning workload exceeds limit")
                        routes = plan_fleet_3d(planner, [(_voxel(r.get("start")), _voxel(r.get("goal"))) for r in requests],
                                               horizon=horizon, blocked=_voxels(body.get("blocked", [])))
                        status, value = 200, {"routes": routes, "world_paths": [planner.route_to_world(r) if r else [] for r in routes],
                                              "accepted": sum(r is not None for r in routes), "stats": {"requests": len(requests)}}
                    else:
                        status, value = 404, {"error": "not found"}
                    # Response data must remain stable after another request mutates state.
                    value = deepcopy(value)
            except OverflowError as exc:
                status, value = 429, {"error": str(exc), "code": "capacity"}
            except (ValueError, TypeError, KeyError, UnicodeError) as exc:
                status, value = 400, {"error": str(exc), "code": "invalid_input"}
            finally:
                gate.release()
            self._send(status, value)

        def log_message(self, fmt, *args):
            pass

    class SessionServer(ThreadingHTTPServer):
        daemon_threads = True

        def server_close(self):
            stop.set()
            clock_wake.set()
            if hasattr(self, "clock_thread") and self.clock_thread is not threading.current_thread():
                self.clock_thread.join(timeout=5)
            super().server_close()

    server = SessionServer((host, port), Handler)
    server.engine = state["engine"]

    def clock_loop():
        while not stop.is_set():
            changed = clock_wake.wait(1 / state["clock_hz"])
            clock_wake.clear()
            if stop.is_set():
                break
            if changed:
                continue
            # Paused sessions do not contend with incoming mutations.
            if state["paused"] or not gate.acquire(blocking=False):
                continue
            try:
                with lock:
                    if not state["paused"]:
                        try:
                            commit_step()
                        except Exception as exc:
                            state["paused"] = True
                            state["clock_error"] = str(exc)
            finally:
                gate.release()

    server.clock_thread = threading.Thread(target=clock_loop, name=f"simulation-clock-{server.server_port}", daemon=True)
    server.clock_thread.start()
    return server
