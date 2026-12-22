from __future__ import annotations
import argparse
import importlib
import json
from pathlib import Path
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.settlement import (
    DEFAULT_SETTLEMENT_RATES,
    SETTLEMENT_RATE_NAMES,
    validate_settlement_rates,
)
from drone_swarm_sim.urban import UrbanScene


def load_scene_data(data, coordinates="wgs84"):
    """Turn loaded JSON data (UrbanScene, GeoJSON or CityJSON) into a scene."""
    from drone_swarm_sim.cityjson import is_cityjson_data, scene_from_cityjson

    if is_cityjson_data(data):
        return scene_from_cityjson(data)
    if isinstance(data, dict) and data.get("type") in ("FeatureCollection", "Feature"):
        from drone_swarm_sim.geojson_city import scene_from_geojson

        return scene_from_geojson(data, coordinate_system=coordinates)[0]
    return UrbanScene.from_dict(data)


def load_scene(path, coordinates="wgs84"):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    return load_scene_data(data, coordinates)


def load_drone_profiles(path):
    """Load a JSON list of per-drone resource profile objects from ``path``."""
    try:
        text = Path(path).read_text(encoding="utf-8-sig")
    except OSError as exc:
        raise ValueError(f"could not read drone profiles file: {exc}") from None
    try:
        data = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ValueError(f"drone profiles file is not valid JSON: {exc}") from None
    if not isinstance(data, list):
        raise ValueError(
            "drone profiles file must contain a JSON list of profile objects")
    for index, row in enumerate(data):
        if not isinstance(row, dict):
            raise ValueError(
                f"drone profiles file entry {index} must be a JSON object")
    return data


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run a drone swarm session HTTP server (3d defaults to the continuous map engine; "
                    "pass --map-mode voxel for the legacy voxel grid)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--mode", choices=("2d", "3d"), default="3d")
    parser.add_argument("--map-mode", choices=("voxel", "continuous"), default=None,
                        help="3d map representation (default continuous; voxel selects the legacy voxel grid)")
    parser.add_argument("--scene", default=str(Path(__file__).with_name("scenarios") / "urban_demo.json"))
    parser.add_argument("--coordinates", choices=("local", "wgs84"), default="wgs84")
    parser.add_argument("--voxel-size", type=float, default=1.)
    parser.add_argument("--max-altitude", type=float, default=20.)
    parser.add_argument("--drones", type=int, default=5)
    parser.add_argument("--queue-limit", type=int, default=32)
    parser.add_argument("--max-wait", type=int, default=120)
    parser.add_argument("--hz", type=float, default=2.)
    parser.add_argument("--solver", default="python")
    parser.add_argument("--fleet-planner", default="space_time_astar")
    parser.add_argument("--admission-policy", default="hysteresis")
    parser.add_argument("--trajectory", default="linear",
                        help="trajectory smoother name (default linear; supported in 3d voxel and continuous map modes)")
    parser.add_argument("--dynamics", default="none",
                        help="dynamics model name (default none; supported in 3d voxel and continuous map modes)")
    parser.add_argument("--dynamics-max-speed", type=float, default=2.0,
                        help="dynamics max speed in m/s (default 2.0; used when --dynamics is not none)")
    parser.add_argument("--dynamics-max-acceleration", type=float, default=4.0,
                        help="dynamics max acceleration in m/s^2 (default 4.0; used when --dynamics is not none)")
    parser.add_argument("--collision-model", choices=("voxel", "continuous"), default="voxel")
    parser.add_argument("--resource-model", default="none",
                        help="resource model name (default none; basic enables payload/battery limits in 3d mode)")
    parser.add_argument("--resource-payload-capacity-kg", type=float, default=5.0)
    parser.add_argument("--resource-battery-capacity-wh", type=float, default=500.0)
    parser.add_argument("--resource-energy-per-meter-wh", type=float, default=1.0)
    parser.add_argument("--resource-payload-energy-factor", type=float, default=0.1)
    parser.add_argument("--resource-battery-reserve-fraction", type=float, default=0.1)
    parser.add_argument("--resource-idle-recharge-wh-per-tick", type=float, default=2.0)
    parser.add_argument("--drone-profiles-file", default=None,
                        help="JSON file with one per-drone resource profile object per drone "
                             "(continuous map mode with an enabled resource model; missing fields "
                             "inherit the --resource-* defaults)")
    parser.add_argument("--facility-model", choices=("none", "basic"), default="none",
                        help="pad/charger facility model (default none; basic enables home pads, "
                             "occupancy and charging in continuous 3d mode)")
    parser.add_argument("--pad-capacity", type=int, default=1,
                        help="default number of occupancy slots for scene pads that do not "
                             "specify their own capacity (continuous facility modes; default 1)")
    parser.add_argument("--emergency-model", choices=("none", "basic"), default="none",
                        help="low-battery emergency return/alternate-landing model "
                             "(default none; basic requires continuous 3d, an enabled "
                             "--resource-model and --facility-model basic)")
    parser.add_argument("--pricing-model", default="manual",
                        help="order pricing model name (default manual; ride_hailing computes rewards in 3d mode)")
    parser.add_argument("--pricing-base-fare", type=float, default=5.0)
    parser.add_argument("--pricing-per-meter", type=float, default=0.2)
    parser.add_argument("--pricing-weight-fee-per-kg", type=float, default=2.0)
    parser.add_argument("--pricing-priority-surcharge", type=float, default=0.2)
    parser.add_argument("--settlement-model", choices=("none", "basic"), default="none",
                        help="per-order cost settlement model (default none; basic is "
                             "supported only in continuous 3d mode)")
    parser.add_argument("--settlement-energy-per-meter", type=float,
                        default=DEFAULT_SETTLEMENT_RATES["energy_per_meter"],
                        help="basic settlement energy cost per metre flown "
                             f"(default {DEFAULT_SETTLEMENT_RATES['energy_per_meter']}; "
                             "continuous only)")
    parser.add_argument("--settlement-battery-depreciation-per-meter", type=float,
                        default=DEFAULT_SETTLEMENT_RATES[
                            "battery_depreciation_per_meter"],
                        help="basic settlement battery depreciation per metre flown "
                             f"(default {DEFAULT_SETTLEMENT_RATES['battery_depreciation_per_meter']}; "
                             "continuous only)")
    parser.add_argument("--settlement-charging-fee-per-order", type=float,
                        default=DEFAULT_SETTLEMENT_RATES["charging_fee_per_order"],
                        help="basic settlement charging fee per completed order "
                             f"(default {DEFAULT_SETTLEMENT_RATES['charging_fee_per_order']}; "
                             "continuous only)")
    parser.add_argument("--settlement-maintenance-fee-per-order", type=float,
                        default=DEFAULT_SETTLEMENT_RATES["maintenance_fee_per_order"],
                        help="basic settlement maintenance fee per completed order "
                             f"(default {DEFAULT_SETTLEMENT_RATES['maintenance_fee_per_order']}; "
                             "continuous only)")
    parser.add_argument("--settlement-pad-fee-per-order", type=float,
                        default=DEFAULT_SETTLEMENT_RATES["pad_fee_per_order"],
                        help="basic settlement pad/vertiport fee per completed order "
                             f"(default {DEFAULT_SETTLEMENT_RATES['pad_fee_per_order']}; "
                             "continuous only)")
    parser.add_argument("--settlement-insurance-fee-per-order", type=float,
                        default=DEFAULT_SETTLEMENT_RATES["insurance_fee_per_order"],
                        help="basic settlement insurance fee per completed order "
                             f"(default {DEFAULT_SETTLEMENT_RATES['insurance_fee_per_order']}; "
                             "continuous only)")
    parser.add_argument("--settlement-labor-fee-per-order", type=float,
                        default=DEFAULT_SETTLEMENT_RATES["labor_fee_per_order"],
                        help="basic settlement labor/monitoring fee per completed order "
                             f"(default {DEFAULT_SETTLEMENT_RATES['labor_fee_per_order']}; "
                             "continuous only)")
    parser.add_argument("--settlement-commission-rate", type=float,
                        default=DEFAULT_SETTLEMENT_RATES["commission_rate"],
                        help="basic settlement platform commission as a fraction of "
                             "recognised reward in [0, 1] "
                             f"(default {DEFAULT_SETTLEMENT_RATES['commission_rate']}; "
                             "continuous only)")
    parser.add_argument("--tick-seconds", type=float, default=1.0,
                        help="continuous engine tick length in seconds (default 1.0)")
    parser.add_argument("--max-speed", type=float, default=2.0,
                        help="continuous engine maximum speed in m/s (default 2.0)")
    parser.add_argument("--planner-sample-count", type=int, default=384,
                        help="continuous planner free-space sample count (default 384)")
    parser.add_argument("--planner-seed", type=int, default=0,
                        help="continuous planner deterministic seed (default 0)")
    parser.add_argument("--planning-horizon", type=int, default=None,
                        help="optional continuous fleet planning horizon in ticks")
    parser.add_argument("--plugin-module", action="append", default=[],
                        help="import a module before building the session server")
    args = parser.parse_args()
    map_mode = args.map_mode or ("continuous" if args.mode == "3d" else "voxel")
    if map_mode == "continuous" and args.mode != "3d":
        parser.error("--map-mode continuous requires --mode 3d")
    if args.facility_model != "none" and map_mode != "continuous":
        parser.error("--facility-model requires --map-mode continuous")
    if args.pad_capacity != 1 and map_mode != "continuous":
        parser.error("--pad-capacity requires --map-mode continuous")
    if args.pad_capacity < 1:
        parser.error("--pad-capacity must be a positive integer")
    if args.emergency_model != "none" and map_mode != "continuous":
        parser.error("--emergency-model requires --map-mode continuous")
    if args.emergency_model == "basic":
        if args.resource_model == "none":
            parser.error(
                "--emergency-model basic requires --resource-model other than none")
        if args.facility_model != "basic":
            parser.error(
                "--emergency-model basic requires --facility-model basic")
    settlement_flags = {
        "energy_per_meter": "--settlement-energy-per-meter",
        "battery_depreciation_per_meter":
            "--settlement-battery-depreciation-per-meter",
        "charging_fee_per_order": "--settlement-charging-fee-per-order",
        "maintenance_fee_per_order": "--settlement-maintenance-fee-per-order",
        "pad_fee_per_order": "--settlement-pad-fee-per-order",
        "insurance_fee_per_order": "--settlement-insurance-fee-per-order",
        "labor_fee_per_order": "--settlement-labor-fee-per-order",
        "commission_rate": "--settlement-commission-rate",
    }
    try:
        settlement_settings = validate_settlement_rates(
            **{rate_name: getattr(args, "settlement_" + rate_name)
               for rate_name in SETTLEMENT_RATE_NAMES})
    except ValueError as exc:
        parser.error(str(exc))
    if map_mode != "continuous":
        if args.settlement_model != "none":
            parser.error("--settlement-model requires --map-mode continuous")
        for rate_name in SETTLEMENT_RATE_NAMES:
            if settlement_settings[rate_name] != \
                    DEFAULT_SETTLEMENT_RATES[rate_name]:
                parser.error(
                    f"{settlement_flags[rate_name]} requires --map-mode "
                    "continuous")
    drone_profiles = None
    if args.drone_profiles_file is not None:
        if map_mode != "continuous":
            parser.error(
                "--drone-profiles-file requires --map-mode continuous")
        if args.resource_model == "none":
            parser.error(
                "--drone-profiles-file requires --resource-model other than none")
        try:
            drone_profiles = load_drone_profiles(args.drone_profiles_file)
        except ValueError as exc:
            parser.error(str(exc))
    for module in args.plugin_module:
        importlib.import_module(module)
    scene = None
    if args.scene:
        scene = load_scene(args.scene, args.coordinates)
    server_options = dict(
        host=args.host, port=args.port, urban_scene=scene, mode=args.mode, map_mode=map_mode, clock_hz=args.hz,
        max_altitude_m=args.max_altitude,
        fleet_planner=args.fleet_planner, admission_policy=args.admission_policy,
        trajectory=args.trajectory, dynamics=args.dynamics,
        dynamics_max_speed_m_s=args.dynamics_max_speed,
        dynamics_max_acceleration_m_s2=args.dynamics_max_acceleration,
        collision_model=args.collision_model,
        resource_model=args.resource_model,
        resource_payload_capacity_kg=args.resource_payload_capacity_kg,
        resource_battery_capacity_wh=args.resource_battery_capacity_wh,
        resource_energy_per_meter_wh=args.resource_energy_per_meter_wh,
        resource_payload_energy_factor=args.resource_payload_energy_factor,
        resource_battery_reserve_fraction=args.resource_battery_reserve_fraction,
        resource_idle_recharge_wh_per_tick=args.resource_idle_recharge_wh_per_tick,
        drone_profiles=drone_profiles,
        facility_model=args.facility_model,
        pad_capacity=args.pad_capacity,
        emergency_model=args.emergency_model,
        pricing_model=args.pricing_model,
        pricing_base_fare=args.pricing_base_fare,
        pricing_per_meter=args.pricing_per_meter,
        pricing_weight_fee_per_kg=args.pricing_weight_fee_per_kg,
        pricing_priority_surcharge=args.pricing_priority_surcharge,
        settlement_model=args.settlement_model,
        settlement_energy_per_meter=settlement_settings["energy_per_meter"],
        settlement_battery_depreciation_per_meter=settlement_settings[
            "battery_depreciation_per_meter"],
        settlement_charging_fee_per_order=settlement_settings[
            "charging_fee_per_order"],
        settlement_maintenance_fee_per_order=settlement_settings[
            "maintenance_fee_per_order"],
        settlement_pad_fee_per_order=settlement_settings["pad_fee_per_order"],
        settlement_insurance_fee_per_order=settlement_settings[
            "insurance_fee_per_order"],
        settlement_labor_fee_per_order=settlement_settings[
            "labor_fee_per_order"],
        settlement_commission_rate=settlement_settings["commission_rate"],
        tick_seconds=args.tick_seconds, max_speed_m_s=args.max_speed,
        planner_sample_count=args.planner_sample_count, planner_seed=args.planner_seed,
        planning_horizon=args.planning_horizon)
    if map_mode == "voxel":
        server_options["voxel_size_m"] = args.voxel_size
    server = create_server(SimulationConfig(drone_count=args.drones, queue_limit=args.queue_limit, max_wait=args.max_wait, solver=args.solver),
        **server_options)
    print(f"Serving paused {args.mode} session on http://{args.host}:{server.server_port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
