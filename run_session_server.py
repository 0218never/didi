from __future__ import annotations
import argparse
import importlib
import json
from pathlib import Path
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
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


def main() -> None:
    parser = argparse.ArgumentParser(description="Run a drone swarm session HTTP server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--mode", choices=("2d", "3d"), default="3d")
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
    parser.add_argument("--trajectory", default="linear")
    parser.add_argument("--dynamics", default="none")
    parser.add_argument("--dynamics-max-speed", type=float, default=2.0)
    parser.add_argument("--dynamics-max-acceleration", type=float, default=4.0)
    parser.add_argument("--collision-model", choices=("voxel", "continuous"), default="voxel")
    parser.add_argument("--resource-model", default="none",
                        help="resource model name (default none; basic enables payload/battery limits in 3d mode)")
    parser.add_argument("--resource-payload-capacity-kg", type=float, default=5.0)
    parser.add_argument("--resource-battery-capacity-wh", type=float, default=500.0)
    parser.add_argument("--resource-energy-per-meter-wh", type=float, default=1.0)
    parser.add_argument("--resource-payload-energy-factor", type=float, default=0.1)
    parser.add_argument("--resource-battery-reserve-fraction", type=float, default=0.1)
    parser.add_argument("--resource-idle-recharge-wh-per-tick", type=float, default=2.0)
    parser.add_argument("--pricing-model", default="manual",
                        help="order pricing model name (default manual; ride_hailing computes rewards in 3d mode)")
    parser.add_argument("--pricing-base-fare", type=float, default=5.0)
    parser.add_argument("--pricing-per-meter", type=float, default=0.2)
    parser.add_argument("--pricing-weight-fee-per-kg", type=float, default=2.0)
    parser.add_argument("--pricing-priority-surcharge", type=float, default=0.2)
    parser.add_argument("--plugin-module", action="append", default=[],
                        help="import a module before building the session server")
    args = parser.parse_args()
    for module in args.plugin_module:
        importlib.import_module(module)
    scene = None
    if args.scene:
        scene = load_scene(args.scene, args.coordinates)
    server = create_server(SimulationConfig(drone_count=args.drones, queue_limit=args.queue_limit, max_wait=args.max_wait, solver=args.solver),
        host=args.host, port=args.port, urban_scene=scene, mode=args.mode, clock_hz=args.hz,
        voxel_size_m=args.voxel_size, max_altitude_m=args.max_altitude,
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
        pricing_model=args.pricing_model,
        pricing_base_fare=args.pricing_base_fare,
        pricing_per_meter=args.pricing_per_meter,
        pricing_weight_fee_per_kg=args.pricing_weight_fee_per_kg,
        pricing_priority_surcharge=args.pricing_priority_surcharge)
    print(f"Serving paused {args.mode} session on http://{args.host}:{server.server_port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
