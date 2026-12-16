"""Run the simulation or replay a fixed grid, fleet and request stream."""

from __future__ import annotations

import argparse
import importlib
import json
from pathlib import Path

from .grid import Grid
from .models import Position, SimulationConfig, Task, validate_reward
from .simulation import run_simulation, save_json
from .visualize import render_html, render_svg


def _position(value: list[int]) -> Position:
    if not isinstance(value, list) or len(value) != 2 or any(type(n) is not int for n in value):
        raise ValueError("Positions must be integer pairs [x, y]")
    return tuple(value)


def _load_scenario(path: Path) -> tuple[dict, dict]:
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    from .cityjson import is_cityjson_data

    if is_cityjson_data(data) or (
        isinstance(data, dict) and all(key in data for key in ("width", "height", "buildings"))
    ):
        raise ValueError(
            "CityJSON and UrbanScene files describe 3D urban scenes; "
            "load them with run_session_server.py --scene <file>, not the 2D --scenario option"
        )
    layout = data["grid"]
    width, height = layout["width"], layout["height"]
    if any(type(n) is not int or n < 1 for n in (width, height)):
        raise ValueError("Grid dimensions must be positive integers")
    obstacles = {_position(p) for p in layout.get("obstacles", [])}
    grid = Grid(width, height, obstacles)
    if any(not grid.contains(p) for p in obstacles):
        raise ValueError("Obstacle outside grid")
    starts = [_position(p) for p in data["starts"]]
    requests = []
    for r in data["requests"]:
        if type(r["task_id"]) is not int or type(r["arrival_time"]) is not int:
            raise ValueError("Request IDs and arrival times must be integers")
        requests.append(Task(r["task_id"], r["arrival_time"], _position(r["origin"]),
                             _position(r["destination"]), reward=validate_reward(r.get("reward", 0.0))))
    config = dict(data.get("config", {}))
    config.update(width=width, height=height, drone_count=len(starts))
    return config, dict(grid=grid, starts=starts, requests=requests)


def _scenario(result: dict) -> dict:
    return {
        "grid": result["grid"],
        "config": result["config"],
        "starts": [d["trail"][0] for d in result["drones"]],
        "requests": [
            {k: t[k] for k in ("task_id", "arrival_time", "origin", "destination")}
            for t in result["tasks"]
        ],
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Centralized task dispatch and conflict-aware grid routing demo")
    options = parser.add_argument_group("simulation", argument_default=argparse.SUPPRESS)
    options.add_argument("--width", type=int)
    options.add_argument("--height", type=int)
    options.add_argument("--drones", dest="drone_count", type=int)
    options.add_argument("--ticks", type=int)
    options.add_argument("--arrival-rate", type=float, help="request arrival probability per tick")
    options.add_argument("--seed", type=int)
    options.add_argument("--solver")
    options.add_argument("--queue-limit", type=int, help="pause admission at this queue size")
    options.add_argument("--resume-at", type=int, help="resume admission at or below this queue size")
    options.add_argument("--max-wait", type=int, help="expire unassigned requests after this many ticks")
    options.add_argument("--planning-horizon", type=int)
    options.add_argument("--reuse-routes", action=argparse.BooleanOptionalAction)
    options.add_argument("--yield-idle", action=argparse.BooleanOptionalAction)
    parser.add_argument("--scenario", type=Path, help="replay fixed starts and requests from JSON")
    parser.add_argument("--export-scenario", type=Path, help="save observed demand and initial conditions")
    parser.add_argument("--output", type=Path, default=Path("outputs"))
    parser.add_argument("--plugin-module", action="append", default=[],
                        help="import a module before running, e.g. to register policies")
    overrides = vars(parser.parse_args(argv))
    output = overrides.pop("output")
    source = overrides.pop("scenario")
    export = overrides.pop("export_scenario")
    plugin_modules = overrides.pop("plugin_module", [])
    for module in plugin_modules:
        importlib.import_module(module)
    try:
        config, inputs = _load_scenario(source) if source else ({}, {})
        if source and overrides.keys() & {"width", "height", "drone_count", "arrival_rate", "seed"}:
            parser.error("A scenario fixes the grid, drone starts and arrival stream")
        config.update(overrides)
        result = run_simulation(SimulationConfig(**config), **inputs)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as exc:
        parser.error(str(exc))
    if export:
        save_json(_scenario(result), export)
        print(f"Wrote {export}")
    save_json(result, output / "simulation_result.json")
    render_svg(result, output / "simulation_result.svg")
    render_html(result, output / "simulation_result.html")
    print(json.dumps(result["summary"], indent=2))
    print(f"\nWrote {output / 'simulation_result.json'}")
    print(f"Wrote {output / 'simulation_result.svg'}")
    print(f"Wrote {output / 'simulation_result.html'}")


if __name__ == "__main__":
    main()
