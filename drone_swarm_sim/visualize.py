"""Dependency-free SVG dashboard for map, routes, and evaluation metrics."""

from __future__ import annotations

import json
from html import escape
from pathlib import Path
from typing import Any

COLORS = ["#2563eb", "#e11d48", "#059669", "#9333ea", "#ea580c", "#0891b2", "#4d7c0f"]


def render_svg(result: dict[str, Any], path: Path) -> None:
    grid = result["grid"]
    summary = result["summary"]
    cell, left, top = 30, 44, 104
    map_w, map_h = grid["width"] * cell, grid["height"] * cell
    width = max(1140, left + map_w + 400)
    chart_y = top + max(map_h, 6 * 74) + 42
    height = chart_y + 180
    elements: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        '<style>text{font-family:Segoe UI,Arial,sans-serif;fill:#0f172a}.muted{fill:#64748b}.small{font-size:12px}.gridline{stroke:#cbd5e1;stroke-width:1}</style>',
        '<text x="36" y="42" font-size="26" font-weight="700">Drone swarm simulation results</text>',
        f'<text x="38" y="68" class="muted" font-size="14">{grid["width"]} × {grid["height"]} grid · {result["config"]["ticks"]} ticks · seed {result["config"]["seed"]}</text>',
    ]
    obstacles = {tuple(pos) for pos in grid["obstacles"]}
    elements.append(f'<rect x="{left}" y="{top}" width="{map_w}" height="{map_h}" rx="6" fill="#fff" stroke="#94a3b8"/>')
    for x in range(grid["width"] + 1):
        px = left + x * cell
        elements.append(f'<line x1="{px}" y1="{top}" x2="{px}" y2="{top + map_h}" class="gridline"/>')
    for y in range(grid["height"] + 1):
        py = top + y * cell
        elements.append(f'<line x1="{left}" y1="{py}" x2="{left + map_w}" y2="{py}" class="gridline"/>')
    for x, y in obstacles:
        elements.append(f'<rect x="{left+x*cell+1}" y="{top+y*cell+1}" width="{cell-2}" height="{cell-2}" fill="#334155"/>')
    for drone in result["drones"]:
        trail = drone["trail"]
        color = COLORS[drone["drone_id"] % len(COLORS)]
        points = " ".join(f"{left+x*cell+cell/2:.1f},{top+y*cell+cell/2:.1f}" for x, y in trail)
        if points:
            elements.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="3" stroke-opacity="0.48" stroke-linecap="round" stroke-linejoin="round"/>')
            sx, sy = trail[0]
            fx, fy = trail[-1]
            elements.append(f'<circle cx="{left+sx*cell+cell/2}" cy="{top+sy*cell+cell/2}" r="7" fill="{color}" stroke="white" stroke-width="2"/>')
            elements.append(f'<circle cx="{left+fx*cell+cell/2}" cy="{top+fy*cell+cell/2}" r="6" fill="white" stroke="{color}" stroke-width="3"/>')
            elements.append(f'<text x="{left+sx*cell+8}" y="{top+sy*cell+5}" font-size="10" font-weight="700" fill="{color}">D{drone["drone_id"]}</text>')
    panel_x = left + map_w + 42
    panel_w = width - panel_x - 38
    metrics = [
        ("Completion rate", f'{summary["completion_rate"]:.1%}'),
        ("Completed / requests", f'{summary["completed_tasks"]} / {summary["generated_tasks"]}'),
        ("Mean pickup response", _format(summary["mean_pickup_response_time"], " ticks")),
        ("Path efficiency", _format_percent(summary["path_efficiency"])),
        ("Route planning failures", str(summary["route_planning_failures"])),
        ("Trajectory conflicts", str(summary["trajectory_conflicts"])),
    ]
    card_h = 64
    for i, (label, value) in enumerate(metrics):
        y = top + i * (card_h + 10)
        elements.extend([
            f'<rect x="{panel_x}" y="{y}" width="{panel_w}" height="{card_h}" rx="10" fill="white" stroke="#e2e8f0"/>',
            f'<text x="{panel_x+16}" y="{y+25}" class="muted" font-size="13">{escape(label)}</text>',
            f'<text x="{panel_x+16}" y="{y+50}" font-size="20" font-weight="700">{escape(value)}</text>',
        ])
    chart_x, chart_w, chart_h = 54, width - 110, 126
    elements.append(f'<text x="{chart_x}" y="{chart_y}" font-size="17" font-weight="700">Requests and completed tasks over time</text>')
    elements.append(f'<line x1="{chart_x}" y1="{chart_y+chart_h}" x2="{chart_x+chart_w}" y2="{chart_y+chart_h}" stroke="#94a3b8"/>')
    timeline = result["timeline"]
    max_count = max([1] + [entry["arrived"] for entry in timeline])
    denom = max(1, len(timeline) - 1)
    for key, color, label in (("arrived", "#94a3b8", "arrived"), ("completed", "#2563eb", "completed")):
        pts = []
        for i, entry in enumerate(timeline):
            x = chart_x + i / denom * chart_w
            y = chart_y + chart_h - entry[key] / max_count * (chart_h - 38)
            pts.append(f"{x:.1f},{y:.1f}")
        elements.append(f'<polyline points="{" ".join(pts)}" fill="none" stroke="{color}" stroke-width="2.5"/>')
        legend_x = chart_x + (0 if key == "arrived" else 110)
        elements.append(f'<line x1="{legend_x}" y1="{chart_y+20}" x2="{legend_x+24}" y2="{chart_y+20}" stroke="{color}" stroke-width="3"/><text x="{legend_x+30}" y="{chart_y+24}" class="small">{label}</text>')
    elements.append('<text x="36" y="{}" class="muted small">Path efficiency = shortest obstacle-aware distance ÷ actual distance for completed tasks only. Dots mark start and final drone positions.</text>'.format(height - 22))
    elements.append("</svg>")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(elements), encoding="utf-8")


def _format(value: float | None, suffix: str = "") -> str:
    return "n/a" if value is None else f"{value:.2f}{suffix}"


def _format_percent(value: float | None) -> str:
    return "n/a" if value is None else f"{value:.1%}"


def render_html(result: dict[str, Any], path: Path) -> None:
    """Write an offline replay. Keep embedded JSON inside its script element."""
    template = Path(__file__).with_name("replay.html").read_text(encoding="utf-8")
    data = json.dumps(result, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(template.replace("__RESULT__", data), encoding="utf-8")

