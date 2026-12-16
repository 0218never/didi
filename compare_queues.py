"""Compare queue caps against a single recorded peak demand stream."""

import json
from pathlib import Path

from drone_swarm_sim.main import _load_scenario, SimulationConfig, run_simulation

ROOT = Path(__file__).resolve().parent
SOURCE = "scenarios/peak.json"
CAPS = (0, 5, 10, 15, 20, 25, 30, 32, 40, 60)


def compare():
    config, inputs = _load_scenario(ROOT / SOURCE)
    arrivals = [(r.task_id, r.arrival_time, r.origin, r.destination) for r in inputs["requests"]]
    rows = []
    for cap in CAPS:
        settings = SimulationConfig(**(config | dict(queue_limit=cap, resume_at=None)))
        result = run_simulation(settings, **inputs)
        observed = [(r["task_id"], r["arrival_time"], r["origin"], r["destination"])
                    for r in result["tasks"]]
        if arrivals != observed:
            raise ValueError(f"Arrival stream changed for cap {cap}")
        row = result["summary"]
        row["remaining"] = row["waiting_tasks"] + row["in_service_tasks"]
        if sum(row[k] for k in ("remaining", "completed_tasks", "rejected_tasks", "expired_tasks")) != len(arrivals):
            raise ValueError(f"Inconsistent counts for cap {cap}")
        rows.append(row)
    return {"scenario": SOURCE, "arrivals": len(arrivals), "drones": config["drone_count"],
            "ticks": config["ticks"], "default_cap": 2 * config["drone_count"], "results": rows}


def render(report):
    points, table = [], []
    default = report["default_cap"]
    rows = report["results"]
    # Scale the chart to the range of observed completions.
    low = (min(r["completed_tasks"] for r in rows) - 1) // 10 * 10
    high = (max(r["completed_tasks"] for r in rows) // 10 + 1) * 10
    right = (max(r["p95_pickup_response_time"] for r in rows) // 20 + 1) * 20

    def x(n):
        return 68 + 810 * n / right

    def y(n):
        return 295 - 250 * (n - low) / (high - low)

    for n in range(low, high + 1, 10):
        points.append(f'<path d="M68 {y(n)}H878" stroke="#dae4ed"/>'
                      f'<text x="49" y="{y(n)+5}" text-anchor="end">{n}</text>')
    for n in range(0, right + 1, 20):
        points.append(f'<text x="{x(n)}" y="317" text-anchor="middle">{n}</text>')
    for r in rows:
        cap = r["queue_limit"]
        label = f"{cap} default" if cap == default else cap or "Uncapped"
        color = "#1a5bb8" if cap == default else "#b44212" if not cap else "#057968"
        p95, done = r["p95_pickup_response_time"], r["completed_tasks"]
        offset = -14 if cap in (25, 40, 0) else 24
        points.append(f'<a href="#cap-{cap}"><title>{label} · {done} completed · P95 {p95} ticks</title>'
                      f'<circle cx="{x(p95)}" cy="{y(done)}" r="7" fill="{color}"/>'
                      f'<text x="{x(p95)}" y="{y(done)+offset}" fill="{color}" text-anchor="middle"'
                      f' font-weight="700">{label}</text></a>')
        table.append(f'<tr id="cap-{cap}"><th style="color:{color}">{label}</th>'
                     f'<td>{done}</td><td>{r["peak_queue"]}</td><td>{r["rejected_tasks"]}</td>'
                     f'<td>{r["remaining"]}</td><td>{p95}</td><td>{r["path_efficiency"]:.2%}</td>'
                     f'<td>{r["trajectory_conflicts"]}</td></tr>')
    return f"""<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Peak demand · Queue comparison</title>
<style>
body{{background:#f1f5f8;color:#17334b;font:15px/1.5 system-ui;margin:18px auto;max-width:980px;padding:0 14px}}
h1{{margin:0;font-size:28px}}p{{margin:8px 0 14px}}a{{color:#1a5bb8}}
section{{padding:16px;background:white;border-radius:14px;margin:16px 0;overflow:auto}}
svg{{width:100%;min-width:680px;display:block;fill:#435a70;font-size:14px}}
a:hover circle{{stroke:#183952;stroke-width:3}}
table{{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums;white-space:nowrap}}
th,td{{text-align:right;padding:7px 10px;border-bottom:1px solid #e3ebf2}}
th:first-child{{text-align:left}}thead{{background:#edf3fa}}tr:target,tr:hover{{background:#fff0cf}}
</style>
<h1>How queue limits affect peak service</h1>
<p>{report["drones"]} drones · {report["ticks"]} ticks · {report["arrivals"]} identical arrivals in each run</p>
<a href="peak/simulation_result.html">Replay the default cap of {default}</a> &nbsp; / &nbsp;
<a href="unbounded/simulation_result.html">Replay without a cap</a>
<section>
<svg viewBox="0 0 930 355" aria-label="Completed tasks by pickup response time">
<text x="12" y="20">Completed tasks ↑</text>
{"".join(points)}
<text x="473" y="347" text-anchor="middle">Pickup P95 (ticks)</text>
</svg>
Each label shows the queue cap. Select a point to highlight its row. Admission resumes when the queue falls to half the cap, rounded down.
</section>
<section>
<table><thead><tr><th>Queue cap</th><th>Completed</th><th>Peak queue</th><th>Rejected</th><th>Remaining</th>
<th>P95 (ticks)</th><th>Efficiency</th><th>Conflicts</th></tr></thead>
<tbody>{"".join(table)}</tbody></table>
</section>
<p>Pickup P95 covers all requests picked up by the end of the run. A lower value can reflect more rejections.
Remaining requests are queued or in service. Efficiency compares shortest and actual travel distances for completed requests.</p>
</html>"""


if __name__ == "__main__":
    report = compare()
    output = ROOT / "outputs"
    output.mkdir(exist_ok=True)
    (output / "queue_comparison.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    (output / "queue_comparison.html").write_text(render(report), encoding="utf-8")
    print(f"Verified {report['arrivals']} arrivals in each of {len(CAPS)} runs.")

