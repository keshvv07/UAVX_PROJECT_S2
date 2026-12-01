"""Stage 2 report tables and figures from batch.py results (model-in-the-loop or Gazebo runs).

    python3 tools/report_tables.py RESULTS.jsonl [MORE.jsonl ...] --out report_out

Writes report_out/report_tables.md with
  * section 9.2  scenario table (ID, description, PoIs, UAVs, R_COMM, disturbances, seeds)
  * section 10   official metrics, baseline vs under disturbance, mean +- std over runs,
                 with the scenario IDs each column is drawn from
  * section 7    per disturbance type: detection, recovery and impact
  * section 7.3  performance vs number of simultaneous UAV failures (+ figure)
  * R_COMM sweep (the evaluators change R_COMM)
and figures robustness_failures.png, connectivity_<run>.png, coverage_<run>.png.

Every number names the scenario rows it comes from; runs whose harness exited non-zero
are listed and left out. Completion time is "n/a" unless every PoI of a run was completed.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "model_loop"))
from batch import SCENARIOS  # noqa: E402

DESCRIPTIONS = {}
for line in (sys.modules["batch"].__doc__ or "").splitlines():
    parts = line.strip().split(None, 1)
    if len(parts) == 2 and parts[0] in SCENARIOS:
        DESCRIPTIONS[parts[0]] = parts[1].strip()
BASELINES = {"B0-organizer", "S0-spare", "G0-baseline"}
SWEEP = {"G8-rcomm60", "G9-rcomm150"}


def load(paths):
    rows = []
    for path in paths:
        base = os.path.dirname(os.path.abspath(path))
        with open(path, encoding="utf-8") as fh:
            for line in fh:
                if line.strip():
                    r = json.loads(line)
                    r["_dir"] = os.path.join(base, os.path.basename(str(r.get("log", ""))))
                    rows.append(r)
    return rows


def num(v):
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else None


def ms(values, fmt="{:.1f}", scale=1.0):
    vals = [num(v) * scale for v in values if num(v) is not None]
    if not vals:
        return "n/a"
    if len(vals) == 1:
        return fmt.format(vals[0]) + " (n=1)"
    return f"{fmt.format(statistics.mean(vals))} ± {fmt.format(statistics.stdev(vals))} (n={len(vals)})"


def mean_list(v):
    vals = [num(x) for x in (v or []) if num(x) is not None]
    return statistics.mean(vals) if vals else None


def scenario_table(rows):
    out = ["| ID | Description | PoIs | UAVs | R_COMM (m) | Disturbances (mission time) | Seeds |",
           "|---|---|---|---|---|---|---|"]
    for sid in [s for s in SCENARIOS if any(r["scenario"] == s for r in rows)]:
        rs = [r for r in rows if r["scenario"] == sid]
        dist = "; ".join(f"{d['type']}@{d['mission_t']:.0f} s"
                         + (f"→{d['target']}" if d.get("target") not in (None, "*") else "")
                         for d in SCENARIOS[sid]["disturb"]) or "none"
        pois = sorted({r.get("pois_total") for r in rs if r.get("pois_total")})
        out.append(f"| {sid} | {DESCRIPTIONS.get(sid, '')} | {'/'.join(map(str, pois)) or '-'} | {rs[0].get('fleet')} | "
                   f"{rs[0].get('r_comm_m', 100):.0f} | {dist} | {', '.join(str(r['seed']) for r in rs)} |")
    return out


def metrics_table(rows, family):
    base = [r for r in rows if r["scenario"] in BASELINES and r["scenario_file"] == family]
    dist = [r for r in rows if r["scenario"] not in BASELINES | SWEEP and r["scenario_file"] == family]
    if not base and not dist:
        return []

    def done_time(r):
        return r.get("completion_time_s") if r.get("pois_completed") == r.get("pois_total") else None

    def col(rs, f):
        return f(rs)

    spec = [
        ("Mission", "Completion rate (%)", lambda rs: ms([r.get("completion_rate") for r in rs], scale=100)),
        ("Mission", "Completion time (s)", lambda rs: ms([done_time(r) for r in rs])
         if any(done_time(r) is not None for r in rs) else "n/a (not every PoI completed)"),
        ("Mission", "Priority-weighted mission score", lambda rs: ms([r.get("priority_score") for r in rs], "{:.3f}")),
        ("Communication", "Packet delivery ratio, addressed hop (%)",
         lambda rs: ms([r.get("addressed_hop_pdr") for r in rs], "{:.2f}", 100)),
        ("Communication", "Latency per hop (ms)", lambda rs: ms([r.get("per_hop_latency_ms") for r in rs], "{:.2f}")),
        ("Communication", "PoI report latency, max (s)", lambda rs: ms([r.get("report_latency_max_s") for r in rs], "{:.2f}")),
        ("Communication", "Connectivity availability (%)",
         lambda rs: ms([r.get("connectivity_availability") for r in rs], "{:.1f}", 100)),
        ("Communication", "Communication downtime, all UAVs (s)", lambda rs: ms([r.get("downtime_s_total") for r in rs])),
        ("Autonomy", "Relay reallocations (count)", lambda rs: ms([r.get("relay_reallocations") for r in rs])),
        ("Autonomy", "Recovery time to productive work (s)",
         lambda rs: ms([mean_list(r.get("recovery_to_work_s")) for r in rs])),
        ("Autonomy", "Network reconfiguration: task E2E delivery (%)",
         lambda rs: ms([r.get("task_e2e_delivery") for r in rs], "{:.1f}", 100)),
        ("Robustness", "PoIs completed after disturbance", lambda rs: ms([r.get("pois_completed") for r in rs])),
        ("Safety", "Collision count", lambda rs: ms([r.get("collisions") for r in rs], "{:.0f}")),
        ("Safety", "Min. inter-UAV separation in flight (m)",
         lambda rs: ms([r.get("min_separation_in_flight_m") for r in rs], "{:.1f}")),
        ("Safety", "Aircraft out of charge (count)",
         lambda rs: ms([len(r.get("battery_depleted") or []) for r in rs], "{:.1f}")),
        ("Safety", "Geofence violations (count)", lambda rs: ms([r.get("geofence_violations") for r in rs], "{:.0f}")),
        ("Safety", "Min landing battery (%)", lambda rs: ms([r.get("min_landing_battery_pct") for r in rs])),
    ]
    ids_b = ", ".join(sorted({r["scenario"] for r in base})) or "-"
    ids_d = ", ".join(sorted({r["scenario"] for r in dist})) or "-"
    out = [f"| Category | Performance metric | Baseline ({ids_b}) | Under disturbance ({ids_d}) |",
           "|---|---|---|---|"]
    for cat, name, f in spec:
        out.append(f"| {cat} | {name} | {col(base, f) if base else 'n/a'} | {col(dist, f) if dist else 'n/a'} |")
    return out


def disturbance_table(rows, family):
    base = {r["seed"]: r for r in rows if r["scenario"] in BASELINES and r["scenario_file"] == family
            and r["scenario"] != "B0-organizer"}
    out = ["| Disturbance | Scenario | Detection (s) | Recovery (s) | Δ completion vs baseline (%) | Runs |",
           "|---|---|---|---|---|---|"]
    for sid in [s for s in SCENARIOS if SCENARIOS[s]["scenario"] == family and s not in BASELINES | SWEEP]:
        rs = [r for r in rows if r["scenario"] == sid]
        if not rs:
            continue
        det, rec, delta = [], [], []
        for r in rs:
            for d in r.get("disturbances") or []:
                det.append(num(d.get("detection_s")) if num(d.get("detection_s")) is not None else num(d.get("assign_s")))
                rec.append(num(d.get("recovery_s")) if num(d.get("recovery_s")) is not None
                           else num(d.get("route_recovery_s")) if num(d.get("route_recovery_s")) is not None
                           else num(d.get("completed_s")))
            b = base.get(r["seed"])
            if b and num(b.get("completion_rate")) and num(r.get("completion_rate")) is not None:
                delta.append(100.0 * (r["completion_rate"] - b["completion_rate"]) / b["completion_rate"])
        kinds = sorted({d["type"] for d in SCENARIOS[sid]["disturb"]})
        out.append(f"| {', '.join(kinds)} | {sid} | {ms(det)} | {ms(rec)} | {ms(delta, '{:+.0f}')} | {len(rs)} |")
    return out


def failures_table_and_plot(rows, family, out_dir):
    fam = [r for r in rows if r["scenario_file"] == family and r["scenario"] not in SWEEP
           and set(d["type"] for d in SCENARIOS[r["scenario"]]["disturb"]) <= {"uav_failure"}]
    levels = sorted({r.get("failures", 0) for r in fam})
    if len(levels) < 2:
        return []
    out = ["| Simultaneous UAV failures | Completion rate (%) | Aircraft out of charge | Min landing battery (%) | Runs |",
           "|---|---|---|---|---|"]
    xs, ys, es, zs = [], [], [], []
    for k in levels:
        rs = [r for r in fam if r.get("failures", 0) == k]
        cr = [100 * r["completion_rate"] for r in rs if num(r.get("completion_rate")) is not None]
        dep = [len(r.get("battery_depleted") or []) for r in rs]
        out.append(f"| {k} | {ms(cr)} | {ms(dep)} | {ms([r.get('min_landing_battery_pct') for r in rs])} | {len(rs)} |")
        if cr:
            xs.append(k)
            ys.append(statistics.mean(cr))
            es.append(statistics.stdev(cr) if len(cr) > 1 else 0.0)
            zs.append(statistics.mean(dep))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(5.5, 3.4))
        ax.errorbar(xs, ys, yerr=es, marker="o", capsize=4, label="PoI completion rate (%)")
        ax.set_xlabel("simultaneous UAV failures")
        ax.set_ylabel("completion rate (%)")
        ax.set_xticks(xs)
        ax2 = ax.twinx()
        ax2.bar(xs, zs, width=0.25, alpha=0.3, color="tab:red", label="aircraft out of charge")
        ax2.set_ylabel("aircraft out of charge (mean)")
        ax.set_title(f"{family}: performance vs disturbance level")
        fig.tight_layout()
        path = os.path.join(out_dir, f"robustness_failures_{family}.png")
        fig.savefig(path, dpi=150)
        plt.close(fig)
        out.append("")
        out.append(f"![performance vs failures]({os.path.basename(path)})")
    except Exception as exc:                       # pragma: no cover - plotting is optional
        out.append(f"(figure not drawn: {exc})")
    return out


def sweep_table(rows):
    rs = [r for r in rows if r["scenario"] in SWEEP | {"G0-baseline"}]
    if len({r["scenario"] for r in rs}) < 2:
        return []
    out = ["| R_COMM (m) | Scenario | Completion rate (%) | Relays on the longest chain | Out of charge | Runs |",
           "|---|---|---|---|---|---|"]
    for sid in ["G8-rcomm60", "G0-baseline", "G9-rcomm150"]:
        sr = [r for r in rs if r["scenario"] == sid]
        if not sr:
            continue
        cr = [100 * r["completion_rate"] for r in sr if num(r.get("completion_rate")) is not None]
        chains = []
        for r in sr:
            try:
                with open(os.path.join(r["_dir"], "events.jsonl"), encoding="utf-8") as fh:
                    needed = [json.loads(line).get("needed") for line in fh if '"CHAIN_PLANNED"' in line]
                chains.append(max(n for n in needed if isinstance(n, int)) if needed else None)
            except (OSError, ValueError):
                chains.append(None)
        out.append(f"| {sr[0].get('r_comm_m', 100):.0f} | {sid} | {ms(cr)} | {ms(chains, '{:.0f}')} | "
                   f"{ms([len(r.get('battery_depleted') or []) for r in sr])} | {len(sr)} |")
    return out


def _mission_area(run_dir):
    """The run's search area (from its scenario's map), or the 1 km GC1 square."""
    try:
        import yaml
        sys.path.insert(0, os.path.dirname(HERE))
        from uavx_swarm.world_map import WorldMap
        for name in ("practice.yaml", "scenario.yaml"):
            path = os.path.join(run_dir, name)
            if os.path.isfile(path):
                with open(path, encoding="utf-8") as fh:
                    sc = yaml.safe_load(fh) or {}
                if sc.get("map"):
                    area = WorldMap.load(sc["map"]).mission_area
                    if area:
                        return area
    except Exception:                               # pragma: no cover - best effort
        pass
    return (-500.0, 500.0, -500.0, 500.0)


def run_plots(run_dir, out_dir):
    """Connectivity and coverage over time for one run (timeseries.csv)."""
    path = os.path.join(run_dir, "timeseries.csv")
    if not os.path.isfile(path):
        return []
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:                               # pragma: no cover
        return []
    by_t: dict[float, list] = {}
    with open(path, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            by_t.setdefault(float(r["t"]), []).append(r)
    times = sorted(by_t)
    area = _mission_area(run_dir)
    x0, x1, y0, y1 = area
    cell = 25.0
    cells = max(1, int((x1 - x0) // cell) * int((y1 - y0) // cell))
    conn, seen, cov = [], set(), []
    for t in times:
        air = [r for r in by_t[t] if float(r["up_m"]) > 1.0]
        conn.append(100.0 * sum(1 for r in air if r["gcs_link_up"] in ("1", "True", "true")) / len(air) if air else None)
        for r in air:
            x, y = float(r["east_m"]), float(r["north_m"])
            if x0 <= x <= x1 and y0 <= y <= y1:
                seen.add((int((x - x0) // cell), int((y - y0) // cell)))
        cov.append(100.0 * len(seen) / cells)
    name = os.path.basename(os.path.normpath(run_dir))
    files = []
    for label, series, fname in (("airborne UAVs with a GCS route (%)", conn, f"connectivity_{name}.png"),
                                 ("search area overflown (%)", cov, f"coverage_{name}.png")):
        fig, ax = plt.subplots(figsize=(6, 2.8))
        ax.plot([t for t, v in zip(times, series) if v is not None], [v for v in series if v is not None], lw=1)
        ax.set_xlabel("simulated time (s)")
        ax.set_ylabel(label)
        ax.set_ylim(0, 105)
        ax.set_title(name)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, fname), dpi=150)
        plt.close(fig)
        files.append(fname)
    return files


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("results", nargs="+", help="results.jsonl files written by tools/model_loop/batch.py")
    ap.add_argument("--out", required=True)
    ap.add_argument("--plots", default="B0-organizer,S0-spare,G0-baseline",
                    help="scenarios whose first run gets connectivity/coverage plots")
    args = ap.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    rows = load(args.results)
    bad = [r for r in rows if r.get("exit") != 0]
    rows = [r for r in rows if r.get("exit") == 0]
    md = ["# Stage 2 results tables", "",
          "Generated by tools/report_tables.py from " + ", ".join(os.path.basename(p) for p in args.results) + ".",
          "Mean ± standard deviation over the listed runs (n). Completion time is n/a unless every PoI was completed.",
          ""]
    if bad:
        md += [f"Runs left out (harness error): {', '.join(r['scenario'] + ' s' + str(r['seed']) for r in bad)}", ""]
    md += ["## 9.2 Scenarios evaluated", ""] + scenario_table(rows) + [""]
    for family, title in (("gc1", "GC1, 14 UAVs, 1 km forest"), ("level5", "Level 5, 5 UAVs (+1 spare)")):
        table = metrics_table(rows, family)
        if table:
            md += [f"## 10 Results: {title}", ""] + table + [""]
            md += [f"### 7 Disturbances: {title}", ""] + disturbance_table(rows, family) + [""]
            fail = failures_table_and_plot(rows, family, args.out)
            if fail:
                md += [f"### 7.3 Robustness vs number of failures: {title}", ""] + fail + [""]
    sweep = sweep_table(rows)
    if sweep:
        md += ["## R_COMM sweep (GC1)", ""] + sweep + [""]
    plots = []
    for sid in args.plots.split(","):
        first = next((r for r in rows if r["scenario"] == sid), None)
        if first:
            plots += run_plots(first["_dir"], args.out)
    if plots:
        md += ["## Figures", ""] + [f"![{p}]({p})" for p in plots] + [""]
    with open(os.path.join(args.out, "report_tables.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(md) + "\n")
    print(os.path.join(args.out, "report_tables.md"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
