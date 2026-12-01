"""Before/after table for UAV-X run directories (Gazebo runs or model-in-the-loop runs).

    python3 tools/compare_runs.py BEFORE_DIR AFTER_DIR [MORE_DIRS...] > comparison.md

Reads summary.json and events.jsonl from each directory. Old summaries (before the
referee changes) are handled; truth pad errors are recomputed from timeseries.csv when
the summary does not carry them. The real-time factor is the referee's full-run
sim_time / wall_time.
"""
from __future__ import annotations

import csv
import json
import math
import os
import sys
from collections import Counter


def _events(run):
    path = os.path.join(run, "events.jsonl")
    if not os.path.isfile(path):
        return []
    with open(path, encoding="utf-8") as fh:
        return [json.loads(line) for line in fh if line.strip()]


def _truth_landings(run, pads, events):
    """Truth position at each LANDED event, from the 2 Hz referee timeseries."""
    path = os.path.join(run, "timeseries.csv")
    if not os.path.isfile(path):
        return {}
    rows = {}
    with open(path, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            rows.setdefault(r["uav"], []).append((float(r["t"]), float(r["east_m"]), float(r["north_m"])))
    out = {}
    for e in events:
        if e.get("type") != "LANDED" or e["src"] not in rows or e["src"] not in pads:
            continue
        t, x, y = min(rows[e["src"]], key=lambda p: abs(p[0] - e["t"]))
        out.setdefault(e["src"], []).append(math.dist((x, y), pads[e["src"]]))
    return out


def summarize(run: str) -> dict:
    with open(os.path.join(run, "summary.json"), encoding="utf-8") as fh:
        s = json.load(fh)
    m = s["metrics"]
    ev = _events(run)
    kinds = Counter(e.get("type") for e in ev)
    comm = m.get("communication", {})
    pads = {}
    scen = os.path.join(run, "practice.yaml")
    if os.path.isfile(scen):
        import yaml
        with open(scen, encoding="utf-8") as fh:
            pads = {u["id"]: tuple(u["pad_m"][:2]) for u in yaml.safe_load(fh)["uavs"]}
    landing = (m.get("landing") or {}).get("per_uav")
    if landing:
        truth_errs = [r["truth_error_m"] for v in landing.values() for r in v["landings"] if r["truth_error_m"] is not None]
    else:
        truth_errs = [x for v in _truth_landings(run, pads, ev).values() for x in v]
    landed_batt = [e.get("battery_pct") for e in ev if e.get("type") == "LANDED" and e.get("battery_pct") is not None]
    margins = [u.get("endurance_margin_s") for u in m["uavs"].values() if u.get("endurance_margin_s") is not None]
    hop = comm.get("addressed_hop") or {}
    unicast = comm.get("unicast_frames") or {}
    return {
        "verdict": "PASS" if s.get("pass") else "FAIL",
        "failed checks": len([c for c in s["criteria"] if not c["pass"]]),
        "PoIs completed": f"{sum(1 for v in m['pois'].values() if v.get('completed_at_gcs'))}/{len(m['pois'])}",
        "priority points": f"{m.get('priority_points_earned')}/{m.get('priority_points_available')}",
        "aircraft landed at 0 %": sum(1 for b in landed_batt if b <= 0.5),
        "battery-emergency landings": kinds.get("BATTERY_LAND_EMERGENCY", 0),
        "worst endurance margin (s)": min(margins) if margins else None,
        "max pad error, truth (m)": round(max(truth_errs), 2) if truth_errs else None,
        "landings off pad (> 3 m, truth)": sum(1 for x in truth_errs if x > 3.0),
        "collisions": m.get("collisions"),
        "geofence violations": m.get("geofence_violations"),
        "min separation (m)": m.get("min_separation_m"),
        "addressed-hop PDR": hop.get("pdr") if hop else (round(unicast["delivered"] / unicast["tx"], 6)
                                                         if unicast.get("tx") else None),
        "MOVE_STALLED events": kinds.get("MOVE_STALLED", 0),
        "position frame resets": kinds.get("POSITION_FRAME_RESET", 0),
        "relays on station": len((m.get("relay") or {}).get("relays_on_station") or []),
        "recharges": sum((u.get("recharges") or 0) for u in m["uavs"].values()),
        "sim / wall (s)": f"{m.get('sim_time_s')} / {m.get('wall_time_s')}",
        "real-time factor": round(m["sim_time_s"] / m["wall_time_s"], 3) if m.get("wall_time_s") else None,
    }


def main(argv=None) -> int:
    runs = (argv or sys.argv[1:])
    if not runs:
        print(__doc__)
        return 2
    cols = [summarize(r) for r in runs]
    names = [os.path.basename(os.path.normpath(r)) for r in runs]
    print("| metric | " + " | ".join(names) + " |")
    print("|---|" + "---|" * len(names))
    for key in cols[0]:
        print(f"| {key} | " + " | ".join(str(c.get(key)) for c in cols) + " |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
