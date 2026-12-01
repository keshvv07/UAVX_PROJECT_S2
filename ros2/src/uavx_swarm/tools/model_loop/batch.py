"""Run a scenario matrix through the model-in-the-loop harness and tabulate the results.

    python3 tools/model_loop/batch.py --out /tmp/mil --only S0-spare,S1-uav-failure --seeds 42,7,23
    python3 tools/model_loop/batch.py --out /tmp/gc1 --only GC1 --seeds 42,7,23      # every G scenario

Scenario IDs (console disturbances are injected at mission time, like control_panel.py).

Level 5 (five UAVs, 500 m forest):
  B0-organizer    five UAVs, no spare (the organisers' Level 5 fleet)
  S0-spare        five UAVs plus the UAV6 reserve (the practice configuration)
  S1-uav-failure  S0 + motor failure of uav3 at mission t=400 s
  S2-comm-outage  S0 + 30 s radio outage on uav4 at mission t=300 s
  S3-packet-loss  S0 + 30 % packet loss on every link for 120 s at mission t=200 s
  S4-emergency    S0 + emergency PoI (priority 5) at (-150, 60) at mission t=500 s
  S5-combined     S0 + all four

GC1 (14 UAVs, 1 km forest, GCS at (-615, 0), R_COMM 100 m unless stated):
  G0-baseline     no disturbance
  G1-fail1        uav7 fails at mission t=450 s (one aircraft of the 13-relay T10 chain)
  G2-fail2        uav7 and uav9 fail together at t=450 s
  G3-fail3        uav7, uav9 and uav11 fail together at t=450 s
  G4-outage       30 s radio outage on uav5 at t=400 s
  G5-loss         30 % packet loss on every link for 120 s at t=300 s
  G6-emergency    emergency PoI (priority 5) at (-250, 120) at t=700 s
  G7-combined     G5 + G4 + G1 + G6
  G8-rcomm60      G0 with R_COMM = 60 m (the evaluators change R_COMM)
  G9-rcomm150     G0 with R_COMM = 150 m
"""
from __future__ import annotations

import argparse
import json
import os
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

FAIL = {"mission_t": 400.0, "type": "uav_failure", "target": "uav3"}
OUTAGE = {"mission_t": 300.0, "type": "comm_outage", "target": "uav4", "duration_s": 30.0}
LOSS = {"mission_t": 200.0, "type": "packet_loss", "target": "*", "loss": 0.3, "duration_s": 120.0}
EMERGENCY = {"mission_t": 500.0, "type": "new_poi", "pos_m": [-150.0, 60.0], "priority": 5}


def _fail(uav: str, t: float = 450.0) -> dict:
    return {"mission_t": t, "type": "uav_failure", "target": uav}


G_OUTAGE = {"mission_t": 400.0, "type": "comm_outage", "target": "uav5", "duration_s": 30.0}
G_LOSS = {"mission_t": 300.0, "type": "packet_loss", "target": "*", "loss": 0.3, "duration_s": 120.0}
G_EMERGENCY = {"mission_t": 700.0, "type": "new_poi", "pos_m": [-250.0, 120.0], "priority": 5}

SCENARIOS = {
    "B0-organizer": {"scenario": "level5", "spare": False, "disturb": []},
    "S0-spare": {"scenario": "level5", "spare": True, "disturb": []},
    "S1-uav-failure": {"scenario": "level5", "spare": True, "disturb": [FAIL]},
    "S2-comm-outage": {"scenario": "level5", "spare": True, "disturb": [OUTAGE]},
    "S3-packet-loss": {"scenario": "level5", "spare": True, "disturb": [LOSS]},
    "S4-emergency": {"scenario": "level5", "spare": True, "disturb": [EMERGENCY]},
    "S5-combined": {"scenario": "level5", "spare": True, "disturb": [LOSS, OUTAGE, FAIL, EMERGENCY]},
    "G0-baseline": {"scenario": "gc1", "disturb": []},
    "G1-fail1": {"scenario": "gc1", "disturb": [_fail("uav7")]},
    "G2-fail2": {"scenario": "gc1", "disturb": [_fail("uav7"), _fail("uav9")]},
    "G3-fail3": {"scenario": "gc1", "disturb": [_fail("uav7"), _fail("uav9"), _fail("uav11")]},
    "G4-outage": {"scenario": "gc1", "disturb": [G_OUTAGE]},
    "G5-loss": {"scenario": "gc1", "disturb": [G_LOSS]},
    "G6-emergency": {"scenario": "gc1", "disturb": [G_EMERGENCY]},
    "G7-combined": {"scenario": "gc1", "disturb": [G_LOSS, G_OUTAGE, _fail("uav7"), G_EMERGENCY]},
    "G8-rcomm60": {"scenario": "gc1", "disturb": [], "r_comm": 60.0},
    "G9-rcomm150": {"scenario": "gc1", "disturb": [], "r_comm": 150.0},
}
GROUPS = {
    "L5": [k for k, v in SCENARIOS.items() if v["scenario"] == "level5"],
    "GC1": [k for k, v in SCENARIOS.items() if v["scenario"] == "gc1"],
}
FLEET = {"level5": 5, "gc1": 14}


def metrics(run_dir: str) -> dict:
    with open(os.path.join(run_dir, "summary.json"), encoding="utf-8") as fh:
        s = json.load(fh)
    m = s["metrics"]
    comm = m.get("communication", {})
    auto = m.get("autonomy", {})
    land = (m.get("landing") or {}).get("per_uav", {})
    errs = [r["truth_error_m"] for v in land.values() for r in v["landings"] if r["truth_error_m"] is not None]
    dist = m.get("disturbances") or []
    pois = m.get("pois") or {}
    return {
        "pass": s["pass"], "failed_checks": [c["check"] for c in s["criteria"] if not c["pass"]],
        "pois_completed": sum(1 for v in pois.values() if v.get("completed_at_gcs")),
        "pois_total": len(pois),
        "completion_rate": m.get("mission_completion_rate"),
        "priority_score": m.get("priority_weighted_score"),
        "priority_points": f"{m.get('priority_points_earned')}/{m.get('priority_points_available')}",
        "completion_time_s": m.get("mission_completion_time_s"),
        "addressed_hop_pdr": (comm.get("addressed_hop") or {}).get("pdr"),
        "clean_unicast_pdr": comm.get("clean_unicast_pdr"),
        "per_hop_latency_ms": (comm.get("per_hop_latency_ms") or {}).get("mean"),
        "task_e2e_delivery": (comm.get("task_delivery_e2e") or {}).get("delivery_ratio"),
        "task_e2e_latency_max_s": (comm.get("task_delivery_e2e") or {}).get("latency_max_s"),
        "report_latency_max_s": (comm.get("poi_report_latency_s") or {}).get("max"),
        "connectivity_availability": comm.get("connectivity_availability"),
        "downtime_s_total": round(sum((comm.get("communication_downtime_s") or {}).values()), 1),
        "relay_reallocations": len([e for e in (m.get("relay") or {}).get("allocation_history", [])
                                    if e.get("type") == "RELAY_REALLOCATED"]),
        "failure_detection_s": auto.get("failure_detection_s"),
        "recovery_to_work_s": [r.get("resumed_s") for r in auto.get("recovery_to_productive_work_s", [])],
        "collisions": m.get("collisions"), "min_separation_m": m.get("min_separation_m"),
        "min_separation_in_flight_m": m.get("min_separation_in_flight_m", m.get("min_separation_m")),
        "geofence_violations": m.get("geofence_violations"),
        "battery_depleted": m.get("battery_depleted"),
        "max_pad_error_m": max(errs) if errs else None, "landings": len(errs),
        "min_landing_battery_pct": min((r["battery_pct"] for v in land.values() for r in v["landings"]
                                        if r["battery_pct"] is not None), default=None),
        "endurance_margin_min_s": min((u.get("endurance_margin_s") for u in m["uavs"].values()
                                       if u.get("endurance_margin_s") is not None), default=None),
        "coverage_fraction": (m.get("coverage") or {}).get("area_fraction_overflown"),
        "disturbances": [{k: d.get(k) for k in ("type", "target", "mission_t", "handled", "detection_s",
                                                  "recovery_s", "route_recovery_s", "pdr_during", "pdr_before",
                                                  "assign_s", "completed_s", "pois_completed_after")}
                         for d in dist],
    }


def _expand(only: str) -> list[str]:
    out = []
    for item in only.split(","):
        out.extend(GROUPS.get(item, [item]))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--only", default=",".join(SCENARIOS),
                    help="scenario IDs, or L5 / GC1 for a whole group")
    ap.add_argument("--seeds", default="42")
    ap.add_argument("--package", default=os.path.dirname(os.path.dirname(HERE)))
    args = ap.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    table = os.path.join(args.out, "results.jsonl")
    for sid in _expand(args.only):
        spec = SCENARIOS[sid]
        for seed in [int(s) for s in args.seeds.split(",")]:
            run_dir = os.path.join(args.out, f"{sid}_s{seed}")
            if os.path.isfile(os.path.join(run_dir, "summary.json")):
                continue
            cmd = [sys.executable, os.path.join(HERE, "run.py"), "--package", args.package, "--seed", str(seed),
                   "--scenario", spec["scenario"], "--out", run_dir, "--label", sid,
                   "--disturb", json.dumps(spec["disturb"])]
            if spec["scenario"] == "level5":
                cmd += ["--creep", "seed42"]
            if spec.get("spare"):
                cmd.append("--spare")
            if spec.get("r_comm"):
                cmd += ["--r-comm", str(spec["r_comm"])]
            t0 = time.time()
            with open(run_dir + ".log", "w", encoding="utf-8") as log:
                code = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT).returncode
            fleet = FLEET[spec["scenario"]] + (1 if spec.get("spare") else 0)
            row = {"scenario": sid, "seed": seed, "exit": code, "wall_s": round(time.time() - t0, 1),
                   "scenario_file": spec["scenario"], "fleet": fleet, "r_comm_m": spec.get("r_comm") or 100.0,
                   "failures": sum(1 for d in spec["disturb"] if d["type"] == "uav_failure"),
                   "disturb": spec["disturb"], "log": os.path.basename(run_dir)}
            if code == 0:
                row.update(metrics(run_dir))
            with open(table, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(row) + "\n")
            print(json.dumps({k: row.get(k) for k in ("scenario", "seed", "exit", "pass", "pois_completed",
                                                      "priority_points", "battery_depleted", "failed_checks")}),
                  flush=True)
    return 0


def aggregate(rows: list[dict], key: str):
    vals = [r[key] for r in rows if isinstance(r.get(key), (int, float))]
    if not vals:
        return None
    return (round(statistics.mean(vals), 4), round(statistics.stdev(vals), 4) if len(vals) > 1 else 0.0, len(vals))


if __name__ == "__main__":
    sys.exit(main())
