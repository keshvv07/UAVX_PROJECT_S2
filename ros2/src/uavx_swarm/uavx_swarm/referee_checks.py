"""Pure scoring helpers for the referee (nodes/mission_monitor.py).

No ROS here, so every rule is unit-tested offline. The referee judges by Gazebo truth:
a landing is on the pad only if the truth position at touchdown is inside the pad
tolerance, whatever the aircraft believed. In the seed-42 practice run the old "every
UAV landed on its pad" row passed with a 268 m landing (it only checked the LANDED
state), and UAV6's 14.04 m "pad error" was its own estimate; truth put it 0.12 m away.
"""
from __future__ import annotations

import math
from collections import defaultdict

DEPLETED_PCT = 0.5


def landing_summary(touchdowns: dict, pads: dict, final_state: dict, final_truth: dict, tol_m: float) -> dict:
    """Per aircraft: every touchdown judged by truth, plus where it ended the run.

    touchdowns[u] = [{"t", "truth": (x, y, z), "battery_pct", "estimate_error_m", "reason"}, ...]
    """
    out = {}
    for u, pad in pads.items():
        rows = []
        for td in touchdowns.get(u, []):
            truth = td.get("truth")
            err = None if truth is None else math.dist(truth[:2], pad[:2])
            rows.append({"t": td.get("t"), "truth_error_m": None if err is None else round(err, 2),
                         "estimate_error_m": td.get("estimate_error_m"), "battery_pct": td.get("battery_pct"),
                         "reason": td.get("reason"), "on_pad": err is not None and err <= tol_m})
        end = final_truth.get(u)
        out[u] = {
            "flown": bool(rows),            # a reserve that never took off has no landing to judge
            "landings": rows,
            "final_error_m": rows[-1]["truth_error_m"] if rows else None,
            "max_error_m": max((r["truth_error_m"] for r in rows if r["truth_error_m"] is not None), default=None),
            "grounded": final_state.get(u) == "LANDED" and end is not None and end[2] < 1.0,
            "end_drift_m": None if end is None or not rows or rows[-1]["truth_error_m"] is None
            else round(math.dist(end[:2], pad[:2]) - rows[-1]["truth_error_m"], 2),
        }
    return out


def depleted_aircraft(touchdowns: dict, events: list) -> list[str]:
    """Aircraft that landed with an empty pack or had to land wherever they were."""
    bad = {u for u, rows in touchdowns.items()
           if any((td.get("battery_pct") is not None and td["battery_pct"] <= DEPLETED_PCT) for td in rows)}
    bad |= {e["src"] for e in events if e.get("type") == "BATTERY_LAND_EMERGENCY"}
    return sorted(bad)


def latency_summary(pois: dict, limit_s: float) -> dict:
    """Capture-to-detection latency over the reports that arrived, with the sample count."""
    lat = [v["report_latency_s"] for v in pois.values() if v.get("report_latency_s") is not None]
    return {"samples": len(lat), "expected": len(pois),
            "max_s": round(max(lat), 3) if lat else None,
            "mean_s": round(sum(lat) / len(lat), 3) if lat else None,
            "within_limit": sum(1 for x in lat if x <= limit_s),
            "pass": bool(lat) and max(lat) <= limit_s}


def completion_time(pois: dict, done_t: list, t_first_airborne) -> float | None:
    """Full mission completion time exists only when every required PoI was completed."""
    if not pois or t_first_airborne is None:
        return None
    if not all(v.get("completed_at_gcs") or v.get("surveyed") for v in pois.values()):
        return None
    return round(max(done_t) - t_first_airborne, 1) if done_t else None


def task_delivery(rows) -> dict:
    """End-to-end delivery of GCS TASKS messages (reliable, possibly multi-hop).

    rows: dicts with t, src, dst, final_dst, kind, msg_id, attempt, delivered (packets.csv).
    """
    first, done, attempts = {}, {}, defaultdict(int)
    for r in rows:
        if r.get("kind") != "TASKS" or not r.get("msg_id") or not r["msg_id"].startswith("gcs-"):
            continue
        t = float(r["t"])
        mid = r["msg_id"]
        route = r.get("route") or ""
        if route in ("", "gcs"):                 # put on the air by the GCS itself
            first.setdefault(mid, t)
            attempts[mid] = max(attempts[mid], int(r.get("attempt") or 1))
        if str(r.get("delivered")) == "1" and r.get("dst") == r.get("final_dst"):
            done.setdefault(mid, t)
    latencies = [done[m] - first[m] for m in done if m in first]
    return {"sent": len(first), "delivered": sum(1 for m in first if m in done),
            "delivery_ratio": round(sum(1 for m in first if m in done) / len(first), 4) if first else None,
            "latency_mean_s": round(sum(latencies) / len(latencies), 3) if latencies else None,
            "latency_max_s": round(max(latencies), 3) if latencies else None,
            "retried": sum(1 for m in first if attempts[m] > 1)}


def hop_losses(rows) -> dict:
    """Addressed-hop frames: delivered / transmitted, and the failures by reason."""
    tx = delivered = 0
    reasons = defaultdict(int)
    for r in rows:
        if r.get("final_dst") in ("*", None, ""):
            continue
        tx += 1
        if str(r.get("delivered")) == "1":
            delivered += 1
        else:
            reasons[r.get("reason") or "unknown"] += 1
    return {"tx": tx, "delivered": delivered, "pdr": round(delivered / tx, 6) if tx else None,
            "failures_by_reason": dict(reasons)}


def loss_split(declarations: list, airborne_at) -> dict:
    """Separate in-flight failure detection from aircraft that dropped off the network on
    the ground. `airborne_at(uav, t)` answers from truth when the event carries no flag."""
    flight, ground = [], []
    for e in declarations:
        airborne = e.get("airborne")
        if airborne is None:
            airborne = airborne_at(e.get("uav"), e["t"] - float(e.get("detection_s") or 0.0))
        (flight if airborne else ground).append(e)
    return {"in_flight": flight, "after_landing": ground}
