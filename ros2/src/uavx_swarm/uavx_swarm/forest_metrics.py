"""Mission scores and relay deployment outcomes for the forest referee."""
import math


def forest_scores(pois, gcs):
    reachable = [p for p in pois.values() if p["coverable"]]
    completed = [p for p in pois.values() if p["detector"] == gcs
                 and p["report_at_gcs_t"] is not None and p["completed_at_gcs"]]
    weight = sum(p["priority"] for p in pois.values())
    earned = sum(p["priority"] for p in completed)
    return {
        "reachable_pois": len(reachable), "reachable_pois_completed": sum(p["coverable"] for p in completed),
        "outside_relay_coverage": sorted(pid for pid, p in pois.items() if not p["coverable"]),
        "mission_completion_rate": len(completed) / len(pois) if pois else None,
        "whole_field_completion_rate": len(completed) / len(pois) if pois else None,
        "priority_points_earned": earned, "priority_points_available": weight,
        "priority_weighted_score": earned / weight if weight else None,
    }


def relay_history(events, gcs):
    changes = []
    pending = {}
    for e in sorted(events, key=lambda e: e["t"]):
        if e["src"] == gcs and e["type"] in ("RELAY_ASSIGNED", "RELAY_REALLOCATED", "RELAY_RELEASED"):
            row = dict(e)
            changes.append(row)
            pending.pop(e["station"], None)
            if e["uav"]:
                pending[e["station"]] = row
        elif e["type"] == "RELAY_ON_STATION":
            for station, row in list(pending.items()):
                if row["uav"] == e["src"] and math.dist(row["point"], e["point"]) <= 3:
                    row["on_station_s"] = round(e["t"] - row["t"], 2)
                    del pending[station]
    assigned = [r for r in changes if r["uav"]]
    reached = sum("on_station_s" in r for r in assigned)
    return {"allocation_history": changes, "deployments_requested": len(assigned),
            "deployments_reached": reached,
            "deployment_success_fraction": reached / len(assigned) if assigned else None}
