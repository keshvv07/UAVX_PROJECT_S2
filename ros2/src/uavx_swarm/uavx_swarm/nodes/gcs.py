"""Ground station: survey assignments and guarded movement over the emulated mesh."""
from __future__ import annotations

import base64
import json
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from uavx_interfaces.msg import NetworkState, RadioPacket

from ..common import EVENT_QOS, LATCHED_QOS, EventBus, dist2, load_scenario, now_s, spin
from ..coverage import configured_sectors, lane_spacing_m, sweep_time_s
from ..mission_plan import ARRIVAL_M, ConnectedParams, ConnectedPlanner, PoiView, UavView
from ..radio_endpoint import DEFAULT_TTL, RadioEndpoint, packet_age_s
from ..radio_model import load_radio_params
from ..relay_plan import RelayParams, RelayPlanner
from ..routing import RouteParams, RouteTable
from ..world_map import WorldMap

DEFAULTS = {"heartbeat_s": 1.0, "fail_timeout_s": 8.0, "lost_timeout_s": 45.0,
            "speed_mps": 5.0, "poi_window_s": 0.0, "mission_time_s": 1200.0,
            "coverage": False, "sectors": 1, "survey_alt_m": 0.0, "sweep_overlap": 0.3,
            "max_relays": 4, "match_radius_m": 25.0, "replan_interval_s": 1.0}


class Gcs(Node):
    def __init__(self):
        super().__init__("gcs")
        self.declare_parameter("scenario", "level3")
        self.declare_parameter("run_dir", ".")
        self.sc = load_scenario(self.get_parameter("scenario").value)
        self.cfg = dict(DEFAULTS, **(self.sc.get("gcs_logic") or {}))
        self.id = self.sc["gcs"].get("id", "gcs")
        self.pos = tuple(self.sc["gcs"]["position_m"])
        self.radio_p = load_radio_params(self.sc)
        self.map = WorldMap.for_scenario(self.sc)
        self.events = EventBus(self, self.id)
        self.route = RouteTable(self.id, self.id, RouteParams(**(self.sc.get("routing") or {})),
                                max_range_m=self.radio_p.max_range_m)
        self.radio = RadioEndpoint(self, self.id, self._on_radio, self._on_acked,
                                   next_hop=self._next_hop, on_any=self._on_any_frame,
                                   ttl=max(DEFAULT_TTL, self.route.p.max_hops))

        self.uavs = {}
        for u in self.sc["uavs"]:
            self.uavs[u["id"]] = {"id": u["id"], "sysid": u["sysid"], "pad": tuple(u["pad_m"][:2]),
                                  "alt": float(u["cruise_alt_m"]), "link": "UNKNOWN", "last_seen": None,
                                  "reserve": bool(u.get("reserve")),
                                  "status": {}, "pos": (u["pad_m"][0], u["pad_m"][1], 0.0), "queue": [],
                                  "version": 0, "acked_version": 0, "recall_sent": False,
                                  "role": "IDLE", "status_t": -float("inf"), "tasks": None}
        self.pois: dict[str, dict] = {}
        self.poi_queue_view: dict[str, dict] = {}
        self.relay_budget = None
        self.relay_slots = {}
        self.confirmed_images = {}
        self.sightings: dict[str, str] = {}      # sighting id -> PoI id it was matched to
        self.t0 = None
        self.recovery_pending: list[dict] = []
        self.recall_reason = None
        self.dirty = False
        self.last_plan_t = -1e9
        self.initial_poi_ids = self._initial_pois()

        # coverage and relay planning
        self.relay = RelayPlanner(self.radio_p, RelayParams(**(self.sc.get("relay") or {})), self.map)
        self.relay.set_gcs(self.pos)
        self.survey_alt = float(self.cfg["survey_alt_m"]) or min(u["alt"] for u in self.uavs.values())
        self.lane_spacing = lane_spacing_m(self.survey_alt, float(self.cfg["sweep_overlap"]))
        self.sectors = configured_sectors(self.map.mission_area if self.map else None, self.cfg, self.pos)
        self.covered_sectors: set[str] = set()
        self.coverage_plan_announced = False

        companion = self.sc.get("companion") or {}
        recharge = companion.get("recharge") or {}
        params = ConnectedParams.from_cfg(
            self.cfg, companion.get("battery"), clearance_m=float(companion.get("obstacle_clearance_m", 8.0)),
            recharge_max_cycles=int(recharge.get("max_cycles", 3)) if recharge.get("enabled") else 0,
            pad_arrival_m=float(self.sc["pass"].get("pad_error_m", ARRIVAL_M)),
            separation_m=float(self.sc["pass"].get("min_separation_m", 20.0)),
            end_s=float(self.sc.get("duration_s") or float("inf")) - 20.0)
        self.cplan = ConnectedPlanner(self.relay, self.pos, params, self.sectors, self.lane_spacing)

        self.create_subscription(NetworkState, "/radio/network_state",
                                 lambda msg: self.route.observe_links(msg.links, now_s(self)), EVENT_QOS)
        self.create_subscription(String, "/scenario/poi", self._on_poi, EVENT_QOS)
        self.create_subscription(String, "/scenario/clock", self._on_clock, LATCHED_QOS)
        self.create_timer(float(self.cfg["heartbeat_s"]), self._heartbeat)
        self.create_timer(0.2, self.radio.tick)
        self.create_timer(1.0, self._supervise)
        self.get_logger().info(
            f"GCS at {self.pos}: watchdog {self.cfg['fail_timeout_s']} s, {len(self.sectors)} sectors, "
            f"relay hop {self.relay.hop_m:.0f} m (first {self.relay.gcs_hop_m:.0f} m)")

    # ---------------------------------------------------------------- scenario feed
    def _on_clock(self, msg: String) -> None:
        self.t0 = json.loads(msg.data).get("t0")

    def _mission_t(self) -> float:
        return now_s(self) - self.t0 if self.t0 is not None else 0.0

    def _initial_pois(self) -> set[str]:
        ids = {p["id"] for p in self.sc["pois"] if p["appear_s"] <= 0.0}
        if self.cfg.get("parallel_jobs", 1) > 1:
            targets = self.sc.get("targets") or {}
            count = min(int(targets.get("count", 0)), int(targets.get("at_start", 2)))
            prefix = targets.get("prefix", "T")
            ids.update(f"{prefix}{i + 1}" for i in range(count))
        return ids

    def _on_poi(self, msg: String) -> None:
        p = json.loads(msg.data)
        if p["id"] in self.pois:
            return
        self.pois[p["id"]] = {"id": p["id"], "pos": p["reported_m"][:2], "priority": int(p.get("priority", 1)),
                              "survey_s": float(p.get("survey_s", 20.0)), "status": "PENDING", "owner": None,
                              "known_t": now_s(self), "found_by": None, "emergency": bool(p.get("emergency")),
                              "known_mission_t": round(self._mission_t(), 1)}
        self.events.emit("POI_KNOWN", poi_id=p["id"], pos=p["reported_m"][:2], priority=p.get("priority", 1))
        self.dirty = True

    # ---------------------------------------------------------------- radio
    def _next_hop(self, final_dst: str) -> str:
        """The GCS reaches a UAV directly when it can, otherwise through the relay chain."""
        if final_dst == "*":
            return "*"
        t = now_s(self)
        peer = self.route.neighbours.get(final_dst)
        direct = (peer is not None and self.route.link_available(final_dst) and peer.fresh(t, self.route.p.stale_s)
                  and peer.pdr >= self.route.p.min_usable_pdr)
        if direct and self.route.link_margin_ok(final_dst):
            return final_dst
        # The ways that UAV's own frames came in are the ways back to it. Prefer one that
        # is not about to pass the radio's range cutoff (gcs-29 at t=83 s in the seed-42
        # practice run went to uav4 at 102.9 m while uav3 at 71 m had carried uav1's frames).
        return self.route.pick_hop([*self.radio.reverse_hops(final_dst, t), final_dst if direct else ""])

    def _on_any_frame(self, pkt: RadioPacket) -> None:
        if int(pkt.hops) == 0 and pkt.src != self.id and (pkt.final_dst or pkt.dst) == "*":
            self.route.on_frame(pkt.src, int(pkt.seq), now_s(self))

    def _heartbeat(self) -> None:
        self.route.update(now_s(self))
        self.radio.send("*", "HEARTBEAT", {"t": round(now_s(self), 2), "pois": len(self.pois),
                                           "cost": 0.0, "gcs": self.id})

    def _on_radio(self, pkt: RadioPacket, payload: dict) -> None:
        u = self.uavs.get(pkt.src)
        if u is None or u["status"].get("state") == "FAILED":
            return
        t = now_s(self)
        u["last_seen"] = t
        u["hops"] = int(pkt.hops)
        if u["link"] in ("UNKNOWN", "OUT_OF_RANGE", "LOST"):
            if u["link"] == "LOST":
                # its work went to others while it was silent: tell it what it owns now
                self.events.emit("UAV_REJOINED", uav=u["id"], queue=list(u["queue"]), hops=int(pkt.hops))
                u["tasks"] = None            # the next planning pass sends it a fresh list
            elif u["link"] == "OUT_OF_RANGE":
                self.events.emit("UAV_BACK_IN_RANGE", uav=u["id"], hops=int(pkt.hops),
                                 silent_s=round(t - u.get("silent_since", t), 1))
            else:
                self.events.emit("UAV_JOINED", uav=u["id"])
            u["link"] = "OK"
            self.dirty = True
        if pkt.kind == "STATUS":
            status_t = t - packet_age_s(self, pkt)
            if status_t <= u["status_t"]:
                return
            prev = u["status"]
            if any(prev.get(key) != payload.get(key) for key in ("state", "connected", "motion_done", "battery_rth")):
                self.dirty = True
            u["status_t"] = status_t
            u["status"] = payload
            u["pos"] = tuple(payload.get("pos", u["pos"]))
            u["role"] = payload.get("role", u["role"])
            if payload.get("state") == "FAILED":
                self._declare_lost(u, t, packet_age_s(self, pkt), reason="failure reported")
                return
            route = payload.get("route") or {}
            if (pkt.final_dst or pkt.dst) == "*":
                self.route.on_advert(pkt.src, float(route["cost"]) if route.get("cost") is not None else float("inf"), route.get("next_hop", ""),
                                     int(route.get("hops", 0)), t)
        elif pkt.kind == "SURVEY_IMAGE" and self.sc["mission"].get("detection_at_gcs"):
            self._inspect_image(u, pkt, payload, t)
        elif pkt.kind == "POI_REPORT" and not self.sc["mission"].get("detection_at_gcs"):
            self._on_report(u, pkt, payload, t)
        elif pkt.kind == "TASK_DONE":
            pid = self.sightings.get(payload.get("poi_id"), payload.get("poi_id"))
            outcome = payload.get("outcome")
            if outcome == "surveyed" and (not self.sc["mission"].get("detection_at_gcs")
                                          or self.confirmed_images.get(pid) == u["id"]):
                self._mark_done(pid, u["id"], outcome)
            elif outcome == "not_found" and pid in self.pois and self.pois[pid]["status"] != "DONE":
                self.pois[pid]["status"], self.pois[pid]["owner"] = "UNFOUND", None
                self.events.emit("POI_NOT_FOUND", poi_id=pid, uav=u["id"])
                self.dirty = True
        elif pkt.kind == "READY_AGAIN":
            self.events.emit("UAV_READY_AGAIN", uav=u["id"], cycle=payload.get("cycle"),
                             battery=payload.get("battery"))
            self.dirty = True

    def _inspect_image(self, u, pkt, image, t):
        import cv2
        import numpy as np
        from .. import camera_vision

        pid = image["poi_id"]
        if self.sc["pass"].get("all_reports_relayed") and pkt.hops < 1:
            self.events.emit("UNRELAYED_IMAGE_REJECTED", poi_id=pid, uav=u["id"])
            return
        poi = self.pois.get(pid)
        if not poi or poi["owner"] != u["id"] or self.confirmed_images.get(pid) == u["id"]:
            return
        data = base64.b64decode(image["jpeg"])
        bgr = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        aruco = self.sc.get("aruco") or {}
        markers = []
        if aruco.get("enabled"):
            # The ArUco plate: its id and centre. Several plates in view: the one nearest the report.
            markers = camera_vision.locate_aruco(rgb, image["intrinsics"], *image["pos"], image["yaw"],
                                                 aruco.get("dictionary", camera_vision.DEFAULT_DICTIONARY))
        marker = min(markers, key=lambda m: dist2(m, poi["pos"]), default=None)
        if marker is not None and dist2(marker, poi["pos"]) > 15.0:
            marker = None
        if marker is None and aruco.get("require_id"):
            self.events.emit("ARUCO_NOT_READ", poi_id=pid, uav=u["id"], plates_seen=len(markers))
            return
        if marker is None:
            # No readable plate (too far, blurred, or ArUco off): the red plate by colour.
            blobs = camera_vision.locate_markers(rgb, image["intrinsics"], *image["pos"], image["yaw"])
            marker = min(blobs, key=lambda m: dist2(m, poi["pos"]), default=None)
            if marker is None or dist2(marker, poi["pos"]) > 15.0:
                return
        marker_id = marker[5] if len(marker) > 5 else None
        estimate = [round(v, 2) for v in marker[:2]]
        directory = os.path.join(self.get_parameter("run_dir").value, "images")
        os.makedirs(directory, exist_ok=True)
        path = os.path.join(directory, f"{u['id']}_{image['capture_t']:.3f}.jpg")
        with open(path, "wb") as fh:
            fh.write(data)
        report = {"poi_id": pid, "uav": u["id"], "estimate": estimate, "image": path,
                  "detect_t": image["capture_t"], "found_while": "gcs_camera", "marker_id": marker_id}
        poi["marker_id"] = marker_id
        self.confirmed_images[pid] = u["id"]
        self.events.emit("POI_DETECTED", **report)
        self._on_report(u, pkt, report, t)
        self.radio.send(u["id"], "POI_CONFIRMED", {"poi_id": pid, "estimate": estimate}, reliable=True)

    def _on_report(self, u: dict, pkt: RadioPacket, payload: dict, t: float) -> None:
        """A find. It may be an announced PoI, or a sighting the swarm made on its own."""
        raw = payload.get("poi_id")
        pid = self._match_sighting(raw, payload.get("estimate"))
        if payload.get("update"):
            # A later frame read the ArUco plate of a PoI already reported by colour.
            if pid in self.pois and payload.get("marker_id") is not None:
                self.pois[pid]["marker_id"] = payload["marker_id"]
                self.events.emit("POI_ID_READ", poi_id=pid, uav=u["id"], marker_id=payload["marker_id"],
                                 hops=int(pkt.hops))
                self.dirty = True
            return
        latency = t - float(payload.get("detect_t", t))
        poi = self.pois.get(pid)
        if poi is None:
            poi = self.pois[pid] = {"id": pid, "pos": (payload.get("estimate") or [0, 0])[:2],
                                    "priority": 2, "survey_s": 0.0, "status": "DETECTED",
                                    "owner": u["id"], "known_t": t, "found_by": u["id"]}
            self.events.emit("POI_FOUND_BY_SWARM", poi_id=pid, uav=u["id"], pos=poi["pos"],
                             sighting=raw)
        if poi["status"] != "DONE":
            poi["status"] = "DETECTED"
            poi["found_by"] = poi["found_by"] or u["id"]
        if payload.get("marker_id") is not None:
            poi["marker_id"] = payload["marker_id"]
        self.events.emit("POI_RECEIVED", poi_id=pid, sighting=raw, uav=u["id"],
                         latency_s=round(latency, 2), frame_age_s=round(packet_age_s(self, pkt), 2),
                         attempts=int(pkt.attempt), hops=int(pkt.hops), route=list(pkt.route),
                         estimate=payload.get("estimate"), image=payload.get("image"),
                         found_while=payload.get("found_while"), marker_id=payload.get("marker_id"))
        if payload.get("found_while") == "sweep":
            self._mark_done(pid, u["id"], "surveyed on sweep")

    def _match_sighting(self, raw: str, estimate) -> str:
        """Map a UAV's own sighting id onto the PoI the organisers announced, if it is one."""
        if raw in self.pois or raw is None:
            return raw
        if raw in self.sightings:
            return self.sightings[raw]
        if estimate:
            best, best_d = None, float(self.cfg["match_radius_m"])
            for poi in self.pois.values():
                d = dist2(estimate[:2], poi["pos"])
                if d <= best_d:
                    best, best_d = poi["id"], d
            if best:
                self.sightings[raw] = best
                self.events.emit("SIGHTING_MATCHED", sighting=raw, poi_id=best, distance_m=round(best_d, 1))
                return best
        self.sightings[raw] = raw
        return raw

    def _on_acked(self, entry: dict, latency_s: float) -> None:
        if entry["kind"] != "TASKS":
            return
        uid = entry["dst"]
        version = entry["payload"]["version"]
        self.uavs[uid]["acked_version"] = max(self.uavs[uid]["acked_version"], version)
        for rec in list(self.recovery_pending):
            if rec.get("to") == uid and version >= rec["version"]:
                self.events.emit("RECOVERED", lost=rec["lost"], to=uid, pois=rec["pois"],
                                 recovery_s=round(now_s(self) - rec["declared_t"], 2))
                self.recovery_pending.remove(rec)

    def _mark_done(self, pid, uid, outcome=None) -> None:
        poi = self.pois.get(pid)
        if poi is None or poi["status"] == "DONE":
            return
        poi["status"] = "DONE"
        poi["owner"] = uid
        for u in self.uavs.values():
            u["queue"] = [q for q in u["queue"] if q != pid]
        self.events.emit("POI_COMPLETED", poi_id=pid, uav=uid, outcome=outcome,
                         since_known_s=round(now_s(self) - poi["known_t"], 1))
        self.dirty = True

    # ---------------------------------------------------------------- supervision
    def _declare_lost(self, u: dict, t: float, detection_s: float, reason: str) -> None:
        uid = u["id"]
        u["link"] = "LOST"
        u["tasks"] = None
        self.radio.cancel(lambda e: e["kind"] == "TASKS" and e["dst"] == uid)
        orphans = [p["id"] for p in self.pois.values()
                   if p["owner"] == uid and p["status"] in ("PENDING", "ASSIGNED", "DETECTED")]
        assigned_relay = any(uid in work.goals and uid != work.surveyor for work in self._planned_work())
        last_state = u["status"].get("state")
        # A grounded aircraft that drops off the network is not an in-flight failure; the
        # referee scores the two separately.
        airborne = last_state not in ("LANDED", "RECHARGE", "READY", "PREFLIGHT", "BOOT") and u["pos"][2] >= 1.0
        self.events.emit("UAV_DECLARED_LOST", uav=uid, detection_s=round(detection_s, 2), reason=reason,
                         orphans=orphans, was_relay=assigned_relay or u["role"] == "RELAY", role=u["role"],
                         last_state=last_state, airborne=airborne)
        if orphans:
            self.recovery_pending.append({"lost": uid, "pois": orphans, "declared_t": t})
        self.dirty = True

    def _supervise(self) -> None:
        t = now_s(self)
        if self.t0 is None:
            return
        if self.sectors and not self.coverage_plan_announced:
            self.events.emit("COVERAGE_PLAN", sectors={s.id: s.to_list() for s in self.sectors},
                             survey_alt_m=self.survey_alt, lane_spacing_m=round(self.lane_spacing, 1),
                             sweep_s={sector: round(sweep_time_s(points, self.cfg["speed_mps"], self.pos))
                                      for sector, points in self.cplan.sectors.items()})
            self.coverage_plan_announced = True
        # Rank the initial batch together. The clock and the PoI announcements
        # are different topics, and a missing announcement must not stall flight.
        if (not self.sc["mission"].get("detection_at_gcs")
                and self.initial_poi_ids - self.pois.keys()
                and self._mission_t() < self.cfg["fail_timeout_s"]):
            return
        for u in self.uavs.values():
            if u["last_seen"] is None or u["link"] == "LOST":
                continue
            silent = t - u["last_seen"]
            if silent > self.cfg["lost_timeout_s"]:
                self._declare_lost(u, t, silent, reason="radio timeout")
            elif u["link"] == "OK" and silent > self.cfg["fail_timeout_s"]:
                u["link"] = "OUT_OF_RANGE"
                u["silent_since"] = u["last_seen"]
                self.events.emit("UAV_OUT_OF_RANGE", uav=u["id"], silent_s=round(silent, 1), role=u["role"])
                self.dirty = True
        if self.sc["mission"].get("detection_at_gcs"):
            self._update_coverage()
        self._maybe_recall()
        if self.dirty or t - self.last_plan_t >= float(self.cfg["replan_interval_s"]):
            self.dirty = False
            self.last_plan_t = t
            self._plan(t)

    def _update_coverage(self):
        survivors = sum(u["link"] != "LOST" and u["status"].get("state") not in ("FAILED", "LANDED")
                        for u in self.uavs.values())
        budget = min(self.cfg["max_relays"], survivors - 1)
        for poi in self.pois.values():
            if poi["status"] == "DONE" or (budget == self.relay_budget and "visible" in poi):
                continue
            target = (*poi["pos"], self.survey_alt)
            visible = budget >= 0 and self.relay.decide(poi["id"], self.pos, target, budget).mode == "LIVE"
            if visible != poi.get("visible"):
                poi["visible"] = visible
                self.events.emit("POI_VISIBILITY", poi_id=poi["id"], visible=visible,
                                 pos=poi["pos"], priority=poi["priority"])
        self.relay_budget = budget

    def _plan(self, t: float) -> None:
        fleet = []
        for u in self.uavs.values():
            status = u["status"]
            # An aircraft flying its lost-link procedure is self-managed until it reports in.
            state = "RECONNECT" if status.get("reconnecting") else status.get("state", "")
            fleet.append(UavView(u["id"], tuple(u["pos"]), u["alt"], u["pad"],
                                 batt=float(status.get("batt", 100.0)), state=state,
                                 link=u["link"], motion_done=status.get("motion_done"),
                                 connected=bool(status.get("connected"))
                                 and t - u["status_t"] <= self.cfg["fail_timeout_s"],
                                 endurance_min=status.get("endurance_min"),
                                 recharges=int(status.get("recharges", 0)), battery_rth=bool(status.get("battery_rth")),
                                 reserve=u["reserve"], motion_outcome=status.get("motion_outcome")))
        pois = {p["id"]: PoiView(p["id"], tuple(p["pos"][:2]), p["priority"], p["survey_s"],
                                 p["status"], p["known_t"]) for p in self.pois.values()}
        times = self._time_check(t, pois)
        plan = self.cplan.plan(t, fleet, [p for p in pois.values() if self.pois[p.id].get("visible", True)
                                          and self.pois[p.id]["status"] != "NO_TIME"],
                               self.recall_reason, mission_t=self._mission_t())
        if self.sc["mission"].get("detection_at_gcs") or self.cfg.get("parallel_jobs", 1) > 1:
            self._publish_relay_changes()
        for name, fields in plan.events:
            if name == "SECTOR_COVERED":
                self.covered_sectors.add(fields["sector"])
            self.events.emit(name, **fields)
        for pid, poi in self.pois.items():
            if poi["status"] not in ("DONE", "UNFOUND", "NO_TIME"):
                poi["owner"] = plan.owners.get(pid)
                if poi["owner"] and poi["status"] == "PENDING":
                    poi["status"] = "ASSIGNED"
                elif not poi["owner"] and poi["status"] == "ASSIGNED":
                    poi["status"] = "PENDING"
            status = poi["status"]
            if not poi.get("visible", True) and status != "DONE":
                self.poi_queue_view.pop(pid, None)
                continue
            if status in ("PENDING", "ASSIGNED"):
                if not poi["owner"]:
                    status = "WAITING" if self.cplan.recovery else "QUEUED"
                elif (work := self.cplan.work_for(pid)) is not None and work.surveying:
                    status = "SURVEYING"
                else:
                    status = "DEPLOYING"
            if status == "DETECTED":
                status = "REPORTED"
            row = {"poi_id": pid, "pos": poi["pos"], "priority": poi["priority"],
                   "effective_priority": pois[pid].effective_priority(t),
                   "owner": poi["owner"], "status": status, "emergency": poi.get("emergency", False),
                   "marker_id": poi.get("marker_id")}
            if pid in times and status not in ("DONE", "REPORTED"):
                start_by = times[pid].get("start_by_s")
                row["start_by_s"] = None if start_by is None else 10.0 * round(start_by / 10.0)
            if status == "NO_TIME":
                row["reason"] = poi.get("no_time_reason", "")
            deferred = self.cplan.deferred_jobs.get(pid)
            if deferred and not poi["owner"] and status not in ("DONE", "REPORTED", "NO_TIME"):
                row["reason"] = deferred["reason"]      # pending with a reason, not silently idle
            if self.poi_queue_view.get(pid) != row:
                self.poi_queue_view[pid] = row
                self.events.emit("POI_QUEUE", **row)
        for uid, u in self.uavs.items():
            if u["link"] != "OK":
                continue
            tasks = plan.tasks.get(uid, [])
            if tasks != u["tasks"]:
                u["tasks"] = tasks
                self._send_tasks(u, tasks)

        for rec in self.recovery_pending:
            if "to" in rec:
                continue
            for pid in rec["pois"]:
                owner = self.pois.get(pid, {}).get("owner")
                if owner and owner != rec["lost"] and plan.tasks.get(owner):
                    rec.update(to=owner, version=self.uavs[owner]["version"])
                    self.events.emit("REALLOCATED", lost=rec["lost"], moved={pid: owner})
                    break

    def _time_check(self, t: float, pois: dict) -> dict:
        """Can each open PoI still be flown, surveyed and folded home before the end? A PoI
        that cannot is marked NO_TIME once (time only runs out) and is not flown; the rest
        carry their latest start for the console. Off unless gcs_logic.time_check."""
        if not self.cfg.get("time_check") or self.t0 is None:
            return {}
        mt = self._mission_t()
        out = {}
        for pid, poi in self.pois.items():
            if poi["status"] in ("DONE", "UNFOUND", "NO_TIME", "DETECTED"):
                continue
            check = self.cplan.time_check(pois[pid], mt)
            out[pid] = check
            if check["fits"] or poi["owner"] or self.cplan.work_for(pid) is not None:
                continue
            poi["status"] = "NO_TIME"
            poi["no_time_reason"] = check["reason"]
            self.events.emit("POI_NO_TIME", poi_id=pid, priority=poi["priority"],
                             emergency=poi.get("emergency", False), known_mission_t=poi.get("known_mission_t"), mission_t=round(mt, 1),
                             needed_s=check["needed_s"], min_s=check["min_s"], left_s=check["left_s"],
                             reason=check["reason"])
            self.get_logger().warn(f"{pid}: not enough mission time ({check['reason']}) - not flown")
            self.dirty = True
        return out

    def _planned_work(self):
        if self.cfg.get("parallel_jobs", 1) > 1:
            return self.cplan.works.values()
        return (self.cplan.work,) if self.cplan.work else ()

    def _publish_relay_changes(self):
        slots = {}
        targets = {}
        parallel = self.cfg.get("parallel_jobs", 1) > 1
        for work in self._planned_work():
            for uid, goal in work.goals.items():
                if uid == work.surveyor:
                    continue
                # Keep a shared relay under one stable slot across all its jobs.
                slot = self.uavs[uid]["sysid"] if parallel else len(slots) + 1
                slots[slot] = (uid, goal)
                targets.setdefault(slot, work.job.id)
        for slot in sorted(self.relay_slots.keys() | slots.keys()):
            old, new = self.relay_slots.get(slot), slots.get(slot)
            if old and new and old[0] == new[0] and dist2(old[1], new[1]) < 3.0:
                slots[slot] = old
                continue
            if old != new:
                kind = "RELAY_RELEASED" if not new else ("RELAY_REALLOCATED" if old else "RELAY_ASSIGNED")
                self.events.emit(kind, station=slot, previous_uav=old[0] if old else None,
                                 previous_point=old[1] if old else None, uav=new[0] if new else None,
                                 point=new[1] if new else None, target=targets.get(slot))
        self.relay_slots = slots

    def _send_tasks(self, u: dict, tasks: list) -> None:
        u["version"] += 1
        self.radio.cancel(lambda e: e["kind"] == "TASKS" and e["dst"] == u["id"])
        self.radio.send(u["id"], "TASKS", {"version": u["version"], "tasks": tasks}, reliable=True)

    def _maybe_recall(self) -> None:
        if self.recall_reason:
            return
        mt = self._mission_t()
        closed = ("DONE", "NO_TIME") if self.cfg.get("time_check") else ("DONE",)
        all_done = bool(self.pois) and all(p["status"] in closed for p in self.pois.values())
        all_done = all_done and all(s.id in self.covered_sectors for s in self.sectors)
        no_time = sorted(pid for pid, p in self.pois.items() if p["status"] == "NO_TIME")
        # Allow the final announcement to arrive on the next scenario tick.
        recall_at = self.cfg["mission_time_s"] - self.cfg.get("return_reserve_s", 0.0)
        final_announced = all(p["id"] in self.pois for p in self.sc["pois"]
                              if p["appear_s"] == self.cfg["poi_window_s"])
        if (all_done and final_announced and mt >= self.cfg["poi_window_s"]) or mt >= recall_at:
            if all_done and no_time:
                self.recall_reason = f"every PoI done or out of time ({len(no_time)} out of time)"
            else:
                self.recall_reason = "area covered and all PoIs done" if all_done else "mission time"
            self.events.emit("RECALL", reason=self.recall_reason, mission_t=round(mt, 1), out_of_time=no_time)
            self.dirty = True


def main(args=None):
    rclpy.init(args=args)
    spin(Gcs())


if __name__ == "__main__":
    main()
