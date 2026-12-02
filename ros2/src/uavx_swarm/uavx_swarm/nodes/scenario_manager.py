"""Scenario manager - plays the organisers' part (Levels 2-4).

* Mission clock: t = 0 when every UAV's companion is READY (pre-arm OK); published latched
  on /scenario/clock. Every `appear_s` / `at_s` in the scenario is relative to it.
* Targets: a `targets:` block generates the PoI field the way the organisers generate
  theirs - N sites drawn inside the search area, clear of the tree trunks and at least
  `min_separation_m` apart, each appearing at its own time inside `appear_window_s`
  (Q19/Q20: some are there from the start, the rest arrive as the mission runs). The draw
  is seeded, so `--seed N` replays a particular target field exactly, and the organisers'
  own fixed positions can be given instead under `pois:`.
* PoIs: at appear_s the red target is spawned in Gazebo (at its true position) and the
  PoI is announced on /scenario/poi with its *reported* position (what a field report
  would give - the UAV's camera finds the real one). PoIs with appear_s <= 0 are spawned
  as soon as Gazebo is up, so on-board plans (Level 2) find them.
* Disturbances (the hidden ones of Stage 2) are NEVER generated here. This node has no
  timeline, no random draw and no seeded plan: a disturbance exists only when the evaluator
  injects it from the control console (control_panel.py -> /scenario/inject_request).
  Requests that do not come from the console are refused.
      comm_outage / packet_loss / ber / jamming -> radio_net
      battery / endurance                       -> that UAV's companion
      uav_failure                               -> radio dies + MAVLink force-disarm: it falls
      new_poi                                   -> spawned and announced like any PoI
  Every one is executed by publishing on /scenario/inject and logged as DISTURBANCE.
"""
from __future__ import annotations

import json
import math
import os
import random
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ..common import EVENT_QOS, LATCHED_QOS, EventBus, dumps, load_scenario, now_s, spin
from ..relay_plan import LIVE, RelayPlanner, RelayParams
from ..radio_model import load_radio_params
from ..world_map import WorldMap

ARUCO_DEFAULTS = {"enabled": False, "dictionary": "DICT_4X4_50", "ids": 50, "plate_m": 5.0,
                  "board_m": 4.6, "marker_frac": 0.85}

READY_STATES = {"READY", "ARMING", "TAKEOFF", "NAVIGATE", "SURVEY", "HOLD", "MOVE", "RETURN", "LANDING"}


class ScenarioManager(Node):
    def __init__(self):
        super().__init__("scenario_manager")
        self.declare_parameter("scenario", "level4")
        self.declare_parameter("run_dir", ".")
        self.declare_parameter("seed", -1)
        self.sc = load_scenario(self.get_parameter("scenario").value)
        from ament_index_python.packages import get_package_share_directory
        self.marker_sdf = os.path.join(get_package_share_directory("uavx_gazebo"), "models", "poi_marker", "model.sdf")
        self.world = self.sc["world"]
        self.events = EventBus(self, "scenario")
        self.t0 = None
        self.states: dict[str, str] = {}
        self.status: dict[str, dict] = {}
        self.removed: set[str] = set()
        self.appeared: dict[str, dict] = {}
        self.console_poi_count = 0
        self.run_dir = self.get_parameter("run_dir").value
        self.map = WorldMap.for_scenario(self.sc)
        seed = int(self.get_parameter("seed").value)
        if seed < 0:
            seed = self.sc.get("seed", 0)
            if seed == "random":
                seed = random.SystemRandom().randint(1, 99999)
        self.seed = int(seed)
        self.rng = random.Random(self.seed)
        if self.sc["mission"].get("detection_at_gcs"):
            self.relay = RelayPlanner(load_radio_params(self.sc), RelayParams(**self.sc["relay"]), self.map)
            self.mast = tuple(self.sc["gcs"]["position_m"])
            self.relay.set_gcs(self.mast)
        self.aruco = dict(ARUCO_DEFAULTS, **(self.sc.get("aruco") or {}))
        self._draw_targets()
        self._assign_marker_ids()
        self.pending_pois = sorted(self.sc["pois"], key=lambda p: p["appear_s"])
        for stale in ("disturbances", "hidden_disturbances"):
            if self.sc.get(stale):
                self.get_logger().error(f"scenario key '{stale}:' is ignored - disturbances can only be "
                                        f"injected from the control console")
        self.spawned: set[str] = set()
        self.instances = {u["id"]: u for u in self.sc["uavs"]}

        for u in self.sc["uavs"]:
            self.create_subscription(String, f"/{u['id']}/companion/status",
                                     lambda m, uid=u["id"]: self._on_status(uid, m), EVENT_QOS)
        self.create_subscription(String, "/scenario/inject_request", self._on_request, EVENT_QOS)
        self.poi_pub = self.create_publisher(String, "/scenario/poi", EVENT_QOS)
        self.inject_pub = self.create_publisher(String, "/scenario/inject", EVENT_QOS)
        self.clock_pub = self.create_publisher(String, "/scenario/clock", LATCHED_QOS)
        self.create_timer(0.5, self._tick)
        threading.Thread(target=self._spawn_initial, daemon=True).start()
        self.get_logger().info(f"scenario '{self.sc['name']}': {len(self.pending_pois)} PoIs, "
                               f"disturbances: control console only")

    # ---------------------------------------------------------------- target field
    def _draw_targets(self) -> None:
        """Expand a `targets:` block into PoIs, the way the organisers place theirs.

        Their generator draws each search-and-rescue site inside the ROI, keeps it clear of
        the tree trunks so the marker is visible from above, keeps sites `min_separation_m`
        apart, and gives each one a spawn time - most during the mission rather than at the
        start (Q19/Q20). The same rules here, from the run seed, so a target field can be
        replayed or re-drawn without editing the scenario. Explicit `pois:` are kept and
        counted towards the separation, which is how the organisers' own fixed positions go
        in when they publish them.
        """
        spec = self.sc.get("targets") or {}
        count = int(spec.get("count", 0))
        if count <= 0:
            return
        seed = spec.get("seed")
        rng = random.Random(int(seed)) if seed is not None else self.rng
        area = spec.get("region_m")
        if area is None and self.map is not None and self.map.mission_area:
            area = list(self.map.mission_area)
        if area is None:
            self.get_logger().error("targets: no region_m and the map has no mission_area - skipped")
            return
        x0, x1, y0, y1 = (float(v) for v in area)
        inset = float(spec.get("inset_m", 10.0))
        region = (x0 + inset, y0 + inset, x1 - inset, y1 - inset)
        sep = float(spec.get("min_separation_m", 15.0))
        min_tree = float(spec.get("min_tree_m", 6.0))
        window = spec.get("appear_window_s", [30.0, 900.0])
        at_start = int(spec.get("at_start", 2))
        pri = spec.get("priority", [1, 3])
        survey_s = float(spec.get("survey_s", 20.0))
        offset = spec.get("report_offset_m", [3.0, 8.0])
        prefix = str(spec.get("prefix", "T"))

        require_coverage = spec.get("require_nominal_coverage", False)
        if require_coverage:
            for poi in self.sc["pois"]:
                if not self._site_in_coverage(poi):
                    raise ValueError(f"Fixed site {poi['id']} is outside nominal relay coverage")

        taken = [p["pos_m"] for p in self.sc["pois"]]
        made = []
        for i in range(count):
            pid = f"{prefix}{i + 1}"
            for _ in range(500 if require_coverage else 1):
                pos = self.map.ground_free_point(rng, region, min_tree, taken, sep) if self.map else None
                if pos is None:
                    if require_coverage:
                        raise ValueError(f"No clear ground remains for {pid} inside the target region")
                    pos = [round(rng.uniform(region[0], region[2]), 1),
                           round(rng.uniform(region[1], region[3]), 1)]
                ang, off = rng.uniform(0, 6.283), rng.uniform(float(offset[0]), float(offset[1]))
                reported = [round(pos[0] + off * math.cos(ang), 1), round(pos[1] + off * math.sin(ang), 1)]
                site = {"id": pid, "pos_m": pos, "reported_m": reported}
                if not require_coverage or self._site_in_coverage(site):
                    break
            else:
                raise ValueError(f"Could not place {pid} inside nominal relay coverage for seed {self.seed}")
            taken.append(pos)
            appear = 0.0 if i < at_start else round(rng.uniform(float(window[0]), float(window[1])), 1)
            made.append({**site, "priority": rng.randint(int(pri[0]), int(pri[1])) if isinstance(pri, list) else int(pri),
                         "survey_s": survey_s, "appear_s": appear})
        last_at = spec.get("last_at_s")
        late = [p for p in made if p["appear_s"] > 0.0]
        if spec.get("late_near_gcs") and late:
            # Same sites, same times: the later a report comes in, the nearer its site, so a site
            # reported late can still be surveyed and the fleet landed before the mission ends.
            gx, gy = self.sc["gcs"]["position_m"][:2]
            times = sorted(p["appear_s"] for p in late)
            for site, when in zip(sorted(late, key=lambda p: -math.dist(p["pos_m"][:2], (gx, gy))), times):
                site["appear_s"] = when
        if last_at is not None and late:
            latest = max(late, key=lambda p: p["appear_s"])
            if spec.get("last_near_gcs"):
                # The final report comes from the site nearest the GCS: a far chain cannot be
                # built, surveyed and folded home in the minutes left before the mission ends.
                gx, gy = self.sc["gcs"]["position_m"][:2]
                chosen = min(late, key=lambda p: math.dist(p["pos_m"][:2], (gx, gy)))
                chosen["appear_s"], latest["appear_s"] = latest["appear_s"], chosen["appear_s"]
                latest = chosen
            latest["appear_s"] = float(last_at)
        self.sc["pois"].extend(made)
        self.sc["pois"].sort(key=lambda p: p["appear_s"])
        if self.sc["mission"].get("detection_at_gcs"):
            for poi in self.sc["pois"]:
                poi["coverable"] = self._coverable(poi)
        path = os.path.join(self.run_dir, "target_field.json")
        with open(path, "w", encoding="utf-8") as fh:
            json.dump({"seed": self.seed if seed is None else int(seed), "targets": self.sc["pois"]}, fh, indent=2)
        self.get_logger().info(f"target field: {len(made)} sites drawn "
                               f"({at_start} from t=0, the rest in {window[0]:.0f}-{window[1]:.0f} s) "
                               f"-> target_field.json")

    def _assign_marker_ids(self) -> None:
        """Each site carries one ArUco plate. The scheduled sites take ids 0..n-1 in a seeded
        shuffle (a new layout every run, like the organisers' ids 0-9); emergency PoIs take
        the next free ids. The ids are ground truth: the swarm is never told them, the GCS
        reads them off the survey image."""
        if not self.aruco["enabled"]:
            return
        pois = [p for p in self.sc["pois"] if p.get("marker_id") is None]
        ids = list(range(len(pois)))
        random.Random(self.seed * 7919 + 17).shuffle(ids)
        for poi, mid in zip(sorted(pois, key=lambda p: p["id"]), ids):
            poi["marker_id"] = mid
        self.next_marker_id = max((p["marker_id"] for p in self.sc["pois"]), default=-1) + 1
        path = os.path.join(self.run_dir, "target_field.json")
        if os.path.isfile(path):
            with open(path, encoding="utf-8") as fh:
                field = json.load(fh)
            by_id = {p["id"]: p.get("marker_id") for p in self.sc["pois"]}
            for p in field.get("targets", []):
                p["marker_id"] = by_id.get(p["id"])
            field["aruco"] = {"dictionary": self.aruco["dictionary"]}
            with open(path, "w", encoding="utf-8") as fh:
                json.dump(field, fh, indent=2)

    def _marker_model(self, poi: dict) -> str:
        """SDF file for a PoI's ground target: the red plate, and on it a white board with
        the site's ArUco marker (texture written next to the SDF)."""
        mid = poi.get("marker_id")
        if not self.aruco["enabled"] or mid is None:
            return self.marker_sdf
        import cv2
        from ..camera_vision import aruco_plate_image
        folder = os.path.join(self.run_dir, "markers")
        os.makedirs(folder, exist_ok=True)
        png = os.path.abspath(os.path.join(folder, f"aruco_{mid}.png"))
        sdf_path = os.path.abspath(os.path.join(folder, f"aruco_{mid}.sdf"))
        if not os.path.isfile(sdf_path):
            img = aruco_plate_image(mid, self.aruco["dictionary"], 600, float(self.aruco["marker_frac"]))
            cv2.imwrite(png, cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
            plate, board = float(self.aruco["plate_m"]), float(self.aruco["board_m"])
            with open(sdf_path, "w", encoding="utf-8") as fh:
                fh.write(ARUCO_SDF.format(mid=mid, plate=plate, board=board, png=png))
        return sdf_path

    # ---------------------------------------------------------------- clock
    def _on_status(self, uid: str, msg: String) -> None:
        try:
            body = json.loads(msg.data)
        except ValueError:
            return
        self.states[uid] = body.get("state", "")
        self.status[uid] = body

    # ---------------------------------------------------------------- target selectors
    def _resolve_target(self, selector):
        """The console names a UAV (or '*' for every link); anything else is refused."""
        if selector in (None, "*") or selector in self.instances:
            return selector
        return None

    def _mission_t(self) -> float:
        return now_s(self) - self.t0

    def _tick(self) -> None:
        if now_s(self) <= 0.0:
            return
        if self.t0 is None:
            if all(self.states.get(u) in READY_STATES for u in self.instances):
                self.t0 = now_s(self)
                msg = String()
                msg.data = dumps({"t0": self.t0})
                self.clock_pub.publish(msg)
                self.events.emit("MISSION_CLOCK_START", t0=round(self.t0, 2))
            return
        mt = self._mission_t()
        while self.pending_pois and self.pending_pois[0]["appear_s"] <= mt:
            self._appear(self.pending_pois.pop(0))

    # ---------------------------------------------------------------- PoIs
    def _spawn_initial(self) -> None:
        for p in self.sc["pois"]:
            if p["appear_s"] <= 0.0:
                self._spawn_marker(p, retries=30)

    def _spawn_marker(self, poi: dict, retries: int = 5) -> None:
        if poi["id"] in self.spawned:
            return
        x, y = poi["pos_m"][:2]
        req = (f'sdf_filename: "{self._marker_model(poi)}", name: "poi_{poi["id"]}", '
               f'pose: {{position: {{x: {x}, y: {y}, z: 0.0}}}}')
        cmd = ["gz", "service", "-s", f"/world/{self.world}/create", "--reqtype", "gz.msgs.EntityFactory",
               "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", req]
        for _ in range(retries):
            try:
                out = subprocess.run(cmd, capture_output=True, text=True, timeout=15).stdout
            except subprocess.TimeoutExpired:
                out = ""
            if "true" in out:
                self.spawned.add(poi["id"])
                self.get_logger().info(f"PoI marker {poi['id']} spawned at ({x}, {y})")
                return
            time.sleep(2.0)
        self.get_logger().error(f"could not spawn PoI marker {poi['id']}")

    def _site_in_coverage(self, poi):
        return self._coverable(poi) and self._coverable({"id": poi["id"], "pos_m": poi["pos_m"]})

    def _coverable(self, poi):
        logic = self.sc["gcs_logic"]
        budget = min(logic["max_relays"], len(self.sc["uavs"]) - 1)
        point = (*poi.get("reported_m", poi["pos_m"]), logic["survey_alt_m"])
        return self.relay.decide(poi["id"], self.mast, point, budget).mode == LIVE

    def _appear(self, poi: dict) -> None:
        if poi["id"] not in self.spawned:
            threading.Thread(target=self._spawn_marker, args=(poi,), daemon=True).start()
        body = {"id": poi["id"], "reported_m": poi.get("reported_m", poi["pos_m"]),
                "priority": poi["priority"], "survey_s": poi["survey_s"],
                "emergency": bool(poi.get("emergency"))}
        self.appeared[poi["id"]] = poi
        msg = String()
        msg.data = dumps(body)
        coverable = poi.get("coverable", True)
        if "coverable" not in poi and self.sc["mission"].get("detection_at_gcs"):
            coverable = self._coverable(poi)
        if coverable:
            self.poi_pub.publish(msg)
        self.events.emit("POI_APPEARED", poi_id=poi["id"], true_pos=poi["pos_m"], reported=body["reported_m"],
                         priority=poi["priority"], coverable=coverable, emergency=bool(poi.get("emergency")),
                         marker_id=poi.get("marker_id"),
                         mission_t=round(self._mission_t(), 1) if self.t0 is not None else 0.0)

    def _emergency_site(self) -> list:
        """A console emergency PoI without a position: a clear spot inside the search area,
        away from the trees and the other sites, inside relay coverage when one exists."""
        spec = self.sc.get("emergency") or {}
        area = self.map.mission_area if self.map is not None and self.map.mission_area else None
        if area is None:
            tg = self.sc.get("targets") or {}
            area = tg.get("region_m") or [-200.0, 200.0, -200.0, 200.0]
        x0, x1, y0, y1 = (float(v) for v in area)
        inset = float(spec.get("inset_m", 15.0))
        region = (x0 + inset, y0 + inset, x1 - inset, y1 - inset)
        taken = [p["pos_m"] for p in self.sc["pois"]]
        fallback = None
        for _ in range(200):
            pos = None
            if self.map is not None:
                pos = self.map.ground_free_point(self.rng, region, float(spec.get("min_tree_m", 6.0)),
                                                 taken, float(spec.get("min_separation_m", 15.0)))
            if pos is None:
                pos = [round(self.rng.uniform(region[0], region[2]), 1),
                       round(self.rng.uniform(region[1], region[3]), 1)]
            fallback = fallback or pos
            if not self.sc["mission"].get("detection_at_gcs") or self._coverable({"id": "E?", "pos_m": pos}):
                return [float(pos[0]), float(pos[1])]
        return [float(fallback[0]), float(fallback[1])]

    # ---------------------------------------------------------------- disturbances
    def _on_request(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except ValueError:
            self.get_logger().error(f"bad inject request: {msg.data}")
            return
        if ev.get("source") != "control_panel":
            self.get_logger().warn(f"refused '{ev.get('type')}': disturbances can only be injected "
                                   f"from the control console")
            return
        self._execute(ev)

    def _execute(self, ev: dict) -> None:
        kind = ev.get("type")
        ev["hidden"] = True            # the swarm is never told in advance
        if "target" in ev:
            selector = ev["target"]
            ev["target"] = self._resolve_target(selector)
            if ev["target"] is None:
                self.get_logger().warn(f"{kind}: no UAV matches '{selector}' now - skipped")
                return
            if selector != ev["target"]:
                ev["selector"] = selector
            if kind in ("uav_failure", "battery"):
                healthy = [u for u in self.instances if u not in self.removed and u != ev["target"]]
                if not healthy:
                    self.get_logger().warn(f"{kind}: {ev['target']} is the last healthy UAV - skipped")
                    return
                self.removed.add(ev["target"])
        if kind == "new_poi":
            if not ev.get("id"):
                self.console_poi_count += 1
                ev["id"] = f"E{self.console_poi_count}"
            if not ev.get("pos_m"):
                ev["pos_m"] = self._emergency_site()
                ev["random_site"] = True
            ev["emergency"] = True
        self.events.emit("DISTURBANCE", kind=kind,
                         mission_t=round(self._mission_t(), 1) if self.t0 else None,
                         **{k: v for k, v in ev.items() if k != "type"})
        if kind == "new_poi":
            if not ev.get("reported_m"):
                # a field report is never exact: offset it like the scenario's own PoIs
                ang, off = self.rng.uniform(0, 6.283), self.rng.uniform(3.0, 8.0)
                ev["reported_m"] = [round(ev["pos_m"][0] + off * math.cos(ang), 1),
                                    round(ev["pos_m"][1] + off * math.sin(ang), 1)]
            spec = self.sc.get("emergency") or {}
            poi = {"id": ev["id"], "pos_m": ev["pos_m"], "reported_m": ev["reported_m"],
                   "priority": int(ev.get("priority") or spec.get("priority", 5)),
                   "survey_s": float(ev.get("survey_s") or spec.get("survey_s", 20.0)),
                   "appear_s": round(self._mission_t(), 1) if self.t0 is not None else 0.0,
                   "emergency": True}
            if self.aruco["enabled"]:
                if self.next_marker_id < int(self.aruco["ids"]):
                    poi["marker_id"] = self.next_marker_id
                    self.next_marker_id += 1
                else:
                    self.get_logger().warn(f"{poi['id']}: all {self.aruco['ids']} ArUco ids used - red plate only")
            self.sc["pois"].append(poi)
            self._appear(poi)
            return
        msg = String()
        msg.data = dumps(ev)
        self.inject_pub.publish(msg)
        if kind == "uav_failure":
            uav = self.instances.get(ev.get("target"))
            if uav:
                threading.Thread(target=self._force_disarm, args=(uav,), daemon=True).start()

    def _force_disarm(self, uav: dict) -> None:
        """Motor failure: emergency-stop the motors through MAVLink (MAVProxy output port)."""
        try:
            from pymavlink import mavutil
            port = 14550 + 10 * int(uav["instance"])
            mav = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=251)
            if mav.wait_heartbeat(timeout=15) is None:
                self.get_logger().error(f"uav_failure: no heartbeat from {uav['id']} on udp {port}")
                return
            for _ in range(5):
                mav.mav.command_long_send(uav["sysid"], 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                                          0, 0, 21196, 0, 0, 0, 0, 0)
                hb = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
                if hb and not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                    self.get_logger().warn(f"uav_failure: {uav['id']} motors stopped")
                    break
            mav.close()
        except Exception as exc:  # pragma: no cover
            self.get_logger().error(f"uav_failure: {exc}")


def main(args=None):
    rclpy.init(args=args)
    spin(ScenarioManager())


if __name__ == "__main__":
    main()


# The ground target with an ArUco board: the 5 m red plate (seen by colour from far away)
# and on it a white board carrying the marker, both flat on the ground. The board is a
# textured plane; camera_vision.read_aruco also reads a mirrored texture.
ARUCO_SDF = """<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="aruco_plate_{mid}">
    <static>true</static>
    <link name="link">
      <visual name="plate">
        <pose>0 0 0.03 0 0 0</pose>
        <geometry><box><size>{plate} {plate} 0.04</size></box></geometry>
        <material>
          <ambient>0.85 0.05 0.05 1</ambient>
          <diffuse>0.85 0.05 0.05 1</diffuse>
          <emissive>0.25 0 0 1</emissive>
        </material>
      </visual>
      <visual name="board">
        <pose>0 0 0.06 0 0 0</pose>
        <geometry><plane><normal>0 0 1</normal><size>{board} {board}</size></plane></geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <emissive>0.35 0.35 0.35 1</emissive>
          <pbr><metal>
            <albedo_map>{png}</albedo_map>
            <roughness>1.0</roughness>
            <metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
