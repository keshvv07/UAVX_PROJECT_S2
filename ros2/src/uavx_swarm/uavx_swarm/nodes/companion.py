"""Execute local missions or ground-station-approved movements in Gazebo."""
from __future__ import annotations

import json
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, CameraInfo, Image
from std_msgs.msg import String
from uavx_interfaces.msg import NetworkState, PoiDetection, RadioPacket

from ..ap_client import ArduPilotClient
from ..common import (EVENT_QOS, SENSOR_QOS, EventBus, dist2, dumps, load_scenario,
                      now_s, spin, uav_by_id)
from ..mission_plan import ARRIVAL_M
from ..motion_watch import REACHED, STALLED, MoveWatch, WatchParams
from ..radio_endpoint import DEFAULT_TTL, RadioEndpoint, packet_age_s
from ..radio_model import RECONNECT_FRACTION, load_radio_params
from ..routing import RouteParams, RouteTable
from ..world_map import APRON_OPS_CEILING_M, WorldMap

AIRBORNE = {"TAKEOFF", "NAVIGATE", "SURVEY", "MOVE", "HOLD", "RETURN", "LANDING"}
WORKING = {"NAVIGATE", "SURVEY", "MOVE", "HOLD"}
FINAL = {"LANDED", "FAILED", "DONE"}
LEASHED = {"MOVE", "SURVEY", "HOLD"}
GROUND = {"BOOT", "PREFLIGHT", "READY", "ARMING"}
GROUND_STATES = GROUND | {"LANDED", "RECHARGE", "FAILED", "DONE"}
LEAD_MARGIN_M = 20.0         # two independent flights this close in distance-to-home: SYSID decides
YIELD_LIMIT_S = 20.0         # an independent flight held this long by certified traffic climbs

DEFAULTS = {
    "survey_s": 20.0,
    "arrival_radius_m": 2.0,
    "alt_tolerance_m": 1.5,
    "status_period_s": 1.0,
    "lost_link_s": 4.0,
    "separation_m": 25.0,
    "detection_radius_m": 15.0,
    "extra_search_s": 15.0,
    "start_delay_s": 0.0,
    "cruise_speed_mps": 5.0,
    "obstacle_clearance_m": 10.0,
    "recharge": {"enabled": False, "pad_s": 60.0, "to_pct": 100.0, "max_cycles": 3},
    "battery": {"endurance_min": 20.0, "initial_pct": 100.0, "cruise_penalty": 0.3,
                "critical_pct": 20.0, "reserve_pct": 8.0},
}


class FakeBattery:
    """The organisers' endurance limit as a battery (Q7: 20 minutes; Q8: adapt when it changes).

    One number, `endurance_min`, sets everything: hovering burns 100 % over exactly that
    long, and flying burns `cruise_penalty` more at cruise speed. Shrink it to 15 minutes
    and the return-home reserve and relay eligibility follow
    without another constant being touched.
    """

    def __init__(self, cfg: dict, cruise_speed: float):
        self.endurance_min = float(cfg.get("endurance_min", 20.0))
        self.pct = float(cfg.get("initial_pct", 100.0))
        self.hover = 100.0 / max(self.endurance_min, 0.1)
        self.penalty = float(cfg.get("cruise_penalty", 0.3))
        self.cruise_speed = max(cruise_speed, 0.1)
        self.used_pct = 0.0

    def update(self, dt: float, airborne: bool, speed: float) -> None:
        if airborne and dt > 0:
            rate = self.hover * (1.0 + self.penalty * min(speed / self.cruise_speed, 1.5))
            spend = rate * dt / 60.0
            self.pct = max(0.0, self.pct - spend)
            self.used_pct += spend

    def cost_pct(self, seconds: float, moving: bool = True) -> float:
        rate = self.hover * (1.0 + (self.penalty if moving else 0.0))
        return seconds / 60.0 * rate

    def needed_to_reach(self, dist_m: float, alt_m: float) -> float:
        return self.cost_pct(dist_m / self.cruise_speed + alt_m / 1.5 + 15.0)

    def reset(self, pct: float) -> None:
        self.pct = float(pct)


class Companion(Node):
    def __init__(self):
        super().__init__("companion")
        self.declare_parameter("scenario", "level1")
        self.declare_parameter("run_dir", ".")
        self.declare_parameter("uav_id", "uav1")
        self.sc = load_scenario(self.get_parameter("scenario").value)
        self.uav = uav_by_id(self.sc, self.get_parameter("uav_id").value)
        self.id = self.uav["id"]
        cfg = json.loads(json.dumps(DEFAULTS))
        for k, v in (self.sc.get("companion") or {}).items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
        for k, v in self.uav.get("companion", {}).items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
        self.cfg = cfg
        self.mode = self.sc["mission"].get("mode", "local")
        self.connected_policy = self.mode == "gcs"
        self.alt = float(self.uav["cruise_alt_m"])
        self.pad = tuple(self.uav["pad_m"][:2])
        self.gcs_id = self.sc["gcs"].get("id", "gcs")
        self.gcs_pos = tuple(self.sc["gcs"]["position_m"])

        self.ap = ArduPilotClient(self, self.uav["sysid"])
        self.events = EventBus(self, self.id)
        self.battery = FakeBattery(cfg["battery"], cfg["cruise_speed_mps"])
        self.map = WorldMap.for_scenario(self.sc)
        self.use_radio = "radio_net" in self.sc["components"]
        self.r_comm = load_radio_params(self.sc).max_range_m
        # A lost-link reconnect stops once its next hop is this close (85 m at R_COMM 100 m).
        self.reconnect_comfort_m = RECONNECT_FRACTION * self.r_comm
        self.route = RouteTable(self.id, self.gcs_id, RouteParams(**(self.sc.get("routing") or {})),
                                max_range_m=self.r_comm)
        self.radio = RadioEndpoint(self, self.id, self._on_radio, self._on_acked,
                                   next_hop=self._next_hop, on_any=self._on_any_frame,
                                   on_forward=self._on_forward,
                                   ttl=max(DEFAULT_TTL, self.route.p.max_hops)) if self.use_radio else None

        self.state = "BOOT"
        self.state_t = 0.0
        self.tasks: list[dict] = self._local_plan() if self.mode == "local" else []
        self.task_version = -1
        self.current: dict | None = None
        self.done_ids: list[str] = []
        self.reported: dict[str, dict] = {}
        self.detections: dict[str, list] = {}
        self.return_reason = ""
        self.battery_rth_requested = False
        self.future = None
        self.next_cmd_t = 0.0
        self.last_t = None
        self.was_airborne = False
        self.last_gcs_hb = -1e9
        self.link_ok = False
        self.link_lost_t = None
        self.peers: dict[str, dict] = {}
        self.yielding = False
        self.max_speed = 0.0
        self.max_alt = 0.0
        self.takeoff_t = None
        self.wp_arrive_t = None
        self.path: list = []
        self.path_goal = None
        self.relay_point: tuple | None = None
        self.on_station = False
        self.motion_done = None
        self.takeoff_alt = self.alt
        self.forwarded = 0
        self.recharges = 0
        self.recharge_t = 0.0
        self.flight_s = 0.0
        self.hold_point = None
        self.move_stop = None
        self.leash_pos = None
        ap = self.sc.get("ap_params") or {}
        self.watch_params = WatchParams(speed_mps=float(ap.get("WP_SPD", 10.0)),
                                        climb_mps=float(ap.get("WP_SPD_UP", 3.0)),
                                        descent_mps=float(ap.get("WP_SPD_DN", 2.0)))
        self.move_watch: MoveWatch | None = None
        self.motion_outcome = None        # "reached" | "stalled" | "landed" for motion_done
        self.motion_error_m = None
        self.battery_rth_t = None
        self.pad_tol_m = float((self.sc.get("pass") or {}).get("pad_error_m", 3.0))
        self.leash_t = 0.0
        self.reconnecting = False
        self.last_reconnect_t = None
        relay_alt = float((self.sc.get("relay") or {}).get("relay_alt_m", 55.0))
        self.fence_top_m = (self.map.fence_alt_m if self.map is not None else 100.0) - 4.0
        self.transit_alt = min(self.fence_top_m, relay_alt + 25.0)
        self.transit_boost = 0.0
        self.yield_since = None
        self.leash_recover_s = float((self.sc.get("gcs_logic") or {}).get("lost_timeout_s", 45.0))

        if self.sc["mission"].get("detection_at_gcs"):
            self.camera_info = None
            self.last_image_t = -math.inf
            self.create_subscription(CameraInfo, f"/{self.id}/camera/camera_info",
                                     self._on_camera_info, SENSOR_QOS)
            self.create_subscription(Image, f"/{self.id}/camera/image", self._send_survey_image, SENSOR_QOS)
        else:
            self.create_subscription(PoiDetection, f"/{self.id}/poi_detections", self._on_detection, SENSOR_QOS)
        self.create_subscription(String, "/scenario/inject", self._on_inject, EVENT_QOS)
        self.status_pub = self.create_publisher(String, f"/{self.id}/companion/status", EVENT_QOS)
        self.batt_pub = self.create_publisher(BatteryState, f"/{self.id}/battery_sim", SENSOR_QOS)
        self.create_timer(0.2, self._tick)
        self.create_timer(float(cfg["status_period_s"]), self._broadcast_status)
        if self.radio:
            self.create_subscription(NetworkState, "/radio/network_state", self._on_network, EVENT_QOS)
            self.create_timer(0.5, self._route_tick)
        self.get_logger().info(
            f"companion {self.id}: mission mode '{self.mode}', {len(self.tasks)} on-board tasks, "
            f"cruise {self.alt:.0f} m, {self.battery.endurance_min:.0f} min endurance, "
            f"radio {'on' if self.use_radio else 'off'}")

    # ================================================================ plan
    def _local_plan(self) -> list[dict]:
        m = self.sc["mission"]
        tasks = []
        for i, wp in enumerate(m.get("waypoints_m", [])):
            tasks.append({"id": f"WP{i + 1}", "kind": "waypoint", "pos": [float(wp[0]), float(wp[1])],
                          "alt": float(wp[2]) if len(wp) > 2 else self.alt, "hover_s": float(m.get("hover_s", 0.0)),
                          "priority": 1})
        if m.get("survey_pois"):
            for p in self.sc["pois"]:
                if p.get("assigned_to", self.id) != self.id:
                    continue
                tasks.append(self._poi_task(p))
        return tasks

    def _poi_task(self, p: dict) -> dict:
        reported = p.get("reported_m", p["pos_m"])
        return {"id": p["id"], "kind": "survey", "pos": [float(reported[0]), float(reported[1])],
                "alt": float(p.get("survey_alt_m", self.alt)), "survey_s": float(p.get("survey_s", self.cfg["survey_s"])),
                "priority": int(p.get("priority", 1))}

    # ================================================================ helpers
    def _set(self, state: str, **info) -> None:
        if state != self.state:
            self.events.emit("STATE", state=state, prev=self.state, **info)
            if state in ("HOLD", "SURVEY"):
                # Latch the spot: re-commanding "where I am now" every 2 s lets any small
                # frame offset accumulate into a creep that can carry a UAV out of range.
                self.hold_point = self._pos() if self.ap.has_position else None
        self.state = state
        self.state_t = now_s(self)
        self.future = None
        self.next_cmd_t = 0.0

    def _pos(self):
        return self.ap.position if self.ap.has_position else (self.pad[0], self.pad[1], 0.0)

    def _every(self, period: float) -> bool:
        t = now_s(self)
        if t >= self.next_cmd_t:
            self.next_cmd_t = t + period
            return True
        return False

    def _arrived(self, target, alt) -> bool:
        e, n, z = self._pos()
        return dist2((e, n), target) < self.cfg["arrival_radius_m"] and abs(z - alt) < self.cfg["alt_tolerance_m"]

    # ================================================================ main loop
    def _tick(self) -> None:
        t = now_s(self)
        if t <= 0.0:
            return
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        airborne = self.ap.armed and self.ap.flying
        self.battery.update(dt, airborne, self.ap.ground_speed)
        if airborne:
            self.flight_s += dt
        if self.ap.has_position and airborne:
            self.max_speed = max(self.max_speed, self.ap.ground_speed)
            self.max_alt = max(self.max_alt, self._pos()[2])
        if self.radio:
            self.radio.tick()
            self._update_link(t)
        for reset in getattr(self.ap, "new_frame_resets", list)():
            # ArduPilot moved HOME (arming) or reset its EKF: the world offset followed it.
            self.events.emit("POSITION_FRAME_RESET", state=self.state, **reset)

        if self.state == "RECHARGE":
            self._st_recharge()
            return
        if self.state in FINAL:
            return
        # the vehicle stopped flying without being told to land: crash / motor failure
        if self.state in AIRBORNE and self.state != "LANDING" and self.was_airborne and not self.ap.armed:
            self._fail("disarmed in flight")
            return
        if self.state in AIRBORNE:
            # only a vehicle that really got off the ground can "fail in flight"
            # (ArduPilot also auto-disarms a GUIDED vehicle whose take-off was refused)
            if self.ap.has_position and self._pos()[2] > 3.0:
                self.was_airborne = True
            if self.state != "LANDING" and self.ap.mode_name in ("RTL", "LAND", "SMART_RTL") and t - self.state_t > 3.0:
                self.events.emit("AUTOPILOT_TOOK_OVER", mode=self.ap.mode_name)
                if self.ap.mode_name in ("RTL", "SMART_RTL") and not self.return_reason:
                    self.return_reason = "autopilot return"
                self._set("LANDING", reason=f"autopilot {self.ap.mode_name}")
            if self.state not in ("RETURN", "LANDING") and not self.return_reason:
                if not self.connected_policy:
                    self._check_battery()
                else:
                    self._request_connected_rth()
                    self._autonomous_rth_check(t)
                    if self.state != "RETURN" and self.battery.pct <= 1.0:
                        # The GCS sequences routine returns. Land locally if the pack is exhausted.
                        self.events.emit("BATTERY_LAND_EMERGENCY", battery_pct=self.battery.pct)
                        self.return_reason = "battery emergency"
                        self.ap.set_mode("LAND")
                        self._set("LANDING")
            if self.connected_policy and self._leash():
                return
        handler = getattr(self, f"_st_{self.state.lower()}", None)
        if handler:
            handler()

    # ================================================================ states
    def _st_boot(self) -> None:
        if self.ap.connected and self.ap.has_position and self.ap.services_ready():
            self._set("PREFLIGHT")

    def _st_preflight(self) -> None:
        if self.future is not None and self.future.done():
            ok = self.future.result().success
            self.future = None
            if ok:
                self._set("READY")
                return
        if self.future is None and self._every(2.0):
            self.future = self.ap.prearm_check()

    def _st_ready(self) -> None:
        if self.mode == "local":
            if now_s(self) - self.state_t >= float(self.cfg["start_delay_s"]):
                self.events.emit("MISSION_START", tasks=[x["id"] for x in self.tasks])
                self._set("ARMING")
        elif self.tasks and self._connected():
            task = self.tasks[0]
            if task["kind"] == "land":
                self.tasks = []
                self.motion_done = task["id"]
                self._set("LANDED", reason=task["reason"])
            elif task["kind"] == "recharge":
                if self.ap.armed or self.ap.flying:
                    return
                self.tasks = []
                self.motion_done = task["id"]
                self.return_reason = "battery"
                if self._recharge_allowed():
                    self._begin_recharge()
                else:
                    self.return_reason = ""
            elif task["kind"] == "move":
                self.takeoff_alt = task["alt"]
                self._set("ARMING")

    def _st_arming(self) -> None:
        if self.connected_policy and (not self.tasks or not self._connected()):
            return
        if self.ap.mode_name != "GUIDED":
            if self._every(2.0):
                self.ap.set_mode("GUIDED")
        elif not self.ap.armed:
            if self._every(3.0):
                self.ap.arm(True)
        else:
            self.ap.takeoff(self.takeoff_alt)
            self.takeoff_t = now_s(self)
            self._set("TAKEOFF", alt=self.takeoff_alt)
        if now_s(self) - self.state_t > 90.0:
            self.events.emit("ARMING_TIMEOUT", mode=self.ap.mode_name)
            self._set("PREFLIGHT")

    def _st_takeoff(self) -> None:
        z = self._pos()[2]
        if not self.ap.armed and not self.was_airborne and now_s(self) - self.state_t > 2.0:
            self.events.emit("TAKEOFF_RETRY", reason="disarmed on the ground")
            self._set("ARMING")
            return
        commanded_launch = self.connected_policy and self.tasks and self.tasks[0].get("takeoff")
        if z >= self.takeoff_alt - self.cfg["alt_tolerance_m"] and (
                not commanded_launch or self._motion_settled()):
            self.events.emit("AIRBORNE", alt=round(z, 1), climb_s=round(now_s(self) - self.takeoff_t, 1))
            if commanded_launch:
                # Guided takeoff already finished the vertical leg. Use the
                # current airborne position for the next guarded waypoint.
                self.motion_done = self.tasks.pop(0)["id"]
            self._next_task()
            if commanded_launch and self.state == "HOLD":
                self.hold_point = None
                self._broadcast_status(urgent=True)
        elif z < 1.0 and now_s(self) - self.state_t > 5.0 and self._every(4.0):
            self.ap.takeoff(self.takeoff_alt)

    def _connected(self) -> bool:
        return bool(self.radio and self.route.connected)

    def _leash(self) -> bool:
        """Hold on an actual loss; issuing more flight commands requires a live route."""
        if self.state not in LEASHED or not self.radio:
            return False
        t = now_s(self)
        if self._connected():
            if self.reconnecting and not self._link_comfortable():
                # Heard again, but at the edge of radio range: keep closing on home until the
                # next hop is comfortably inside it, so the next relay move cannot cut it off.
                self._fly_home_yielding()
                return True
            if self.reconnecting:
                # Back in contact with margin. Stop and report at once: the GCS protects a live
                # link only from a position it knows. The leg the GCS wrote off is dropped; a
                # fresh plan follows.
                self.events.emit("LEASH_CLEAR", hops=self.route.hops, next_hop=self.route.next_hop,
                                 held_s=round(t - self.leash_t, 1), reconnected=True)
                self.reconnecting = False
                self.last_reconnect_t = t
                self.leash_pos = None
                self.next_cmd_t = 0.0
                self.tasks = []
                self.current = None
                e, n, z = self._pos()
                self.ap.goto(e, n, z)
                self._set("HOLD")
                self._broadcast_status(urgent=True)
                return False
            if self.leash_pos is not None:
                self.events.emit("LEASH_CLEAR", hops=self.route.hops, next_hop=self.route.next_hop,
                                 held_s=round(t - self.leash_t, 1), reconnected=False)
                self.leash_pos = None
                self.next_cmd_t = 0.0
            return False
        if self.leash_pos is None:
            self.leash_pos = self._pos()
            self.leash_t = t
            self.next_cmd_t = 0.0
            self.events.emit("LEASH_HOLD", pos=list(self.leash_pos), task=self.current["id"] if self.current else None)
        relapse = self.last_reconnect_t is not None and t - self.last_reconnect_t < 120.0
        if self.reconnecting or relapse or t - self.leash_t >= self.leash_recover_s:
            # Lost-link procedure: past the GCS's own loss timeout a short outage is over, so
            # stop holding and close on home until a relay or the mast is heard again
            # (a relay that failed behind it stranded UAV1 and UAV2 for 600 s otherwise).
            if not self.reconnecting:
                self.reconnecting = True
                self.path_goal = None
                self.events.emit("LEASH_RECONNECT", held_s=round(t - self.leash_t, 1), relapse=relapse,
                                 task=self.current["id"] if self.current else None)
                self._broadcast_status(urgent=True)
            self._fly_home_yielding()
            return True
        if self._every(0.5):
            self.ap.goto(*self.leash_pos)
        return True

    def _link_comfortable(self) -> bool:
        """Next hop well inside radio range, or already over the apron (as close to the mast
        as a flight home gets; the independent layer itself is 75 m above it)."""
        if dist2(self._pos(), self.pad) <= 20.0:
            return True
        hop = self.route.next_hop
        d = self.route.link_range.get(hop, (0.0, 0.0))[0] if hop else math.inf
        return d <= self.reconnect_comfort_m

    def _independent_alt(self) -> float:
        """Flights home outside GCS control (RETURN, lost-link reconnect) use their own
        layer above the relay stations, so they are vertically separated from every
        certified leg; only the final descent over the pad leaves it."""
        return min(self.fence_top_m, self.transit_alt + self.transit_boost)

    def _fly_home_yielding(self) -> None:
        if self._separation_hold():
            if self._every(1.0):
                e, n, z = self._pos()
                self.ap.goto(e, n, z)
            self.path_goal = None
        else:
            self._fly_to(self.pad, self._independent_alt())

    def _next_task(self) -> None:
        self.current = None
        if self.return_reason:
            self._set("RETURN", reason=self.return_reason)
            return
        if not self.tasks:
            if self.mode == "local":
                self.return_reason = "mission complete"
                self._set("RETURN", reason=self.return_reason)
            else:
                self._set("HOLD")
            return
        self.current = task = self.tasks.pop(0)
        if task["kind"] == "move":
            self.relay_point = None
            self.on_station = False
            self.move_stop = None
            start = self._pos()
            self._set("MOVE", task=task["id"], target=task["pos"], alt=task["alt"])
            self.move_watch = MoveWatch(start, (*task["pos"], task["alt"]), self.state_t,
                                        task.get("arrival_m", ARRIVAL_M), self.watch_params)
            if self._connected():
                self.ap.goto(*task["pos"], task["alt"])
                self.next_cmd_t = self.state_t + 1.0
        elif task["kind"] == "return":
            # The GCS releases this aircraft from the connected envelope to protect its
            # battery: fly home on a clearance-planned path and land on the pad.
            self.relay_point = None
            self.on_station = False
            self.return_reason = task.get("reason", "battery")
            self.path_goal = None
            self._set("RETURN", reason=self.return_reason, task=task["id"])
        elif task["kind"] == "land":
            self.return_reason = task["reason"]
            if self._pos()[2] >= 1.0 and not self._over_pad(self.pad_tol_m):
                # Land only on the launch pad: centre over it first.
                self.path_goal = None
                self._set("RETURN", reason=self.return_reason, task=task["id"])
                return
            self.ap.set_mode("LAND")
            self._set("LANDING", reason=self.return_reason)
        elif self.connected_policy:
            # The guarded move already put the UAV at the survey position.
            self._set("SURVEY", task=task["id"])
            self.events.emit("SURVEY_START", task=task["id"])
        else:
            self._set("NAVIGATE", task=task["id"], target=task["pos"])

    def _st_move(self) -> None:
        task = self.current
        point = (*task["pos"], task["alt"])
        t = now_s(self)
        position = self._pos()
        settled = self._motion_settled()
        if self.move_watch is None or self.move_watch.target != tuple(float(v) for v in point):
            self.move_watch = MoveWatch(position, point, self.state_t, task.get("arrival_m", ARRIVAL_M),
                                        self.watch_params)
        if self.move_stop is not None:
            if t - self.move_stop >= 1.0 and settled:
                # A stalled leg ends with an explicit outcome: the GCS must not mistake a
                # stop short of the goal for an arrival and re-issue the identical leg.
                self.motion_done = task["id"]
                self.motion_outcome = STALLED
                self.motion_error_m = round(math.dist(self._pos(), point), 2)
                self._next_task()
                if self.state == "HOLD":
                    self.hold_point = None
                    self._broadcast_status(urgent=True)
            elif self._every(0.5):
                self.ap.velocity(0.0, 0.0, 0.0)
            return
        outcome = self.move_watch.update(t, position, settled)
        if outcome == REACHED:
            self.motion_done = task["id"]
            self.motion_outcome = REACHED
            self.motion_error_m = round(self.move_watch.error_m, 2)
            if task.get("relay"):
                self.relay_point, self.on_station = point, True
                self.events.emit("RELAY_ON_STATION", point=list(point), serves=task["serves"],
                                 cost=self.route.advert()["cost"])
            self._next_task()
            # Keep the accepted setpoint so a small EKF offset does not move a settled relay.
            if self.state == "HOLD":
                self.hold_point = point
                self._broadcast_status(urgent=True)
        elif outcome == STALLED:
            # Let the GCS replan only after this aircraft has come to a stop.
            self.move_stop = t
            self.events.emit("MOVE_STALLED", task=task["id"], position=position, target=point,
                             error_m=round(self.move_watch.error_m, 2),
                             best_error_m=round(self.move_watch.best_m, 2),
                             elapsed_s=round(t - self.state_t, 1), reason=self.move_watch.reason)
            self.ap.velocity(0.0, 0.0, 0.0)
        elif self._every(1.0):
            # The GCS checked this straight segment. An independent detour here
            # could leave its certified radio envelope.
            self.ap.goto(*point)

    def _motion_settled(self) -> bool:
        return self.ap.ground_speed < 0.8 and abs(self.ap.vertical_speed) < 0.8

    def _complete_current(self, outcome: str) -> None:
        task = self.current
        self.done_ids.append(task["id"])
        est = self._estimate(task["id"])
        self.events.emit("TASK_DONE", task=task["id"], kind=task["kind"], outcome=outcome, estimate=est)
        if self.radio and task["kind"] == "survey":
            self.radio.send(self.gcs_id, "TASK_DONE", {"poi_id": task["id"], "kind": "survey",
                                                       "outcome": outcome, "estimate": est,
                                                       "t": now_s(self)}, reliable=True)
        self._next_task()

    def _estimate(self, poi_id: str):
        pts = self.detections.get(poi_id)
        if not pts:
            return None
        return [round(sum(p[0] for p in pts) / len(pts), 2), round(sum(p[1] for p in pts) / len(pts), 2)]

    def _separation_hold(self) -> bool:
        """Yield rule: the higher SYSID holds while a peer is too close. An aircraft flying
        its own way home (RETURN, lost-link reconnect) also yields to every peer that is
        flying a GCS-certified leg, since those do not yield."""
        me = self._pos()
        t = now_s(self)
        independent = self.state == "RETURN" or self.reconnecting
        for pid, peer in self.peers.items():
            if t - peer["t"] > 3.0:
                continue
            # An aircraft on the ground is no traffic: the scored separation only counts two
            # airborne aircraft, and on a 6 m pad grid a landed neighbour is always close.
            if peer.get("state") in GROUND_STATES or float(peer["pos"][2]) < 1.0:
                continue
            # Two pad operations on the 6 m pad grid keep the apron spacing, not 20 m.
            if (self.map is not None and self.map.in_apron_ops(*me)
                    and self.map.in_apron_ops(*peer["pos"][:3])):
                continue
            peer_independent = peer.get("state") == "RETURN" or peer.get("reconnecting")
            if independent and peer_independent:
                # Two aircraft flying home on their own: the one nearer the mast goes first and
                # opens the gap; the one behind holds. A sysid rule let the right-of-way
                # aircraft fly straight past the one holding for it (12 m in testing).
                # A peer's position is up to a status period old: at 10 m/s it looks ~10 m
                # further from home than it is, and two aircraft side by side would each think
                # they lead (a collision in the 14-UAV packet-loss run). Within that margin the
                # lower SYSID leads.
                mine_d, theirs_d = dist2(me, self.gcs_pos), dist2(peer["pos"], self.gcs_pos)
                if abs(mine_d - theirs_d) < LEAD_MARGIN_M:
                    ahead = self.uav["sysid"] < peer["sysid"]
                else:
                    ahead = mine_d < theirs_d
                if ahead:
                    continue
            elif peer["sysid"] > self.uav["sysid"] and not (independent and not peer_independent):
                continue
            p = peer["pos"]
            if dist2(me, p) < self.cfg["separation_m"] and abs(me[2] - p[2]) < 15.0:
                if not self.yielding:
                    self.events.emit("SEPARATION_HOLD", peer=pid, distance_m=round(dist2(me, p), 1))
                    self.yield_since = t
                self.yielding = True
                if (independent and not peer_independent and self.yield_since is not None
                        and t - self.yield_since >= YIELD_LIMIT_S
                        and self._independent_alt() < self.fence_top_m):
                    # Bounded yield: certified traffic may hover here for minutes. Climb a
                    # layer and pass over it instead of holding until the pack runs out.
                    self.transit_boost += 10.0
                    self.yield_since = t
                    self.path_goal = None
                    self.events.emit("SEPARATION_CLIMB", peer=pid, alt_m=round(self._independent_alt(), 1))
                    return False
                return True
        if self.yielding:
            self.events.emit("SEPARATION_CLEAR")
        self.yielding = False
        self.yield_since = None
        return False

    # ---------------------------------------------------------------- path following
    def _fly_to(self, target, alt: float, period: float = 1.0, radius: float | None = None) -> bool:
        """Fly an obstacle-free path to target at height alt; True once there.

        With a 3-D map the companion plans around every obstacle taller than alt minus the
        clearance (A*, world_map.py) and feeds ArduPilot one leg at a time; without a map
        the path is the straight line. Re-plans whenever the target changes.
        """
        goal = (round(float(target[0]), 1), round(float(target[1]), 1), round(float(alt), 1))
        if goal != self.path_goal:
            e, n, _ = self._pos()
            if self.map is not None:
                self.path = self.map.plan((e, n), goal[:2], alt, self.cfg["obstacle_clearance_m"])
            else:
                self.path = [goal[:2]]
            self.path_goal = goal
            self.next_cmd_t = 0.0
            if len(self.path) > 1:
                self.events.emit("PATH_PLANNED", goal=list(goal), legs=len(self.path),
                                 path=[[round(p[0], 1), round(p[1], 1)] for p in self.path])
        e, n, _ = self._pos()
        while len(self.path) > 1 and dist2((e, n), self.path[0]) < 4.0:
            self.path.pop(0)             # intermediate waypoint passed: next leg straight away
            self.next_cmd_t = 0.0
        wp = self.path[0]
        if self._every(period):
            self.ap.goto(wp[0], wp[1], alt)
        if len(self.path) > 1:
            return False
        if radius is None:
            return self._arrived(wp, alt)
        return dist2((e, n), wp) < radius and abs(self._pos()[2] - alt) < max(self.cfg["alt_tolerance_m"], 3.0)

    # ---------------------------------------------------------------- airborne states
    def _st_navigate(self) -> None:
        task = self.current
        if self._separation_hold():
            if self._every(1.0):
                e, n, _ = self._pos()
                self.ap.goto(e, n, task["alt"])
            self.path_goal = None        # re-plan from wherever the hold leaves us
            return
        if self._fly_to(task["pos"], task["alt"]):
            if task["kind"] == "waypoint":
                if self.wp_arrive_t is None:
                    self.wp_arrive_t = now_s(self)
                if now_s(self) - self.wp_arrive_t >= task.get("hover_s", 0.0):
                    self.wp_arrive_t = None
                    self._complete_current("reached")
            else:
                self.events.emit("SURVEY_START", task=task["id"])
                self._set("SURVEY", task=task["id"])

    def _st_survey(self) -> None:
        task = self.current
        if self.connected_policy:
            if self.hold_point is not None and self._every(1.0):
                self.ap.goto(*self.hold_point)
        else:
            self._fly_to(task["pos"], task["alt"])
        elapsed = now_s(self) - self.state_t
        found = task["id"] in self.reported
        if elapsed >= task["survey_s"] and (found or elapsed >= task["survey_s"] + self.cfg["extra_search_s"]):
            self._complete_current("surveyed" if found else "not_found")

    def _st_hold(self) -> None:
        if self.tasks:
            self._next_task()
        elif self._every(1.0):
            if self.hold_point is not None:
                self.ap.goto(*self.hold_point)
            elif self.connected_policy:
                self.ap.velocity(0.0, 0.0, 0.0)

    def _pad_errors(self) -> tuple[float, float | None]:
        """Horizontal distance to the launch pad from the world estimate and from GPS."""
        e, n, _ = self._pos()
        gps = self.ap.gps_position if hasattr(self.ap, "gps_position") else None
        return dist2((e, n), self.pad), (None if gps is None else dist2(gps, self.pad))

    def _over_pad(self, radius_m: float) -> bool:
        """Both the estimate and the raw GPS fix agree the aircraft is over its own pad."""
        est, gps = self._pad_errors()
        return est <= radius_m and (gps is None or gps <= radius_m + 0.5)

    def _st_return(self) -> None:
        if self.battery.pct <= 1.0 and self.return_reason != "battery emergency":
            # Last resort only: the pack ran out on the way home.
            self.events.emit("BATTERY_LAND_EMERGENCY", battery_pct=self.battery.pct, state="RETURN")
            self.return_reason = "battery emergency"
            self.ap.set_mode("LAND")
            self._set("LANDING")
            return
        if self._separation_hold():
            if self._every(1.0):
                e, n, z = self._pos()
                self.ap.goto(e, n, z)
            self.path_goal = None
            return
        over = self._over_pad(min(1.5, 0.5 * self.pad_tol_m))
        ops = APRON_OPS_CEILING_M if self.map is not None and self.map.apron_ops else None
        # On a tight pad grid, come down to the apron-operations ceiling under the separation
        # check above (GUIDED), and LAND only from there.
        self._fly_to(self.pad, ops if (over and ops is not None) else self._independent_alt())
        # Descend only over the launch pad: LAND holds position on the way down, so the
        # touchdown stays inside the pad tolerance and the pad charger can be used.
        if over and (ops is None or self._pos()[2] <= ops + 1.5):
            self.ap.set_mode("LAND")
            self._set("LANDING")

    def _st_landing(self) -> None:
        if not self.ap.armed and now_s(self) - self.state_t > 2.0:
            if self.current and self.current["kind"] in ("land", "return"):
                self.motion_done = self.current["id"]
                self.motion_outcome = "landed"
            self.current = None
            self.relay_point = None
            self.on_station = False
            est, gps = self._pad_errors()
            self.events.emit("LANDED", pad_error_m=round(est, 2),
                             gps_pad_error_m=None if gps is None else round(gps, 2),
                             on_pad=est <= self.pad_tol_m and (gps is None or gps <= self.pad_tol_m),
                             battery_pct=round(self.battery.pct, 1), flight_s=round(self.flight_s, 1),
                             max_speed_mps=round(self.max_speed, 2), max_alt_m=round(self.max_alt, 1),
                             tasks_done=self.done_ids, forwarded=self.forwarded, reason=self.return_reason)
            if self._recharge_allowed():
                self._begin_recharge()
            elif self.connected_policy and self.return_reason == "park":
                # A parked aircraft with a full pack or no charge cycles left can wait on the pad.
                self.return_reason = ""
                self.was_airborne = False
                self.takeoff_t = None
                self.path_goal = None
                self.events.emit("PARKED", battery_pct=round(self.battery.pct, 1))
                self._set("READY", parked=True)
            else:
                self._set("LANDED")
            return
        if self.ap.mode_name not in ("LAND", "RTL", "SMART_RTL") and self._every(3.0):
            self.ap.set_mode("LAND")

    def _st_landed(self) -> None:
        pass

    def _st_done(self) -> None:
        pass

    # ------------------------------------------------- recharge and relaunch
    def _recharge_allowed(self) -> bool:
        """A 20 minute aircraft cannot cover a mission whose PoIs appear over half an hour
        (Q7 against Q19), so a UAV that came home on its battery swaps and goes again."""
        rc = self.cfg.get("recharge") or {}
        if not rc.get("enabled") or self.mode == "local":
            return False
        if self.return_reason not in ("battery", "battery emergency", "lost link", "autopilot return", "park"):
            return False
        # Charge cycles are scarce (max_cycles): a routine park between jobs charges only a
        # pack that could not fly another far job; a battery return always charges.
        if self.return_reason == "park" and self.battery.pct >= min(float(rc.get("park_below_pct", 50.0)),
                                                                    float(rc.get("to_pct", 100.0))):
            return False
        # Charging happens on the aircraft's own launch pad only, after it has disarmed
        # there: an off-pad landing (even beside the pad) never charges.
        return (self.recharges < int(rc.get("max_cycles", 3)) and not self.ap.armed
                and self._over_pad(self.pad_tol_m))

    def _begin_recharge(self) -> None:
        self.recharge_t = now_s(self)
        rc = self.cfg.get("recharge") or {}
        full_s = float(rc.get("pad_s", 60.0))
        if rc.get("proportional"):
            # Charge what is missing and go: pad_s is a full charge, a top-up takes its share.
            missing = max(0.0, float(rc.get("to_pct", 100.0)) - self.battery.pct)
            self.recharge_s = max(float(rc.get("min_s", 15.0)), full_s * missing / 100.0)
        else:
            self.recharge_s = full_s
        self._set("RECHARGE", cycle=self.recharges + 1)

    def _st_recharge(self) -> None:
        rc = self.cfg["recharge"]
        if now_s(self) - self.recharge_t < getattr(self, "recharge_s", float(rc.get("pad_s", 60.0))):
            return
        self.recharges += 1
        self.flight_s = 0.0             # endurance is per sortie: a fresh pack, a fresh count
        self.battery.reset(float(rc.get("to_pct", 100.0)))
        self.battery_rth_requested = False
        self.return_reason = ""
        self.was_airborne = False
        self.takeoff_t = None
        self.path_goal = None
        self.events.emit("RECHARGED", cycle=self.recharges, battery_pct=round(self.battery.pct, 1))
        if self.radio:
            self.radio.send(self.gcs_id, "READY_AGAIN", {"battery": round(self.battery.pct, 1),
                                                         "cycle": self.recharges}, reliable=True)
        self._set("READY")
        # The GCS plans from status: announce the charged aircraft now, not on the next tick.
        self._broadcast_status(urgent=True)

    def _fail(self, reason: str) -> None:
        self.events.emit("UAV_FAILED", reason=reason, task=self.current["id"] if self.current else None)
        self._set("FAILED", reason=reason)
        if self.radio:
            self._broadcast_status(urgent=True)
            self.radio.enabled = False

    # ---------------------------------------------------------------- battery
    def _request_connected_rth(self) -> None:
        if self.battery_rth_requested or self.battery.pct > self.cfg["battery"]["critical_pct"]:
            return
        self.battery_rth_requested = True
        self.battery_rth_t = now_s(self)
        self.events.emit("BATTERY_RTH", battery_pct=round(self.battery.pct, 1), coordinated=True)
        self._broadcast_status(urgent=True)

    def _solo_return_need_pct(self) -> float:
        """Charge for a direct return from here: guarded detours, descent to 10 m, then
        ArduPilot LAND at 0.5 m/s, plus a settling allowance."""
        e, n, z = self._pos()
        cruise = max(float(self.cfg["cruise_speed_mps"]), 0.1)
        descent = max(self.watch_params.descent_mps, 0.1)
        layer = self._independent_alt()          # the independent return flies its own layer
        seconds = (1.2 * dist2((e, n), self.pad) / cruise + max(0.0, layer - z) / self.watch_params.climb_mps
                   + max(0.0, layer - 10.0) / descent + 20.0 + 15.0)
        return self.battery.cost_pct(seconds, moving=True)

    def _autonomous_rth_check(self, t: float) -> None:
        """Battery safety outranks the connected envelope.

        The GCS starts coordinated returns well before this point. If, for any reason, the
        charge falls to what a direct return needs plus half the touchdown reserve, the
        aircraft flies home on its own instead of holding until it lands wherever it is.
        """
        if self.state in ("RETURN", "LANDING") or self.return_reason or not self.was_airborne:
            return
        need = self._solo_return_need_pct()
        floor = need + 0.5 * float(self.cfg["battery"]["reserve_pct"])
        if self.battery.pct > floor:
            return
        self.events.emit("AUTONOMOUS_RTH", battery_pct=round(self.battery.pct, 1), needed_pct=round(need, 1),
                         floor_pct=round(floor, 1), task=self.current["id"] if self.current else None,
                         state=self.state)
        self.return_reason = "battery"
        self.tasks = []
        self.current = None
        self.relay_point = None
        self.on_station = False
        self.path_goal = None
        self._set("RETURN", reason="battery (autonomous)")
        self._broadcast_status(urgent=True)

    def _check_battery(self) -> None:
        e, n, z = self._pos()
        need = self.battery.needed_to_reach(dist2((e, n), self.pad), z)
        crit = self.cfg["battery"]["critical_pct"]
        reserve = self.cfg["battery"]["reserve_pct"]
        if self.battery.pct <= crit or self.battery.pct <= need + reserve:
            self.return_reason = "battery"
            self.events.emit("BATTERY_RTH", battery_pct=round(self.battery.pct, 1), needed_pct=round(need, 1),
                             endurance_min=self.battery.endurance_min)
            self.tasks = []
            self.current = None
            self.relay_point = None
            self._set("RETURN", reason="battery")

    # ================================================================ radio
    def _next_hop(self, final_dst: str) -> str:
        """Link-level next hop for a frame addressed to `final_dst`.

        Towards the GCS: the ETX table (routing.py). Towards anybody else - an ACK, a reply -
        the neighbour that node's own frames last arrived through, because the routing table
        only ever points one way, at the GCS.
        """
        if final_dst == "*":
            return "*"
        t = now_s(self)
        peer = self.route.neighbours.get(final_dst)
        direct = (peer is not None and self.route.link_available(final_dst) and peer.fresh(t, self.route.p.stale_s)
                  and peer.pdr >= self.route.p.min_usable_pdr)
        # A direct link at the edge of range loses to a routed path with margin.
        if direct and self.route.link_margin_ok(final_dst):
            return final_dst
        if final_dst == self.gcs_id:
            hop = self.route.next_hop
            return hop if hop or not direct else final_dst
        back = self.radio.reverse_hop(final_dst, t) if self.radio else ""
        hops = self.radio.reverse_hops(final_dst, t) if self.radio else []
        return self.route.pick_hop([*hops, final_dst if direct else "", self.route.next_hop]) or (
            back if self.route.link_available(back) else (self.route.next_hop or ""))

    def _on_any_frame(self, pkt: RadioPacket) -> None:
        """Measure the neighbour that put this frame on the air (direct frames only)."""
        if int(pkt.hops) == 0 and pkt.src != self.id and (pkt.final_dst or pkt.dst) == "*":
            self.route.on_frame(pkt.src, int(pkt.seq), now_s(self))

    def _on_forward(self, pkt: RadioPacket, hop: str) -> None:
        self.forwarded += 1
        if self.forwarded in (1, 10, 50) or self.forwarded % 100 == 0:
            self.events.emit("RELAYED", frames=self.forwarded, last_kind=pkt.kind,
                             src=pkt.src, to=hop)

    def _on_network(self, msg: NetworkState) -> None:
        if self.route.observe_links(msg.links, now_s(self)):
            self._route_tick()

    def _route_tick(self) -> None:
        t = now_s(self)
        was = self.route.connected
        if self.route.update(t) and self.state in WORKING:
            self.events.emit("ROUTE_CHANGED", next_hop=self.route.next_hop, hops=self.route.hops,
                             cost=self.route.advert()["cost"])
        if self.route.connected and not was:
            self.events.emit("ROUTE_UP", next_hop=self.route.next_hop, hops=self.route.hops,
                             buffered=self.radio.pending)
            self.radio.flush()
        elif was and not self.route.connected:
            self.events.emit("ROUTE_DOWN", buffered=self.radio.pending)

    def _update_link(self, t: float) -> None:
        ok = (self._connected() if self.sc["mission"].get("detection_at_gcs")
              else (t - self.last_gcs_hb) < self.cfg["lost_link_s"])
        if ok != self.link_ok:
            if ok:
                down = None if self.link_lost_t is None else round(t - self.link_lost_t, 1)
                self.events.emit("LINK_RESTORED", down_s=down, buffered=self.radio.pending)
                self.radio.flush()
            elif self.state in AIRBORNE or self.state == "READY":
                self.link_lost_t = t
                self.events.emit("LINK_LOST", pos=[round(v, 1) for v in self._pos()], buffered=self.radio.pending)
            self.link_ok = ok

    def _on_radio(self, pkt: RadioPacket, payload: dict) -> None:
        if pkt.kind == "HEARTBEAT" and pkt.src == self.gcs_id:
            self.last_gcs_hb = now_s(self)
            self.route.on_advert(self.gcs_id, 0.0, "", 0, now_s(self))
        elif pkt.kind == "STATUS" and pkt.src != self.gcs_id and (pkt.final_dst or pkt.dst) == "*":
            self.peers[pkt.src] = {"pos": payload.get("pos", [0, 0, 0]), "sysid": payload.get("sysid", 99),
                                   "connected": bool(payload.get("connected")), "t": now_s(self),
                                   "state": payload.get("state"), "reconnecting": bool(payload.get("reconnecting"))}
            route = payload.get("route") or {}
            cost = float(route["cost"]) if route.get("cost") is not None else math.inf
            self.route.on_advert(pkt.src, cost, route.get("next_hop", ""), int(route.get("hops", 0)), now_s(self))
        elif pkt.kind == "POI_CONFIRMED" and pkt.src == self.gcs_id:
            self.reported[payload["poi_id"]] = payload
        elif pkt.kind == "TASKS" and pkt.src == self.gcs_id:
            self._apply_tasks(payload, packet_age_s(self, pkt))

    def _apply_tasks(self, payload: dict, age_s: float) -> None:
        version = int(payload.get("version", 0))
        if version <= self.task_version:
            return
        self.task_version = version
        incoming = [task for task in payload.get("tasks", [])
                    if task.get("kind") in ("move", "survey", "land", "recharge", "return")
                    and task["id"] not in self.done_ids and task["id"] != self.motion_done]
        self.events.emit("TASKS_RECEIVED", version=version, tasks=[task["id"] for task in incoming],
                         age_s=round(age_s, 2))
        if self.state in FINAL or self.state in ("RETURN", "LANDING", "RECHARGE"):
            return
        if self.current and incoming and incoming[0]["id"] == self.current["id"]:
            return
        self.tasks = incoming
        if self.state in GROUND or self.state == "TAKEOFF":
            return
        if self.current is not None:
            self.events.emit("TASK_WITHDRAWN", task=self.current["id"])
        self._next_task()

    def _on_acked(self, entry: dict, latency_s: float) -> None:
        if entry["kind"] == "POI_REPORT":
            self.events.emit("REPORT_ACKED", poi=entry["payload"].get("poi_id"), latency_s=round(latency_s, 2),
                             attempts=entry["attempt"], hops=self.route.hops)

    def _broadcast_status(self, urgent: bool = False) -> None:
        if not self.ap.has_position:
            return
        e, n, z = self._pos()
        body = {"pos": [round(e, 2), round(n, 2), round(z, 2)], "sysid": self.uav["sysid"],
                "batt": round(self.battery.pct, 2), "state": self.state, "battery_rth": self.battery_rth_requested,
                "task": self.current["id"] if self.current else None,
                "queue": [x["id"] for x in self.tasks], "done": self.done_ids,
                "pending": self.radio.pending if self.radio else 0, "link": self.link_ok,
                "armed": self.ap.armed, "mode": self.ap.mode_name, "speed": round(self.ap.ground_speed, 2),
                "route": self.route.advert() if self.radio else None,
                "connected": self._connected(),
                "role": self._role(), "relay_at": None if self.relay_point is None
                else [round(v, 1) for v in self.relay_point],
                "forwarded": self.forwarded, "motion_done": self.motion_done,
                "motion_outcome": self.motion_outcome, "motion_error_m": self.motion_error_m,
                "endurance_min": self.battery.endurance_min, "recharges": self.recharges,
                "flight_s": round(self.flight_s, 1), "used_pct": round(self.battery.used_pct, 2),
                "frame_resets": len(getattr(getattr(self.ap, "frame", None), "resets", [])),
                "on_station": self.on_station, "leash": "hold" if self.leash_pos else None,
                "reconnecting": self.reconnecting}
        if self.radio and (self.state != "FAILED" or urgent):
            # The broadcast is how neighbours discover and measure each other: radio_net
            # delivers it over single links only, so a UAV several hops out is invisible to
            # the GCS through it. Those UAVs also send a unicast status along the chain, at
            # half the rate to keep the relay hops from carrying needless traffic - which is
            # what lets the GCS supervise a surveyor it cannot hear directly.
            self.radio.send("*", "STATUS", body)
            self._status_tick = getattr(self, "_status_tick", 0) + 1
            # Full rate while moving or just after a lost-link reconnect: the GCS can only
            # keep a link intact for an aircraft whose position it knows.
            settling = self.last_reconnect_t is not None and now_s(self) - self.last_reconnect_t < 30.0
            fresh = urgent or settling or self.ap.ground_speed > 1.0 or self._status_tick % 2 == 0
            if self.route.connected and not self.route.direct_to_gcs and fresh:
                self.radio.send(self.gcs_id, "STATUS", body)
        msg = String()
        msg.data = dumps(dict(body, t=round(now_s(self), 2), id=self.id))
        self.status_pub.publish(msg)
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.percentage = float(self.battery.pct / 100.0)
        b.present = True
        self.batt_pub.publish(b)

    def _role(self) -> str:
        if self.relay_point is not None:
            return "RELAY"
        if self.current and (self.current["kind"] == "survey" or self.current.get("scan")):
            return "SURVEY"
        return "IDLE"

    # ================================================================ detections / injection
    def _on_camera_info(self, msg):
        self.camera_info = [msg.k[0], msg.k[4], msg.k[2], msg.k[5]]

    def _send_survey_image(self, msg):
        task = self.current
        if (self.state != "SURVEY" or not task or task["id"] in self.reported or not self._connected()
                or self.camera_info is None or self.ap.pose is None):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp < self.state_t or stamp - self.last_image_t < 2.0:
            return
        import base64
        import cv2
        import numpy as np
        q = self.ap.pose.pose.orientation
        if q.x * q.x + q.y * q.y > math.sin(math.radians(6)) ** 2:
            return
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        pixels = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        frame = pixels[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self.last_image_t = stamp
            self.radio.send(self.gcs_id, "SURVEY_IMAGE", {
                "poi_id": task["id"], "capture_t": stamp, "pos": list(self._pos()),
                "yaw": self.ap.yaw, "intrinsics": self.camera_info,
                "jpeg": base64.b64encode(jpeg).decode("ascii")})

    def _on_detection(self, det: PoiDetection) -> None:
        task = self.current
        scanning = self.state == "MOVE" and task and task.get("scan")
        if not scanning and (task is None or task["kind"] != "survey" or self.state not in ("NAVIGATE", "SURVEY")):
            return
        if self.connected_policy and not self._connected():
            return
        if task is not None and task.get("kind") == "survey":
            if dist2((det.east_m, det.north_m), task["pos"]) > self.cfg["detection_radius_m"]:
                return
            poi_id = task["id"]
        else:
            # Found while sweeping: nobody told us this target was here (Q19/Q20 - the PoIs
            # appear as the mission runs). Report the sighting on its own merit, keyed by a
            # local id, and let the GCS match it to the PoI it announced.
            poi_id = self._sighting_id(det)
            if poi_id is None:
                return
        self.detections.setdefault(poi_id, []).append((det.east_m, det.north_m))
        marker_id = int(getattr(det, "marker_id", -1))
        if poi_id in self.reported:
            first = self.reported[poi_id]
            if marker_id >= 0 and first.get("marker_id") is None:
                # Found by colour first (too high to read the plate); the ArUco id came later.
                first["marker_id"] = marker_id
                update = {"poi_id": poi_id, "uav": self.id, "marker_id": marker_id, "update": True,
                          "estimate": [round(det.east_m, 2), round(det.north_m, 2)]}
                self.events.emit("POI_ID_READ", **update)
                if self.radio:
                    self.radio.send(self.gcs_id, "POI_REPORT", update, reliable=True)
            return
        t_det = det.header.stamp.sec + det.header.stamp.nanosec * 1e-9
        report = {"poi_id": poi_id, "uav": self.id, "estimate": [round(det.east_m, 2), round(det.north_m, 2)],
                  "detect_t": round(t_det, 3), "image": det.image_path, "pixel_area": round(det.pixel_area, 1),
                  "found_while": "sweep" if scanning else "survey",
                  "marker_id": marker_id if marker_id >= 0 else None}
        self.reported[poi_id] = report
        self.events.emit("POI_DETECTED", **report)
        if self.radio:
            self.radio.send(self.gcs_id, "POI_REPORT", report, reliable=True)

    def _sighting_id(self, det) -> str | None:
        """Group detections made while sweeping into one sighting each, 15 m apart."""
        for pid, pts in self.detections.items():
            if pts and dist2((det.east_m, det.north_m), pts[-1]) <= self.cfg["detection_radius_m"]:
                return pid
        return f"{self.id}-X{len([k for k in self.detections if k.startswith(self.id)]) + 1}"

    def _on_inject(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        if ev.get("source") != "control_panel" or ev.get("target") not in (self.id, "*"):
            return
        kind = ev.get("type")
        if kind == "battery":
            self.battery.pct = float(ev.get("pct", self.battery.pct))
            self.events.emit("BATTERY_SET", battery_pct=self.battery.pct)
        elif kind == "endurance":
            # Q8: the algorithm adapts to a different endurance without being rewritten.
            minutes = float(ev.get("minutes", self.battery.endurance_min))
            self.battery.endurance_min = minutes
            self.battery.hover = 100.0 / max(minutes, 0.1)
            self.events.emit("ENDURANCE_SET", endurance_min=minutes,
                             battery_pct=round(self.battery.pct, 1))


def main(args=None):
    rclpy.init(args=args)
    spin(Companion())


if __name__ == "__main__":
    main()
