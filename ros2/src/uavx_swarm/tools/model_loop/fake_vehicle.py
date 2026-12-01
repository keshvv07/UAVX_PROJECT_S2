"""Kinematic quadcopter with an ArduPilot-like DDS surface, for the model-in-the-loop run.

What it reproduces, because the companion and the referee depend on it:
  * GUIDED position targets in latitude/longitude (cmd_gps_pose), velocity commands
    (cmd_vel, used to brake), ModeSwitch / ArmMotors / Takeoff services, LAND mode
    (2 m/s down to 10 m, then 0.5 m/s, disarm on touchdown).
  * /pose/filtered relative to HOME. HOME is set at the first fix and moved to the current
    location at every arming, exactly the behaviour that left UAV6 14 m off in the
    seed-42 practice run once it had slid on its pad before take-off.
  * /navsat from truth, /twist/filtered, /status, and Gazebo-style /<id>/odometry truth.
  * An optional pre-arm ground creep, to replay the practice contact model's slide.
What it does not: rotor dynamics, attitude, wind, EKF noise, collisions, contact.
"""
from __future__ import annotations

import math

from rosstub import (BUS, CameraInfo, Image, NavSatFix, Odometry, PoseStamped, Status,
                     TwistStamped)

MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9, "BRAKE": 17}


class FakeArduPilot:
    def __init__(self, uav: dict, ap_params: dict, latlon_to_enu, enu_to_latlon, creep=(0.0, 0.0),
                 creep_until_s=math.inf):
        self.id = uav["id"]
        self.sysid = int(uav["sysid"])
        self.ns = f"/ap/v{self.sysid}"
        self.pos = [float(uav["pad_m"][0]), float(uav["pad_m"][1]), 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.armed = False
        self.flying = False
        self.mode = MODES["STABILIZE"]
        self.home = None
        self.target = None          # (x, y, z) world
        self.vel_cmd = None         # ((vx, vy, vz), until)
        self.takeoff_alt = None
        self.land_t = None
        self.failed = False
        self.ever_armed = False
        self.creep = tuple(creep)
        self.creep_until_s = creep_until_s
        self.v_h = float(ap_params.get("WP_SPD", 10.0))
        self.v_up = float(ap_params.get("WP_SPD_UP", 3.0))
        self.v_dn = float(ap_params.get("WP_SPD_DN", 2.0))
        self.acc = float(ap_params.get("WP_ACC", 3.0))
        self.l2e, self.e2l = latlon_to_enu, enu_to_latlon
        BUS.subscribe(f"{self.ns}/cmd_gps_pose", self._on_goto)
        BUS.subscribe(f"{self.ns}/cmd_vel", self._on_vel)
        BUS.services[f"{self.ns}/mode_switch"] = self._srv_mode
        BUS.services[f"{self.ns}/arm_motors"] = self._srv_arm
        BUS.services[f"{self.ns}/experimental/takeoff"] = self._srv_takeoff
        BUS.services[f"{self.ns}/prearm_check"] = lambda req: _Resp(success=self.home is not None)
        BUS.services[f"{self.ns}/get_parameters"] = lambda req: _Resp(values=[])
        BUS.add_timer(0.02, self.step)
        BUS.add_timer(0.1, self.publish_status)
        BUS.add_timer(0.05, self.publish_pose)
        BUS.add_timer(0.2, self.publish_navsat)
        BUS.add_timer(0.1, self.publish_odometry)

    # ------------------------------------------------------------------ services
    def _srv_mode(self, req):
        if not self.failed:
            self.mode = int(req.mode)
            if self.mode == MODES["LAND"]:
                self.target = None
        return _Resp(status=True, curr_mode=self.mode)

    def _srv_arm(self, req):
        if self.failed:
            return _Resp(result=False)
        if req.arm and not self.armed and self.home is not None and self.mode == MODES["GUIDED"]:
            self.armed = True
            self.ever_armed = True
            self.home = (self.pos[0], self.pos[1])      # ArduCopter resets HOME on arming
            self.target = None
        elif not req.arm:
            self.armed = False
        return _Resp(result=True)

    def _srv_takeoff(self, req):
        if self.armed and self.mode == MODES["GUIDED"] and not self.flying:
            self.takeoff_alt = float(req.alt)
            self.target = (self.pos[0], self.pos[1], self.takeoff_alt)
        return _Resp(status=self.armed)

    def force_disarm(self):
        """Motor failure from the console: the aircraft falls."""
        self.failed = True
        self.armed = False

    # ------------------------------------------------------------------ commands
    def _on_goto(self, msg):
        if not self.armed or self.mode != MODES["GUIDED"] or self.failed:
            return
        e, n = self.l2e(msg.latitude, msg.longitude)
        self.target = (e, n, float(msg.altitude))
        self.vel_cmd = None

    def _on_vel(self, msg):
        if not self.armed or self.mode != MODES["GUIDED"] or self.failed:
            return
        v = msg.twist.linear
        self.vel_cmd = ((v.x, v.y, v.z), BUS.t + 3.0)
        if abs(v.x) + abs(v.y) + abs(v.z) < 1e-6:
            self.target = None            # brake and hold where it stops

    # ------------------------------------------------------------------ physics
    def step(self):
        dt = 0.02
        t = BUS.t
        if self.home is None and t >= 1.0:
            self.home = (self.pos[0], self.pos[1])      # first fix
        if not self.ever_armed and not self.armed and t < self.creep_until_s:
            self.pos[0] += self.creep[0] * dt           # practice contact-model slide
            self.pos[1] += self.creep[1] * dt
        if self.failed:
            self.vel = [0.0, 0.0, -8.0] if self.pos[2] > 0 else [0.0, 0.0, 0.0]
            self.pos[2] = max(0.0, self.pos[2] - 8.0 * dt)
            self.flying = self.pos[2] > 0.2
            return
        if not self.armed:
            self.vel = [0.0, 0.0, 0.0]
            self.flying = False
            return
        if self.mode == MODES["LAND"]:
            rate = self.v_dn if self.pos[2] > 10.0 else 0.5
            self._toward_h(dt, None)
            self.vel[2] = -rate
            self.pos[2] = max(0.0, self.pos[2] - rate * dt)
            if self.pos[2] <= 0.0:
                self.land_t = self.land_t or t
                if t - self.land_t >= 1.0:
                    self.armed = False
                    self.flying = False
                    self.land_t = None
            self.flying = self.pos[2] > 0.2
            return
        goal = self.target
        if self.vel_cmd is not None and t < self.vel_cmd[1]:
            (vx, vy, vz) = self.vel_cmd[0]
            self._accelerate_to(dt, vx, vy)
            self.pos[2] = max(0.0, self.pos[2] + vz * dt)
        elif goal is not None:
            self._toward_h(dt, goal)
            dz = goal[2] - self.pos[2]
            vmax = self.v_up if dz > 0 else self.v_dn
            if self.takeoff_alt is not None and dz > 0:
                vmax = 2.4                                    # measured guided climb
            step = math.copysign(min(abs(dz), vmax * dt), dz)
            self.vel[2] = step / dt
            self.pos[2] = max(0.0, self.pos[2] + step)
            if self.takeoff_alt is not None and abs(dz) < 0.3:
                self.takeoff_alt = None
        else:
            self._accelerate_to(dt, 0.0, 0.0)
            self.vel[2] = 0.0
        self.flying = self.pos[2] > 0.2

    def _accelerate_to(self, dt, vx, vy):
        for i, v in ((0, vx), (1, vy)):
            dv = v - self.vel[i]
            self.vel[i] += math.copysign(min(abs(dv), self.acc * dt), dv)
            self.pos[i] += self.vel[i] * dt

    def _toward_h(self, dt, goal):
        if goal is None:
            self._accelerate_to(dt, 0.0, 0.0)
            return
        dx, dy = goal[0] - self.pos[0], goal[1] - self.pos[1]
        d = math.hypot(dx, dy)
        if d < 0.05:
            self.vel[0] = self.vel[1] = 0.0
            return
        speed = min(self.v_h, math.sqrt(2.0 * self.acc * d))
        self._accelerate_to(dt, speed * dx / d, speed * dy / d)
        if math.hypot(goal[0] - self.pos[0], goal[1] - self.pos[1]) < 0.05:
            self.pos[0], self.pos[1] = goal[0], goal[1]
        if d > 1.0:
            self.yaw = math.atan2(dy, dx)

    # ------------------------------------------------------------------ outputs
    def publish_status(self):
        BUS.publish(f"{self.ns}/status", Status(armed=self.armed, flying=self.flying, mode=self.mode))

    def publish_pose(self):
        if self.home is None:
            return
        msg = PoseStamped()
        msg.pose.position.x = self.pos[0] - self.home[0]
        msg.pose.position.y = self.pos[1] - self.home[1]
        msg.pose.position.z = self.pos[2]
        msg.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.orientation.w = math.cos(self.yaw / 2.0)
        BUS.publish(f"{self.ns}/pose/filtered", msg)
        tw = TwistStamped()
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = self.vel
        BUS.publish(f"{self.ns}/twist/filtered", tw)

    def publish_navsat(self):
        if self.home is None:
            return
        lat, lon = self.e2l(self.pos[0], self.pos[1])
        msg = NavSatFix(latitude=lat, longitude=lon, altitude=self.pos[2])
        msg.status.status = 0
        BUS.publish(f"{self.ns}/navsat", msg)

    def publish_odometry(self):
        msg = Odometry()
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = (
            self.pos[0], self.pos[1], self.pos[2] + 0.19)
        BUS.publish(f"/{self.id}/odometry", msg)


class _Resp:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class FakeCamera:
    """5 Hz downward camera. Pixels carry only the aircraft index; the patched
    camera_vision.locate_markers finds markers from truth inside the footprint."""

    def __init__(self, ap: FakeArduPilot, index: int):
        self.ap, self.index = ap, index
        self.info = CameraInfo(k=[554.3, 0.0, 320.0, 0.0, 554.3, 240.0, 0.0, 0.0, 1.0], width=640, height=480)
        BUS.add_timer(0.2, self.publish)
        BUS.add_timer(1.0, lambda: BUS.publish(f"/{ap.id}/camera/camera_info", self.info))

    def publish(self):
        msg = Image(encoding="rgb8", width=8, height=8, step=24)
        msg.header.stamp = _stamp(BUS.t)
        msg.data = bytes([self.index % 256]) * (8 * 24)     # the aircraft index, 1..N
        BUS.publish(f"/{self.ap.id}/camera/image", msg)


def _stamp(t):
    from rosstub import TimeMsg
    ns = round(t * 1e9)
    return TimeMsg(ns // 1_000_000_000, ns % 1_000_000_000)
