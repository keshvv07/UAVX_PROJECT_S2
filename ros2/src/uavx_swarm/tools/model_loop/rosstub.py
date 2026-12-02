"""A minimal, deterministic stand-in for the parts of ROS 2 the UAV-X nodes use.

It lets the real node code (companion, gcs, radio_net, scenario_manager, mission_monitor)
run in one Python process on a simulated clock: topics become an in-process FIFO bus,
timers fire on simulated time, services answer immediately. Nothing here models DDS
timing; that is a deliberate simplification of the model-in-the-loop harness.
"""
from __future__ import annotations

import heapq
import itertools
import os
import sys
import types
from collections import defaultdict, deque

SRC = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))      # ros2/src/uavx_swarm
ROS2_SRC = os.path.dirname(SRC)                                                            # ros2/src


# ------------------------------------------------------------------ bus and clock
class Bus:
    def __init__(self):
        self.t = 0.0
        self.subs = defaultdict(list)
        self.latched = {}
        self.latched_topics = set()
        self.queue = deque()
        self.timers = []
        self.services = {}
        self._seq = itertools.count()
        self.log_fh = None
        self.next_params = {}

    def subscribe(self, topic, cb, qos=None):
        self.subs[topic].append(cb)
        if topic in self.latched:
            self.queue.append((cb, self.latched[topic]))

    def publish(self, topic, msg, qos=None):
        if getattr(qos, "durability", None) == DurabilityPolicy.TRANSIENT_LOCAL:
            self.latched[topic] = msg
        for cb in self.subs.get(topic, ()):
            self.queue.append((cb, msg))

    def drain(self, limit=200000):
        n = 0
        while self.queue:
            cb, msg = self.queue.popleft()
            cb(msg)
            n += 1
            if n > limit:
                raise RuntimeError("message storm on the stub bus")

    def add_timer(self, period, cb):
        timer = Timer(self, float(period), cb)
        heapq.heappush(self.timers, (self.t + timer.period, next(self._seq), timer))
        return timer

    def run_until(self, t_end, stop=lambda: False):
        while self.timers and self.timers[0][0] <= t_end + 1e-9:
            due, _, timer = heapq.heappop(self.timers)
            if timer.cancelled:
                continue
            self.t = max(self.t, due)
            timer.cb()
            self.drain()
            heapq.heappush(self.timers, (due + timer.period, next(self._seq), timer))
            if stop():
                return True
        self.t = max(self.t, t_end)
        return False

    def log(self, line):
        if self.log_fh:
            self.log_fh.write(f"[{self.t:9.3f}] {line}\n")


BUS = Bus()


class Timer:
    def __init__(self, bus, period, cb):
        self.bus, self.period, self.cb, self.cancelled = bus, period, cb, False

    def cancel(self):
        self.cancelled = True


class TimeMsg:
    def __init__(self, sec=0, nanosec=0):
        self.sec, self.nanosec = int(sec), int(nanosec)


class Time:
    def __init__(self, ns):
        self.nanoseconds = int(ns)

    def to_msg(self):
        return TimeMsg(self.nanoseconds // 1_000_000_000, self.nanoseconds % 1_000_000_000)


class Clock:
    def now(self):
        return Time(round(BUS.t * 1e9))


class Logger:
    def __init__(self, name):
        self.name = name

    def _w(self, level, msg):
        BUS.log(f"[{level}] [{self.name}]: {msg}")

    def info(self, msg, *a, **k):
        self._w("INFO", msg)

    def warn(self, msg, *a, **k):
        self._w("WARN", msg)

    warning = warn

    def error(self, msg, *a, **k):
        self._w("ERROR", msg)

    def debug(self, msg, *a, **k):
        pass


class Parameter:
    def __init__(self, value):
        self.value = value


class Publisher:
    def __init__(self, topic, qos):
        self.topic, self.qos = topic, qos

    def publish(self, msg):
        BUS.publish(self.topic, msg, self.qos)


class Future:
    def __init__(self, result):
        self._result = result

    def done(self):
        return True

    def result(self):
        return self._result


class Client:
    def __init__(self, srv_type, name):
        self.srv_type, self.name = srv_type, name

    def service_is_ready(self):
        return self.name in BUS.services

    def call_async(self, req):
        return Future(BUS.services[self.name](req))

    def wait_for_service(self, timeout_sec=None):
        return self.service_is_ready()


class Node:
    def __init__(self, name, *args, **kwargs):
        self._name = name
        self._params = dict(BUS.next_params)

    def declare_parameter(self, name, value=None, *a, **k):
        self._params.setdefault(name, value)
        return Parameter(self._params[name])

    def get_parameter(self, name):
        return Parameter(self._params.get(name))

    def create_subscription(self, msg_type, topic, cb, qos=None, callback_group=None, **k):
        BUS.subscribe(topic, cb, qos)

    def create_publisher(self, msg_type, topic, qos=None, **k):
        return Publisher(topic, qos)

    def create_timer(self, period, cb, callback_group=None, **k):
        return BUS.add_timer(period, cb)

    def create_client(self, srv_type, name, callback_group=None, **k):
        return Client(srv_type, name)

    def get_clock(self):
        return Clock()

    def get_logger(self):
        return Logger(self._name)

    def get_name(self):
        return self._name

    def destroy_node(self):
        pass


# ------------------------------------------------------------------ QoS
class _Enum:
    def __init__(self, **values):
        self.__dict__.update(values)


DurabilityPolicy = _Enum(TRANSIENT_LOCAL="transient_local", VOLATILE="volatile")
HistoryPolicy = _Enum(KEEP_LAST="keep_last", KEEP_ALL="keep_all")
ReliabilityPolicy = _Enum(RELIABLE="reliable", BEST_EFFORT="best_effort")


class QoSProfile:
    def __init__(self, reliability=None, history=None, depth=10, durability=None, **k):
        self.reliability, self.history, self.depth, self.durability = reliability, history, depth, durability


qos_profile_sensor_data = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=5)


# ------------------------------------------------------------------ messages
def _msg(name, **fields):
    def __init__(self, **kw):
        for key, default in fields.items():
            setattr(self, key, default() if callable(default) else default)
        for key, value in kw.items():
            setattr(self, key, value)
    return type(name, (), {"__init__": __init__, "__repr__": lambda s: f"{name}({vars(s)})"})


Vector3 = _msg("Vector3", x=0.0, y=0.0, z=0.0)
Point = _msg("Point", x=0.0, y=0.0, z=0.0)
Quaternion = _msg("Quaternion", x=0.0, y=0.0, z=0.0, w=1.0)
Pose = _msg("Pose", position=Point, orientation=Quaternion)
Twist = _msg("Twist", linear=Vector3, angular=Vector3)
Header = _msg("Header", stamp=TimeMsg, frame_id="")
PoseStamped = _msg("PoseStamped", header=Header, pose=Pose)
TwistStamped = _msg("TwistStamped", header=Header, twist=Twist)
PoseWithCovariance = _msg("PoseWithCovariance", pose=Pose)
TwistWithCovariance = _msg("TwistWithCovariance", twist=Twist)
Odometry = _msg("Odometry", header=Header, pose=PoseWithCovariance, twist=TwistWithCovariance)
String = _msg("String", data="")
NavSatStatus = _msg("NavSatStatus", status=0, service=1)
NavSatFix = _msg("NavSatFix", header=Header, status=NavSatStatus, latitude=0.0, longitude=0.0, altitude=0.0)
BatteryState = _msg("BatteryState", header=Header, percentage=0.0, present=True, voltage=0.0)
CameraInfo = _msg("CameraInfo", header=Header, k=lambda: [0.0] * 9, width=0, height=0)
Image = _msg("Image", header=Header, encoding="rgb8", width=0, height=0, step=0, data=b"")
LaserScan = _msg("LaserScan", header=Header, ranges=list, range_min=0.0, range_max=100.0)
Status = _msg("Status", header=Header, armed=False, flying=False, mode=0, external_control=False, failsafe=[])
GlobalPosition = _msg("GlobalPosition", header=Header, coordinate_frame=0, type_mask=0, latitude=0.0,
                      longitude=0.0, altitude=0.0, velocity=Twist, acceleration_or_force=Twist, yaw=0.0)
for _k, _v in dict(FRAME_GLOBAL_INT=5, FRAME_GLOBAL_REL_ALT=6, FRAME_GLOBAL_TERRAIN_ALT=11,
                   IGNORE_LATITUDE=1, IGNORE_LONGITUDE=2, IGNORE_ALTITUDE=4, IGNORE_VX=8, IGNORE_VY=16,
                   IGNORE_VZ=32, IGNORE_AFX=64, IGNORE_AFY=128, IGNORE_AFZ=256, IGNORE_YAW=1024,
                   IGNORE_YAW_RATE=2048).items():
    setattr(GlobalPosition, _k, _v)
RadioPacket = _msg("RadioPacket", src="", dst="", final_dst="", seq=0, kind="", msg_id="", payload="",
                   stamp=TimeMsg, attempt=1, hops=0, ttl=8, route=list)
LinkState = _msg("LinkState", a="", b="", distance_m=0.0, snr_db=0.0, pdr=0.0, channel_pdr=0.0, latency_ms=0.0,
                 ber=0.0, extra_loss_db=0.0, up=False, impairment="", nominal_up=False, console_impaired=False)
NetworkState = _msg("NetworkState", stamp=TimeMsg, nodes=list, links=list)
PoiDetection = _msg("PoiDetection", header=Header, poi_id="", east_m=0.0, north_m=0.0, pixel_area=0.0, marker_id=-1,
                    image_path="")


def _srv(name, request, response):
    return type(name, (), {"Request": _msg(name + "_Request", **request),
                           "Response": _msg(name + "_Response", **response)})


ArmMotors = _srv("ArmMotors", {"arm": False}, {"result": True})
ModeSwitch = _srv("ModeSwitch", {"mode": 0}, {"status": True, "curr_mode": 0})
Takeoff = _srv("Takeoff", {"alt": 0.0}, {"status": True})
Trigger = _srv("Trigger", {}, {"success": True, "message": ""})
GetParameters = _srv("GetParameters", {"names": list}, {"values": list})


# ------------------------------------------------------------------ module installation
def _module(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    sys.modules[name] = mod
    return mod


class ExternalShutdownException(Exception):
    pass


def install(share_dirs=None):
    """Register the stub modules. Call before importing any uavx_swarm node."""
    share_dirs = dict(share_dirs or {})
    share_dirs.setdefault("uavx_swarm", SRC)
    share_dirs.setdefault("uavx_gazebo", os.path.join(ROS2_SRC, "uavx_gazebo"))

    def get_package_share_directory(package):
        if package in share_dirs:
            return share_dirs[package]
        raise LookupError(package)

    rclpy = _module("rclpy", init=lambda *a, **k: None, ok=lambda: True, spin=lambda *a, **k: None,
                    try_shutdown=lambda: None, shutdown=lambda: None, spin_once=lambda *a, **k: None)
    rclpy.node = _module("rclpy.node", Node=Node)
    rclpy.qos = _module("rclpy.qos", DurabilityPolicy=DurabilityPolicy, HistoryPolicy=HistoryPolicy,
                        QoSProfile=QoSProfile, ReliabilityPolicy=ReliabilityPolicy,
                        qos_profile_sensor_data=qos_profile_sensor_data)
    rclpy.executors = _module("rclpy.executors", ExternalShutdownException=ExternalShutdownException)
    for pkg, attrs in {
        "std_msgs.msg": dict(String=String, Header=Header),
        "nav_msgs.msg": dict(Odometry=Odometry),
        "geometry_msgs.msg": dict(PoseStamped=PoseStamped, TwistStamped=TwistStamped, Point=Point,
                                  Quaternion=Quaternion, Vector3=Vector3, Pose=Pose, Twist=Twist),
        "sensor_msgs.msg": dict(BatteryState=BatteryState, CameraInfo=CameraInfo, Image=Image,
                                LaserScan=LaserScan, NavSatFix=NavSatFix, NavSatStatus=NavSatStatus),
        "ardupilot_msgs.msg": dict(GlobalPosition=GlobalPosition, Status=Status),
        "ardupilot_msgs.srv": dict(ArmMotors=ArmMotors, ModeSwitch=ModeSwitch, Takeoff=Takeoff),
        "rcl_interfaces.srv": dict(GetParameters=GetParameters),
        "std_srvs.srv": dict(Trigger=Trigger),
        "uavx_interfaces.msg": dict(RadioPacket=RadioPacket, LinkState=LinkState, NetworkState=NetworkState,
                                    PoiDetection=PoiDetection),
        "builtin_interfaces.msg": dict(Time=TimeMsg),
    }.items():
        parent = pkg.split(".")[0]
        if parent not in sys.modules:
            _module(parent)
        mod = _module(pkg, **attrs)
        setattr(sys.modules[parent], pkg.split(".")[1], mod)
    ament = _module("ament_index_python")
    ament.packages = _module("ament_index_python.packages", get_package_share_directory=get_package_share_directory,
                             get_package_prefix=get_package_share_directory)
    return BUS
