"""Model-in-the-loop run of a UAV-X mission: the real nodes, kinematic aircraft.

    python3 tools/model_loop/run.py --seed 42 --spare --creep seed42 --out /tmp/mil_seed42
    python3 tools/model_loop/run.py --scenario gc1 --seed 42 --out /tmp/mil_gc1     # 14 UAVs
    python3 tools/model_loop/run.py --scenario gc1 --r-comm 60 --out /tmp/mil_gc1_r60

Runs companion x N, gcs, radio_net, scenario_manager and mission_monitor from this
package (or from --package for an older copy of it) on a simulated clock, with
FakeArduPilot aircraft (fake_vehicle.py) in place of Gazebo + ArduPilot SITL. The referee
writes the usual events.jsonl, timeseries.csv, packets.csv and summary.json.

This checks the autonomy, radio routing and scoring logic end to end. It is not a
substitute for the Gazebo/SITL run: flight dynamics, contact, EKF behaviour and the
real-time factor are not represented, and camera detection is replaced by a truth-based
footprint check that applies the aircraft's own position estimate, as the real
geolocation does.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import rosstub  # noqa: E402

CREEP = {
    # Pre-arm ground slide measured in the seed-42 practice run (timeseries.csv truth):
    # uav6 moved 15.6 m south-east in 575 s on its pad; uav1-5 about 1.6-2.0 m east in 35 s.
    "seed42": {"uav6": (0.0212, -0.0167), "*": (0.05, 0.0)},
    # Every aircraft slides 5 cm/s east on its pad until its first take-off window (35 s).
    "pads": {"*": (0.05, 0.0)},
    # GC1 Gazebo practice run gc1_practice_20261201_193217 (5 mm sphere feet, ground mu 1.0),
    # timeseries.csv truth over each aircraft's first 160 s on the pad: uav9/uav10 and
    # uav13/uav14 close on each other at 0.029 m/s and touched (1.49 m) at 157 s and 160 s.
    "gc1_gazebo": {"uav1": (0.0575, -0.0011), "uav2": (0.0298, -0.0105), "uav3": (0.0235, -0.0146),
                   "uav4": (0.0256, 0.0133), "uav5": (0.0252, -0.0136), "uav6": (0.0365, 0.0097),
                   "uav7": (0.0352, -0.0070), "uav8": (0.0256, -0.0133), "uav9": (0.0239, 0.0144),
                   "uav10": (0.0236, -0.0145), "uav11": (0.0234, -0.0147), "uav12": (0.0359, 0.0064),
                   "uav13": (0.0239, 0.0143), "uav14": (0.0243, -0.0141)},
    "none": {},
}
SCENARIOS = ("level5", "gc1")


def practice_scenario(load_scenario, spare: bool, pad_s: float | None, name: str = "level5",
                      r_comm: float | None = None) -> dict:
    """The effective practice scenario, built the way uavx.launch.py builds it."""
    sc = load_scenario(name)
    sc["physics_step_s"] = 0.004
    sc["ap_params"]["SCHED_LOOP_RATE"] = 125
    if pad_s is not None:
        sc["companion"]["recharge"]["pad_s"] = float(pad_s)
    if spare:
        if name != "level5":
            raise ValueError("--spare is a Level 5 option")
        sc["name"] = "forest_5_uavs_with_reserve"
        sc["uavs"].append({"id": "uav6", "sysid": 6, "instance": 5, "pad_m": [-380.0, 32.0],
                           "cruise_alt_m": 50.0, "color": [0.45, 0.65, 0.95], "reserve": True})
    if r_comm is not None:
        sc["radio"] = dict(sc.get("radio") or {}, max_range_m=float(r_comm))
    return sc


def common_r_comm(sc: dict) -> float:
    from uavx_swarm.radio_model import load_radio_params
    return load_radio_params(sc).max_range_m


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--package", default=os.path.dirname(os.path.dirname(HERE)),
                    help="directory holding the uavx_swarm python package (default: this checkout)")
    ap.add_argument("--scenario", default="level5", choices=SCENARIOS)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--spare", action="store_true")
    ap.add_argument("--pad-s", type=float, default=None, help="override recharge.pad_s (default: scenario)")
    ap.add_argument("--r-comm", type=float, default=None, help="R_COMM in metres (default: config/radio.yaml)")
    ap.add_argument("--creep", default=None, choices=sorted(CREEP),
                    help="pad slide model (default: seed42 for level5, pads for gc1)")
    ap.add_argument("--disturb", default="[]", help="JSON list of {mission_t, type, ...} console injections")
    ap.add_argument("--duration", type=float, default=None, help="stop after this much sim time")
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="")
    args = ap.parse_args(argv)
    if args.creep is None:
        args.creep = "seed42" if args.scenario == "level5" else "pads"
    if args.r_comm is not None:
        os.environ["R_COMM"] = f"{args.r_comm:g}"     # what run_level.sh --r-comm does

    bus = rosstub.install({"uavx_swarm": args.package,
                           "uavx_gazebo": os.path.join(os.path.dirname(args.package), "uavx_gazebo")})
    sys.path.insert(0, args.package)
    import yaml
    from uavx_swarm import camera_vision, common
    from uavx_swarm.nodes import companion, gcs, mission_monitor, radio_net, scenario_manager

    os.makedirs(args.out, exist_ok=True)
    bus.log_fh = open(os.path.join(args.out, "launch.log"), "w", encoding="utf-8")
    sc = practice_scenario(common.load_scenario, args.spare, args.pad_s, args.scenario, args.r_comm)
    sc_path = os.path.join(args.out, "practice.yaml")
    with open(sc_path, "w", encoding="utf-8") as fh:
        yaml.safe_dump(sc, fh, sort_keys=False)
    common.load_scenario(sc_path)            # pins the geodetic origin for this map

    # ---------------------------------------------------------------- aircraft and sensors
    from fake_vehicle import FakeArduPilot, FakeCamera
    creep = CREEP[args.creep]
    vehicles = {}
    for i, u in enumerate(sc["uavs"], 1):
        drift = creep.get(u["id"], creep.get("*", (0.0, 0.0)))
        until = 35.0 if u["id"] not in creep and "*" in creep else math.inf
        vehicles[u["id"]] = FakeArduPilot(u, sc["ap_params"], common.latlon_to_enu, common.enu_to_latlon,
                                          creep=drift, creep_until_s=until)
        FakeCamera(vehicles[u["id"]], i)
    index = {i: u["id"] for i, u in enumerate(sc["uavs"], 1)}
    rng = random.Random(args.seed)
    appeared: dict[str, list] = {}
    plate_ids: dict[str, int] = {}

    def locate_markers(rgb, intrinsics, e0, n0, height, yaw, min_area=120):
        """Footprint check from truth, geolocated through the aircraft's own estimate."""
        uid = index.get(int(rgb[4, 4, 0]))
        if uid is None:
            return []
        truth = vehicles[uid].pos
        half = 0.5 * max(truth[2], 1.0)
        found = []
        for pos in appeared.values():
            dx, dy = pos[0] - truth[0], pos[1] - truth[1]
            if abs(dx) <= half and abs(dy) <= half:
                found.append((e0 + dx + rng.gauss(0, 0.4), n0 + dy + rng.gauss(0, 0.4), 400, 320.0, 240.0))
        return found

    def locate_aruco(rgb, intrinsics, e0, n0, height, yaw, dictionary="DICT_4X4_50"):
        """The same truth footprint; a plate is read when the camera is low enough for its
        cells (0.65 m) to cover about 6 px with the 640 px, 1.2 rad camera (<= 70 m)."""
        uid = index.get(int(rgb[4, 4, 0]))
        if uid is None or vehicles[uid].pos[2] > 70.0:
            return []
        found = []
        for e, n, area, u, v in locate_markers(rgb, intrinsics, e0, n0, height, yaw):
            pid = min(appeared, key=lambda k: math.dist(appeared[k], (e - e0 + vehicles[uid].pos[0],
                                                                      n - n0 + vehicles[uid].pos[1])))
            if pid in plate_ids:
                found.append((e, n, area, u, v, plate_ids[pid]))
        return found

    camera_vision.locate_markers = locate_markers
    camera_vision.locate_aruco = locate_aruco
    detectors = "poi_detector" in sc["components"]
    if detectors:
        # Per-aircraft vision (GC1): the real poi_detector node, fed the same truth footprint.
        from uavx_swarm.nodes import poi_detector
        poi_detector.locate_markers = locate_markers
        poi_detector.locate_aruco = locate_aruco
    scenario_manager.ScenarioManager._spawn_marker = lambda self, poi, retries=5: (
        self.spawned.add(poi["id"]), appeared.__setitem__(poi["id"], poi["pos_m"][:2]),
        poi.get("marker_id") is not None and plate_ids.__setitem__(poi["id"], poi["marker_id"]))
    scenario_manager.ScenarioManager._force_disarm = lambda self, uav: vehicles[uav["id"]].force_disarm()

    # ---------------------------------------------------------------- nodes
    params = {"scenario": sc_path, "run_dir": args.out, "seed": args.seed, "use_sim_time": True}

    def make(cls, **extra):
        bus.next_params = dict(params, **extra)
        return cls()

    monitor = make(mission_monitor.MissionMonitor)
    make(radio_net.RadioNet)
    scen = make(scenario_manager.ScenarioManager)
    make(gcs.Gcs)
    for u in sc["uavs"]:
        make(companion.Companion, uav_id=u["id"])
        if detectors:
            make(poi_detector.PoiDetector, uav_id=u["id"])

    # ---------------------------------------------------------------- console disturbances
    pending = sorted(json.loads(args.disturb), key=lambda d: d["mission_t"])

    def inject():
        while pending and scen.t0 is not None and bus.t - scen.t0 >= pending[0]["mission_t"]:
            body = {k: v for k, v in pending.pop(0).items() if k != "mission_t"}
            msg = rosstub.String(data=json.dumps(dict(body, source="control_panel")))
            bus.publish("/scenario/inject_request", msg)

    bus.add_timer(0.5, inject)

    # ---------------------------------------------------------------- run
    wall0 = time.time()
    limit = args.duration or float(sc["duration_s"]) + 600.0
    t = 0.0
    while t < limit and not monitor.done:
        t = min(limit, t + 50.0)
        bus.run_until(t, stop=lambda: monitor.done)
        states = {u: vehicles[u].pos[2] for u in vehicles}
        print(f"sim {bus.t:7.1f} s  wall {time.time() - wall0:6.1f} s  alt "
              + " ".join(f"{u[3:]}:{z:3.0f}" for u, z in states.items()), flush=True)
    if not monitor.done:
        monitor._finish("harness time limit")
    wall = time.time() - wall0
    try:
        commit = subprocess.run(["git", "-C", args.package, "rev-parse", "HEAD"], capture_output=True,
                                text=True).stdout.strip()
    except OSError:
        commit = ""
    with open(os.path.join(args.out, "harness.json"), "w", encoding="utf-8") as fh:
        json.dump({"harness": "model-in-the-loop (real uavx_swarm nodes, kinematic aircraft)",
                   "label": args.label, "package": args.package, "git_head": commit, "seed": args.seed,
                   "scenario": args.scenario, "fleet": len(sc["uavs"]),
                   "r_comm_m": common_r_comm(sc),
                   "spare": args.spare, "creep": args.creep, "disturbances": json.loads(args.disturb),
                   "sim_s": round(bus.t, 1), "wall_s": round(wall, 1),
                   "not_modelled": ["rotor and attitude dynamics", "EKF noise", "wind", "contact",
                                    "camera imagery (truth footprint instead)", "real-time factor"]},
                  fh, indent=2)
    bus.log_fh.close()
    print(f"done: sim {bus.t:.1f} s in {wall:.1f} s wall -> {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
