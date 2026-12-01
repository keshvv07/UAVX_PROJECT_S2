"""Regressions from the seed-42 Level 5 practice run (level5_practice_20261201_060234).

That run finished 4/10 with five aircraft at 0 %. The chain of causes, each pinned here:

1. UAV6 slid 15.6 m on its pad before take-off; ArduPilot moved HOME at arming and the
   companion's frozen world offset left it 14 m off (WorldFrame).
2. UAV6 sat on its T9 station in truth but "stalled" short in its own estimate; every
   stall was reported like an arrival and the identical leg was re-issued (MoveWatch,
   ConnectedPlanner stall handling).
3. On the return, the model put UAV4-UAV6 at 100.3 m (truth 88.5 m) and the motion gate
   rejected every home leg from t=936 s until the packs ran flat (MotionGate heal).
4. The referee passed "landed on its pad" with a 268 m landing (referee_checks).
5. Six addressed frames went to links that were crossing 100 m (RouteTable margin).
"""
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from uavx_swarm.common import load_scenario
from uavx_swarm.connected_motion import MotionGate
from uavx_swarm.mission_plan import (BLOCKED_ESCALATE_S, MAX_IDENTICAL_RETRIES, ConnectedParams,
                                     ConnectedPlanner, PoiView, UavView, Work)
from uavx_swarm.motion_watch import REACHED, STALLED, MoveWatch
from uavx_swarm.radio_model import RadioParams, load_radio_params
from uavx_swarm.referee_checks import (completion_time, depleted_aircraft, hop_losses, landing_summary,
                                       latency_summary, loss_split, task_delivery)
from uavx_swarm.relay_plan import RelayParams, RelayPlanner
from uavx_swarm.routing import GCS_COST, RouteTable
from uavx_swarm.world_frame import WorldFrame
from uavx_swarm.world_map import WorldMap

UAV6_OFFSET = (-11.1, 8.45)       # estimate - truth for UAV6 after arming, seed-42 log


# ------------------------------------------------------------------ helpers
def level5_planner(**overrides):
    sc = load_scenario("level5")
    gcs = tuple(sc["gcs"]["position_m"])
    relay = RelayPlanner(load_radio_params(sc), RelayParams(**sc["relay"]), WorldMap.for_scenario(sc))
    relay.set_gcs(gcs)
    params = ConnectedParams.from_cfg(sc["gcs_logic"], sc["companion"]["battery"],
                                      clearance_m=float(sc["companion"]["obstacle_clearance_m"]),
                                      recharge_max_cycles=2, pad_arrival_m=3.0,
                                      separation_m=float(sc["pass"]["min_separation_m"]), **overrides)
    return sc, ConnectedPlanner(relay, gcs, params)


def t9_fleet(sc, uav2_ready=False):
    """The formation at t=574 s, when T9 was assigned with UAV6 as the reserve relay."""
    positions = {"uav1": (-114.49, 200.4, 33.88), "uav2": (-350.0, -54.98, 0.19),
                 "uav3": (-240.32, 83.27, 60.25), "uav4": (-303.89, 24.76, 60.06),
                 "uav5": (-176.7, 141.85, 60.2)}
    batt = {"uav1": 50.95, "uav2": 100.0, "uav3": 54.19, "uav4": 53.69, "uav5": 52.41}
    fleet = {}
    for u in sc["uavs"]:
        pos = positions[u["id"]]
        state = "HOLD" if pos[2] >= 1.0 else ("READY" if uav2_ready else "RECHARGE")
        fleet[u["id"]] = UavView(u["id"], pos, u["cruise_alt_m"], tuple(u["pad_m"]), batt=batt[u["id"]],
                                 state=state)
    fleet["uav6"] = UavView("uav6", (-367.83, 22.46, 0.19), 50.0, (-380.0, 32.0), batt=100.0,
                            state="READY", reserve=True)
    return fleet


def apply(fleet, tasks, stuck=None, offset=UAV6_OFFSET, surveyed=None):
    """Ideal command completion, except `stuck` reports every leg `offset` short (stalled)."""
    for uid, (task,) in tasks.items():
        u = fleet[uid]
        if task["kind"] == "move":
            if u.motion_done == task["id"]:
                continue
            target = (*task["pos"], task["alt"])
            if uid == stuck:
                fleet[uid] = replace(u, pos=(target[0] + offset[0], target[1] + offset[1], target[2]),
                                     state="HOLD", motion_done=task["id"], motion_outcome=STALLED)
            else:
                fleet[uid] = replace(u, pos=target, state="HOLD", motion_done=task["id"],
                                     motion_outcome=REACHED)
        elif task["kind"] in ("land", "return"):
            fleet[uid] = replace(u, pos=(*u.pad, 0.0), state="READY", motion_done=task["id"],
                                 motion_outcome="landed")
        elif task["kind"] == "survey" and surveyed is not None:
            surveyed.add(task["id"])


def run(planner, fleet, pois, ticks, stuck=None, offset=UAV6_OFFSET, t0=574.0, dt=1.0, recharged_at=None):
    """`recharged_at`: tick at which UAV2 finishes its pad charge (READY_AGAIN at 580 s in the log)."""
    events, issued, surveyed = [], [], set()
    for k in range(ticks):
        if recharged_at is not None and k == recharged_at:
            fleet["uav2"] = replace(fleet["uav2"], state="READY", batt=100.0, recharges=1)
        plan = planner.plan(t0 + k * dt, list(fleet.values()), [p for p in pois if p.id not in surveyed])
        events += plan.events
        for uid, (task,) in plan.tasks.items():
            if task["kind"] == "move" and fleet[uid].motion_done != task["id"]:
                issued.append((uid, task["id"], (*task["pos"], task["alt"])))
        apply(fleet, plan.tasks, stuck, offset, surveyed)
        if surveyed:
            break
    return events, issued, surveyed


def names(events):
    return [name for name, _ in events]


# ------------------------------------------------------------------ 1. world frame
def creep_and_arm(frame: WorldFrame, legacy: bool):
    """UAV6: home set at the spawn point, 15.6 m slide over 575 s, HOME moved at arming.
    The legacy client froze its EMA offset on the armed flag, one sample after the reset."""
    home = (-380.0, 32.0)
    truth = list(home)
    offset = None
    for k in range(1, 2876):                         # 5 Hz navsat for 575 s
        truth[0] += 0.0212 * 0.2
        truth[1] -= 0.0167 * 0.2
        local = (truth[0] - home[0], truth[1] - home[1])
        if legacy:
            sample = (truth[0] - local[0], truth[1] - local[1])
            offset = sample if offset is None else tuple(0.9 * o + 0.1 * s for o, s in zip(offset, sample))
        else:
            frame.observe(k * 0.2, truth, local, 0.02)
    home = tuple(truth)                               # arming: HOME = current location
    for k in range(4):                                # take-off is vertical: still slow horizontally
        local = (truth[0] - home[0], truth[1] - home[1])
        if legacy:
            if k == 0:                                # one blended sample, then frozen
                sample = (truth[0] - local[0], truth[1] - local[1])
                offset = tuple(0.9 * o + 0.1 * s for o, s in zip(offset, sample))
        else:
            frame.observe(575.0 + k * 0.2, truth, local, 0.1)
    local = (truth[0] - home[0], truth[1] - home[1])
    estimate = (local[0] + offset[0], local[1] + offset[1]) if legacy else frame.world((*local, 60.0))[:2]
    return math.dist(estimate, truth), (estimate[0] - truth[0], estimate[1] - truth[1])


def test_legacy_frozen_offset_reproduces_the_14_m_uav6_error():
    error, vector = creep_and_arm(WorldFrame(), legacy=True)
    assert error == pytest.approx(13.95, abs=0.6)                 # log: (-11.1, +8.45)
    assert vector[0] == pytest.approx(UAV6_OFFSET[0], abs=0.6) and vector[1] == pytest.approx(UAV6_OFFSET[1], abs=0.6)


def test_world_frame_follows_the_home_reset_at_arming():
    frame = WorldFrame()
    error, _ = creep_and_arm(frame, legacy=False)
    assert error < 0.3
    assert len(frame.resets) == 1 and frame.resets[0]["error_m"] == pytest.approx(15.6, abs=0.3)


def test_world_frame_ignores_one_outlier_and_fast_samples():
    frame = WorldFrame()
    for k in range(20):
        frame.observe(k, (100.0, 50.0), (10.0, 5.0), 0.0)
    frame.observe(20, (120.0, 50.0), (10.0, 5.0), 0.0)            # one GPS glitch
    frame.observe(21, (100.0, 50.0), (10.0, 5.0), 0.0)
    frame.observe(22, (140.0, 50.0), (10.0, 5.0), 8.0)            # in fast flight: lag-biased
    assert frame.offset == pytest.approx((90.0, 45.0), abs=0.05) and not frame.resets


# ------------------------------------------------------------------ 2. leg outcomes
def test_move_watch_reports_a_stall_short_of_the_goal_not_an_arrival():
    watch = MoveWatch((0, 0, 60), (100, 0, 60), 0.0, 3.0)
    assert watch.update(5.0, (60, 0, 60), settled=False) == "moving"
    for t in range(6, 20):
        outcome = watch.update(float(t), (86.0, 0, 60), settled=True)       # 14 m short, stopped
    assert outcome == STALLED and watch.error_m == pytest.approx(14.0)
    assert MoveWatch((0, 0, 60), (100, 0, 60), 0.0, 3.0).update(9.0, (99, 1, 60), True) == REACHED


def test_move_watch_never_cuts_a_long_leg_that_is_still_progressing():
    watch = MoveWatch((0, 0, 35), (450, 0, 35), 0.0, 3.0)
    assert watch.timeout_s > 100.0                                  # the old watchdog cut at 30 s
    for t in range(1, 46):
        assert watch.update(float(t), (10.0 * t, 0, 35), settled=False) != STALLED


# ------------------------------------------------------------------ 3. stalled relay
def test_relay_that_stops_short_is_not_reissued_forever_and_the_survey_resumes():
    """The seed-42 symptom: UAV6 reports 14 m short of its T9 station after every leg."""
    sc, planner = level5_planner()
    fleet = t9_fleet(sc)                         # UAV2 is on its pad charging, as at t=574 s
    t9 = PoiView("T9", (40.9, -57.2), priority=3)
    events, issued, surveyed = run(planner, fleet, [t9], 240, stuck="uav6", recharged_at=6)
    same_leg = [i for i in issued if i[0] == "uav6" and math.dist(i[2][:2], (-287.8, -31.6)) <= 1.0]
    assert len(same_leg) <= MAX_IDENTICAL_RETRIES            # the log had MOVE:220 then 235-241
    assert "LEG_STALLED" in names(events)
    assert {"RELAY_STATION_ADJUSTED", "RELAY_REPLACED"} & set(names(events))
    assert surveyed == {"T9"}, names(events)[-12:]
    assert len([i for i in issued if i[0] == "uav6"]) < 20


def test_relay_that_stops_where_the_chain_still_works_is_kept_there():
    sc, planner = level5_planner()
    fleet = t9_fleet(sc)
    t9 = PoiView("T9", (40.9, -57.2), priority=3)
    events, _, surveyed = run(planner, fleet, [t9], 120, stuck="uav6", offset=(6.0, -2.0))
    adjusted = [f for n, f in events if n == "RELAY_STATION_ADJUSTED"]
    assert adjusted and "certified where the relay holds" in adjusted[0]["reason"]
    assert surveyed == {"T9"}


def test_unreachable_station_goes_to_a_recharged_aircraft():
    sc, planner = level5_planner()
    fleet = t9_fleet(sc)
    t9 = PoiView("T9", (40.9, -57.2), priority=3)
    # 40 m short every time: too far to keep, and every alternative point stalls as well
    events, issued, surveyed = run(planner, fleet, [t9], 240, stuck="uav6", offset=(-32.0, 25.0),
                                   recharged_at=6)
    replaced = [f for name, f in events if name == "RELAY_REPLACED"]
    assert replaced and replaced[0]["from"] == "uav6" and replaced[0]["to"] == "uav2"
    assert surveyed == {"T9"}


def test_infeasible_relay_defers_the_job_with_a_reason_and_other_work_resumes():
    sc, planner = level5_planner()
    fleet = t9_fleet(sc)                       # uav2 still charging: nobody can replace uav6
    t9 = PoiView("T9", (40.9, -57.2), priority=3, known_t=455.0)
    near = PoiView("T5", (-54.4, -25.2), priority=1, known_t=620.0)
    events, _, surveyed = run(planner, fleet, [t9, near], 200, stuck="uav6", offset=(-32.0, 25.0))
    deferred = [f for name, f in events if name == "WORK_DEFERRED" and f["target"] == "T9"]
    assert deferred and "unreachable" in deferred[0]["reason"]
    assert ("ASSIGNED", "T5") in [(n, f.get("poi_id")) for n, f in events]
    assert planner.deferred_jobs["T9"]["reason"].startswith("relay station unreachable")


# ------------------------------------------------------------------ 4. returns and handoffs
def test_low_battery_relay_is_rotated_through_a_staged_handoff():
    sc, planner = level5_planner()
    fleet = t9_fleet(sc, uav2_ready=True)
    t9 = PoiView("T9", (40.9, -57.2), priority=3)
    for k in range(80):                         # bring the T9 chain onto station first
        plan = planner.plan(574.0 + k, list(fleet.values()), [t9])
        apply(fleet, plan.tasks)
        if planner.work and not planner._work_in_motion(planner.work) and all(
                math.dist(fleet[u].pos, g) <= 3.0 for u, g in planner.work.goals.items()):
            break
    planner.work.surveying = False
    low = next(u for u in planner.work.goals if u not in (planner.work.surveyor, "uav6"))
    formation = [fleet[u] for u in planner.work.goals]
    need = planner._fold_needs(formation)[low]
    # below the rotation trigger, still above the fold trigger
    fleet[low] = replace(fleet[low], batt=need + planner.p.trigger_margin_pct + 3.0)
    events = []
    gate = planner.guard
    for k in range(120):
        plan = planner.plan(700.0 + k, list(fleet.values()), [t9])
        events += plan.events
        # the surveyor keeps a certified path to the GCS at every step of the handoff
        airborne = {u.id: (u.pos, u.pos) for u in fleet.values() if u.airborne}
        gate.clear_cache()
        assert planner.work.surveyor in gate.reach(airborne, live=True)
        apply(fleet, plan.tasks)
        if "RELAY_HANDOFF" in names(events) and not fleet[low].airborne:
            break
    rotation = [f for n, f in events if n == "RELAY_ROTATION"]
    assert rotation and rotation[0]["low"] == low
    fresh = rotation[0]["replacement"]
    assert fresh == "uav6" and fleet[fresh].batt > 90.0          # the charged reserve takes the slot
    assert "RELAY_HANDOFF" in names(events)
    assert low not in planner.work.goals and fresh in planner.work.goals


def fold(planner, fleet, t0, dt=2.0, horizon=600.0):
    """Closed-loop fold: legs take distance / 10 m/s + 6 s, packs drain at the cruise rate."""
    t, busy = t0, {}
    while t < t0 + horizon:
        plan = planner.plan(t, list(fleet.values()), [])
        for uid, (task,) in plan.tasks.items():
            if uid not in busy and fleet[uid].motion_done != task["id"]:
                u = fleet[uid]
                if task["kind"] == "move":
                    end = (*task["pos"], task["alt"])
                    duration = math.dist(u.pos[:2], end[:2]) / 10.0 + abs(u.pos[2] - end[2]) / 2.0 + 6.0
                else:
                    end = (*u.pad, 0.0)
                    duration = max(0.0, u.pos[2] - 10.0) / 2.0 + 22.0
                busy[uid] = (t + duration, task, end)
        for uid, u in fleet.items():
            if u.airborne:
                fleet[uid] = replace(u, batt=u.batt - dt * 6.5 / 60.0)
        for uid, (done, task, end) in list(busy.items()):
            if t >= done:
                state = "HOLD" if task["kind"] == "move" else "LANDED"
                fleet[uid] = replace(fleet[uid], pos=end, state=state, motion_done=task["id"],
                                     motion_outcome=REACHED if task["kind"] == "move" else "landed")
                del busy[uid]
        if all(not u.airborne for u in fleet.values()):
            return t
        t += dt
    return None


def test_several_aircraft_returning_at_once_land_on_their_pads_with_the_reserve():
    sc, planner = level5_planner()
    # The T9 formation (truth) with every pack 1 % above the new return trigger.
    positions = {"uav1": (40.9, -57.2, 33.4), "uav3": (-123.5, -44.4, 60.0), "uav4": (-205.6, -38.0, 60.0),
                 "uav5": (-41.3, -50.8, 60.0)}
    fleet = {u["id"]: UavView(u["id"], positions.get(u["id"], (*u["pad_m"], 0.0)), u["cruise_alt_m"],
                              tuple(u["pad_m"]), batt=100.0, state="HOLD" if u["id"] in positions else "READY")
             for u in sc["uavs"]}
    fleet["uav6"] = UavView("uav6", (-287.8, -31.6, 60.0), 50.0, (-380.0, 32.0), batt=70.0, state="HOLD")
    needs = planner._fold_needs([u for u in fleet.values() if u.airborne])
    for uid in positions:
        fleet[uid] = replace(fleet[uid], batt=needs[uid] + planner.p.trigger_margin_pct + 1.0)
    assert planner.plan(900.0, list(fleet.values()), []).events == []     # not yet
    for uid in positions:
        fleet[uid] = replace(fleet[uid], batt=fleet[uid].batt - 1.5)
    first = planner.plan(901.0, list(fleet.values()), [])
    assert ("CONNECTED_RECHARGE" in names(first.events)) and planner.recovery == "battery"
    apply(fleet, {})
    landed_t = fold(planner, fleet, 902.0)
    assert landed_t is not None
    for uid, u in fleet.items():
        assert math.dist(u.pos[:2], u.pad) <= 3.0
        assert u.batt >= planner.p.reserve_pct, (uid, u.batt)


def test_a_blocked_return_leg_escalates_to_an_independent_flight_home():
    sc, planner = level5_planner()
    fleet = [UavView("uav1", (-120.0, -60.0, 30.0), 30.0, (-350.0, -84.0), batt=19.0, state="HOLD")]
    planner.guard.allows = lambda *a, **k: False          # every guarded home leg is refused
    events, tasks = [], {}
    for k in range(int(BLOCKED_ESCALATE_S) + 3):
        plan = planner.plan(1000.0 + k, fleet, [])
        events += plan.events
        tasks = plan.tasks
    escalated = [f for n, f in events if n == "RETURN_ESCALATED"]
    assert escalated and escalated[0]["uav"] == "uav1"
    assert tasks["uav1"][0]["kind"] == "return"


def test_the_recorded_return_formation_no_longer_freezes():
    """Planner view at t=939 s (estimates): every home leg failed the strict gate."""
    sc, planner = level5_planner()
    pads = {u["id"]: tuple(u["pad_m"]) for u in sc["uavs"]}
    pads["uav6"] = (-380.0, 32.0)
    view = {"uav1": ((-81.64, -74.17, 30.46), 19.38), "uav3": ((-182.29, -55.81, 35.18), 23.06),
            "uav4": ((-220.7, -55.86, 55.2), 22.83), "uav5": ((-119.54, -31.71, 35.13), 21.12),
            "uav6": ((-309.94, -14.65, 35.21), 69.78), "uav2": ((-351.41, -55.01, 0.19), 100.0)}
    fleet = [UavView(uid, pos, 30.0, pads[uid], batt=b, state="HOLD" if pos[2] > 1 else "READY")
             for uid, (pos, b) in view.items()]
    spans = {u.id: (u.pos, u.pos) for u in fleet if u.airborne}
    gate = planner.guard
    assert gate.reach(spans) == {"uav6"}                    # split in the model
    planner.recovery = "battery"
    plan = planner.plan(939.0, fleet, [])
    moved = {uid for uid, (task,) in plan.tasks.items() if task["kind"] == "move"}
    assert {"uav1", "uav3", "uav4", "uav5"} & moved
    for uid in moved:                                        # every admitted leg heals or holds
        task = plan.tasks[uid][0]
        u = next(x for x in fleet if x.id == uid)
        end = (*task["pos"], task["alt"])
        assert math.dist(end[:2], pads[uid]) < math.dist(u.pos[:2], pads[uid])


def test_heal_never_cuts_a_radio_path_that_works_now():
    gcs = (0.0, 0.0, 10.0)
    gate = MotionGate(RelayPlanner(RadioParams()), gcs)
    a, b = (90.0, 0.0, 30.0), (186.0, 0.0, 30.0)            # a-b 96 m: live, not certified
    static = {"a": (a, a), "b": (b, b)}
    assert gate.reach(static) == {"a"} and gate.reach(static, live=True) == {"a", "b"}
    away = dict(static, a=(a, (60.0, 0.0, 30.0)))
    assert not gate.allows(away, "a", heal=True)            # would strand b (seed-11 regression)
    closer = dict(static, b=(b, (170.0, 0.0, 30.0)))
    assert gate.allows(closer, "b", heal=True)


# ------------------------------------------------------------------ 5. routing at the range edge
def links(me, *rows):
    return [SimpleNamespace(a=me, b=peer, up=True, pdr=1.0, distance_m=d) for peer, d in rows]


def test_route_leaves_a_link_that_the_next_sample_will_show_down():
    r = RouteTable("uav1", max_range_m=100.0)
    for t in (1.0, 2.0, 3.0):
        r.on_frame("uav3", int(t), t)
        r.on_frame("uav2", int(t), t)
    r.on_advert("uav3", 1.0, next_hop="gcs", hops=1, t=3.0)
    r.on_advert("uav2", 2.0, next_hop="uav5", hops=2, t=3.0)
    r.observe_links(links("uav1", ("uav3", 96.5), ("uav2", 44.8)), 3.0)
    r.update(3.0)
    assert r.next_hop == "uav3"                             # cheaper and still fine
    r.observe_links(links("uav1", ("uav3", 99.0), ("uav2", 44.8)), 3.5)   # +5 m/s: crosses 100 m
    r.update(3.5)
    assert r.next_hop == "uav2"


def test_a_healthy_link_moving_away_is_not_abandoned_early():
    """A longer look-ahead switched UAV6 off a 92 m GCS link and pushed a 5-hop chain over max_hops."""
    r = RouteTable("uav6", max_range_m=100.0)
    for t in (1.0, 2.0):
        r.on_frame("gcs", int(t), t)
        r.on_frame("uav1", int(t), t)
    r.on_advert("gcs", GCS_COST, t=2.0)
    r.on_advert("uav1", 1.0, next_hop="gcs", hops=1, t=2.0)
    r.observe_links(links("uav6", ("gcs", 90.0), ("uav1", 62.5)), 2.0)
    r.observe_links(links("uav6", ("gcs", 92.3), ("uav1", 62.5)), 2.5)   # 4.6 m/s outbound
    r.update(2.5)
    assert r.next_hop == "gcs" and r.hops == 1


def test_gcs_reply_avoids_the_reverse_hop_at_the_range_edge():
    """gcs-29 at t=83 s went to uav4 at 102.9 m while uav3 at 71 m also carried uav1's frames."""
    r = RouteTable("gcs", "gcs", max_range_m=100.0)
    r.observe_links(links("gcs", ("uav4", 94.7), ("uav3", 71.4)), 81.5)
    r.observe_links(links("gcs", ("uav4", 99.6), ("uav3", 71.4)), 82.5)
    assert r.pick_hop(["uav4", "uav3"]) == "uav3"
    assert r.pick_hop(["uav4"]) == "uav4"                   # nothing better: still try it


# ------------------------------------------------------------------ 6. referee
def test_pad_check_uses_truth_and_the_pad_tolerance():
    pads = {"uav1": (-350.0, -84.0), "uav6": (-380.0, 32.0), "uav2": (-350.0, -55.0)}
    touchdowns = {"uav1": [{"t": 1205.8, "truth": (-80.97, -73.66, 0.2), "battery_pct": 0.0,
                            "estimate_error_m": 268.22}],
                  "uav6": [{"t": 1777.0, "truth": (-380.02, 32.01, 0.2), "battery_pct": 0.0,
                            "estimate_error_m": 14.04}],
                  "uav2": []}
    final_state = {"uav1": "LANDED", "uav6": "LANDED", "uav2": "LANDED"}
    final_truth = {"uav1": (-158.9, -76.44, 0.2), "uav6": (-380.11, 32.05, 0.19), "uav2": (-350.0, -54.98, 0.19)}
    s = landing_summary(touchdowns, pads, final_state, final_truth, 3.0)
    assert s["uav1"]["final_error_m"] == pytest.approx(269.2, abs=0.1) and not s["uav1"]["landings"][0]["on_pad"]
    assert s["uav6"]["final_error_m"] == pytest.approx(0.02, abs=0.01)          # not the 14.04 estimate
    assert s["uav1"]["end_drift_m"] < 0                                          # it slid after landing
    assert not s["uav2"]["flown"] and s["uav2"]["grounded"]
    assert depleted_aircraft(touchdowns, [{"type": "BATTERY_LAND_EMERGENCY", "src": "uav1"}]) == ["uav1", "uav6"]


def test_latency_completion_and_comm_breakdowns_are_reported_separately():
    pois = {f"T{i}": {"report_latency_s": 0.1 if i <= 4 else None, "completed_at_gcs": i <= 4} for i in range(1, 11)}
    lat = latency_summary(pois, 10.0)
    assert lat["samples"] == 4 and lat["expected"] == 10 and lat["pass"]
    assert completion_time(pois, [538.7], 34.5) is None
    rows = [dict(t="83.008", src="gcs", dst="uav4", final_dst="uav1", kind="TASKS", msg_id="gcs-29", attempt="1",
                 delivered="0", reason="no_link", route="gcs"),
            dict(t="85.204", src="gcs", dst="uav3", final_dst="uav1", kind="TASKS", msg_id="gcs-29", attempt="3",
                 delivered="1", reason="", route="gcs"),
            dict(t="85.216", src="gcs", dst="uav1", final_dst="uav1", kind="TASKS", msg_id="gcs-29", attempt="3",
                 delivered="1", reason="", route="gcs|uav3"),
            dict(t="90.0", src="uav1", dst="*", final_dst="*", kind="STATUS", msg_id="", delivered="0",
                 reason="no_link", route="uav1")]
    e2e = task_delivery(rows)
    assert e2e["sent"] == 1 and e2e["delivered"] == 1 and e2e["latency_max_s"] == pytest.approx(2.208)
    hop = hop_losses(rows)
    assert hop["tx"] == 3 and hop["failures_by_reason"] == {"no_link": 1}
    split = loss_split([{"uav": "uav1", "t": 1341.0, "detection_s": 45.9, "airborne": False},
                        {"uav": "uav3", "t": 400.0, "detection_s": 8.0}], lambda u, t: True)
    assert [e["uav"] for e in split["after_landing"]] == ["uav1"] and [e["uav"] for e in split["in_flight"]] == ["uav3"]
