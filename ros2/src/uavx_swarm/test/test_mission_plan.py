"""The live-only planner must preserve coverage during dispatch and return."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from uavx_swarm.common import load_scenario
from uavx_swarm.connected_motion import MotionGate
from uavx_swarm.mission_plan import ConnectedParams, ConnectedPlanner, PoiView, UavView, Work
from uavx_swarm.radio_model import RadioParams, delivery_pdr, load_radio_params
from uavx_swarm.relay_plan import RelayParams, RelayPlanner
from uavx_swarm.routing import RouteTable
from uavx_swarm.world_map import WorldMap


def test_a_batch_cannot_rely_on_two_aircraft_moving_at_the_same_rate():
    gcs = (0.0, 0.0, 10.0)
    gate = MotionGate(RelayPlanner(RadioParams()), gcs)
    spans = {"relay": ((40.0, 0.0, 30.0), (90.0, 0.0, 30.0)),
             "surveyor": ((120.0, 0.0, 30.0), (170.0, 0.0, 30.0))}
    for i in (0, 1):
        assert gate.allows({u: (leg[i], leg[i]) for u, leg in spans.items()}, "surveyor")
    assert not gate.allows(spans, "surveyor")


def test_a_live_link_can_restore_its_planning_margin():
    gcs = (0.0, 0.0, 10.0)
    gate = MotionGate(RelayPlanner(RadioParams()), gcs)
    start = (94.5, 0.0, 10.0)
    assert gate.allows({"surveyor": (start, (90.0, 0.0, 10.0))}, "surveyor")
    assert not gate.allows({"surveyor": (start, start)}, "surveyor")
    assert not gate.allows({"surveyor": (start, (99.0, 0.0, 10.0))}, "surveyor")


@pytest.mark.parametrize("target,failed,expected_relays", [
    ("T7", False, ("uav4", "uav5")),
    ("T6", False, ("uav4", "uav5", "uav3")),
    ("T6", True, ("uav4", "uav5", "uav2")),
])
def test_level5_recorded_relay_formations_can_resume(target, failed, expected_relays):
    sc = load_scenario("level5")
    gcs = tuple(sc["gcs"]["position_m"])
    relay = RelayPlanner(load_radio_params(sc), RelayParams(**sc["relay"]), WorldMap.for_scenario(sc))
    relay.set_gcs(gcs)
    params = ConnectedParams.from_cfg(sc["gcs_logic"], sc["companion"]["battery"],
                                      separation_m=sc["companion"]["separation_m"])
    planner = ConnectedPlanner(relay, gcs, params)
    if target == "T6":
        poi = PoiView(target, (-113.1, 200.4), priority=3)
        original_relays = ("uav4", "uav5", "uav3")
        positions = [(-200.7, 152.2, 34.1), (-351.4, -55.01, 0.19), (-351.6, -25.9, 10.2),
                     (-305.32, 24.66, 59.97), (-241.82, 83.03, 59.68)]
    else:
        poi = PoiView(target, (-207.0, 146.5), priority=3)
        original_relays = ("uav4", "uav5")
        positions = [(-139.03, 130.69, 34.99), (-165.88, 40.13, 34.03), (-232.61, 22.44, 34.97),
                     (-315.08, 26.1, 60.04), (-261.81, 86.06, 59.76)]
    goal = (*poi.pos, 35.0)
    chain = relay.decide(poi.id, gcs, goal, budget=4)
    planner.work = Work(poi, "uav1", dict(zip((*original_relays, "uav1"), [*chain.points, goal])), chain)
    planner.blocked_work = poi.id
    fleet = {u["id"]: UavView(u["id"], pos, u["cruise_alt_m"], tuple(u["pad_m"]),
                              state="HOLD" if pos[2] >= 1.0 else "READY")
             for u, pos in zip(sc["uavs"], positions)}
    if failed:
        fleet["uav3"] = replace(fleet["uav3"], state="FAILED")

    for tick in range(20):
        plan = planner.plan(tick, list(fleet.values()), [poi])
        if planner.work.surveying:
            assert plan.tasks["uav1"][0]["kind"] == "survey"
            assert tuple(uid for uid in planner.work.goals if uid != "uav1") == expected_relays
            return
        assert plan.tasks
        for uid, (task,) in plan.tasks.items():
            uav = fleet[uid]
            position = (*task["pos"], task["alt"]) if task["kind"] == "move" else (*uav.pad, 0.0)
            state = "HOLD" if task["kind"] == "move" else "READY"
            fleet[uid] = replace(uav, pos=position, state=state, motion_done=task["id"])
    pytest.fail(f"{target} remained blocked after replaying the recorded formation")


def test_unreachable_poi_is_deferred_with_no_launch():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    fleet = [UavView("uav1", (0, 0, 0), 25, (0, 0))]
    out = planner.plan(1, fleet, [PoiView("far", (170, 0))])
    assert not out.tasks and not out.owners
    assert any(name == "WORK_DEFERRED" for name, _ in out.events)


def test_t9_uses_the_nearby_parked_aircraft_at_the_first_station():
    sc = load_scenario("level5")
    gcs = tuple(sc["gcs"]["position_m"])
    relay = RelayPlanner(load_radio_params(sc), RelayParams(**sc["relay"]), WorldMap.for_scenario(sc))
    relay.set_gcs(gcs)
    planner = ConnectedPlanner(relay, gcs, ConnectedParams.from_cfg(sc["gcs_logic"]))
    planner.last_surveyor = "uav1"
    planner.station_assignments = {"uav4": (-303.9, 24.7, 60.0), "uav5": (-240.3, 83.3, 60.0),
                                   "uav3": (-176.7, 141.8, 60.0)}
    positions = [(-114.32, 200.34, 35.92), (-350.07, -54.94, 0.19), (-176.7, 141.79, 59.99),
                 (-303.91, 24.72, 60.14), (-240.25, 83.29, 59.87)]
    fleet = {u["id"]: UavView(u["id"], pos, u["cruise_alt_m"], tuple(u["pad_m"]),
                              state="HOLD" if pos[2] >= 1.0 else "READY")
             for u, pos in zip(sc["uavs"], positions)}
    poi = PoiView("T9", (40.9, -57.2), priority=3)

    for tick in range(20):
        plan = planner.plan(tick, list(fleet.values()), [poi])
        assert tuple(planner.work.goals) == ("uav2", "uav4", "uav5", "uav3", "uav1")
        if planner.work.surveying:
            assert plan.tasks["uav1"][0]["kind"] == "survey"
            return
        assert plan.tasks
        for uid, (task,) in plan.tasks.items():
            assert task["kind"] == "move"
            fleet[uid] = replace(fleet[uid], state="HOLD", pos=(*task["pos"], task["alt"]),
                                 motion_done=task["id"])
    pytest.fail("T9 did not dispatch after minimizing relay travel")


def test_waits_for_contact_and_does_not_replace_a_move_before_arrival():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    fleet = [UavView("uav1", (0, 0, 0), 25, (0, 0))]
    job = PoiView("near", (70, 0))
    assert not planner.plan(1, [replace(fleet[0], connected=False)], [job]).tasks
    first = planner.plan(2, fleet, [job]).tasks
    assert first["uav1"][0]["kind"] == "move"
    assert planner.plan(3, fleet, [job], recall="abort").tasks == first


def test_after_takeoff_the_survey_leg_starts_from_the_airborne_position():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    job = PoiView("near", (60, 0))
    parked = UavView("uav2", (-5, -4, 0.2), 35, (0, 0))
    launch = planner.plan(1, [parked], [job]).tasks["uav2"][0]
    assert launch["takeoff"] and launch["pos"] == [-5, -4]

    airborne = replace(parked, pos=(0, 0, 35), state="HOLD", motion_done=launch["id"])
    next_leg = planner.plan(30, [airborne], [job]).tasks["uav2"][0]
    assert not next_leg["takeoff"]
    assert next_leg["pos"] == [50.0, 0.0]


def test_t7_dispatches_while_the_spare_parks_and_lands_within_pad_tolerance():
    sc = load_scenario("level5")
    gcs = tuple(sc["gcs"]["position_m"])
    relay = RelayPlanner(load_radio_params(sc), RelayParams(**sc["relay"]), WorldMap.for_scenario(sc))
    relay.set_gcs(gcs)
    planner = ConnectedPlanner(relay, gcs, ConnectedParams.from_cfg(sc["gcs_logic"]))
    job = PoiView("T7", (-207.0, 146.5), priority=3)
    target = (*job.pos, 35.0)
    chain = relay.decide(job.id, gcs, target, budget=4)
    planner.work = Work(job, "uav1", dict(zip(("uav3", "uav2", "uav1"), [*chain.points, target])), chain)
    parking = {"id": "MOVE:240", "kind": "move", "pos": [-350.0, 32.0], "alt": 9.85}
    planner.commands["uav5"] = parking
    positions = [(-208.59, 146.31, 34.51), (-261.58, 86.09, 59.65), (-315.36, 26.07, 60.02),
                 (-351.81, 3.01, 0.0), (-351.84, 31.70, 9.82)]
    fleet = [UavView(u["id"], pos, u["cruise_alt_m"], tuple(u["pad_m"]),
                     state="HOLD" if pos[2] >= 1.0 else "READY")
             for u, pos in zip(sc["uavs"], positions)]

    plan = planner.plan(606, fleet, [job])
    assert plan.tasks["uav5"] == [parking]
    assert plan.tasks["uav1"][0]["kind"] == "survey"

    fleet[-1] = replace(fleet[-1], motion_done=parking["id"])
    plan = planner.plan(607, fleet, [job])
    assert plan.tasks["uav5"][0]["kind"] == "land"
    assert plan.tasks["uav5"][0]["reason"] == "park"
    assert plan.tasks["uav1"][0]["kind"] == "survey"


def test_parked_relays_charge_without_blocking_an_available_surveyor():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10),
                                ConnectedParams(recharge_max_cycles=2))
    fleet = [UavView("uav1", (15, 0, 0), 30, (15, 0)),
             UavView("uav4", (0, 30, 0), 30, (0, 30), batt=27.37),
             UavView("uav5", (0, -30, 0), 30, (0, -30), batt=24.42),
             UavView("spent", (-30, 0, 0), 30, (-30, 0), batt=10, recharges=2)]
    plan = planner.plan(1, fleet, [PoiView("urgent", (60, 0), priority=5)])
    assert plan.owners == {"urgent": "uav1"}
    assert plan.tasks["uav1"][0]["kind"] == "move"
    assert {uid for uid, (task,) in plan.tasks.items() if task["kind"] == "recharge"} == {"uav4", "uav5"}
    assert "spent" not in plan.tasks


def test_critical_battery_starts_home_while_another_leg_finishes():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    fleet = [UavView("critical", (45, 0, 25), 25, (0, 0), batt=19.9, state="HOLD"),
             UavView("moving", (-35, 0, 25), 25, (-30, 0), state="MOVE")]
    moving = {"id": "MOVE:8", "kind": "move", "pos": [-55, 0], "alt": 25}
    planner.commands["moving"] = moving
    plan = planner.plan(1, fleet, [PoiView("outside", (60, 0))])
    assert planner.recovery == "battery" and not plan.owners
    assert plan.tasks["moving"] == [moving]
    assert plan.tasks["critical"][0]["pos"] == [45, 0]
    assert plan.tasks["critical"][0]["alt"] == 10.0


def test_uav3_can_land_vertically_at_its_pad_with_estimator_offset():
    sc = load_scenario("level5")
    gcs = tuple(sc["gcs"]["position_m"])
    relay = RelayPlanner(load_radio_params(sc), RelayParams(**sc["relay"]), WorldMap.for_scenario(sc))
    relay.set_gcs(gcs)
    planner = ConnectedPlanner(relay, gcs, ConnectedParams.from_cfg(sc["gcs_logic"]))
    uav = UavView("uav3", (-352.26, -26.0, 10.6), 38.0, (-350.0, -26.0), batt=16.46, state="HOLD")
    descent = (uav.pos, (*uav.pos[:2], 0.0))
    assert not planner.guard.free(descent, 8.0)
    assert planner.guard.free(descent, 8.0, landing_pad=uav.pad)
    assert planner.plan(1000.0, [uav], []).tasks["uav3"][0]["kind"] == "land"


@pytest.mark.parametrize("job", [PoiView("T4", (19.1, 149.8), priority=3),
                                PoiView("T8", (22.3, -115.3), priority=1)])
def test_grounded_reserve_preserves_four_relay_jobs_after_one_loss(job):
    sc = load_scenario("level5")
    gcs = tuple(sc["gcs"]["position_m"])
    relay = RelayPlanner(load_radio_params(sc), RelayParams(**sc["relay"]), WorldMap.for_scenario(sc))
    relay.set_gcs(gcs)
    planner = ConnectedPlanner(relay, gcs, ConnectedParams.from_cfg(sc["gcs_logic"]))
    fleet = [UavView(u["id"], (*u["pad_m"], 0.0), u["cruise_alt_m"], tuple(u["pad_m"]))
             for u in sc["uavs"]]
    fleet.append(UavView("uav6", (-380.0, 32.0, 0.0), 50.0, (-380.0, 32.0), reserve=True))
    planner.plan(1.0, fleet, [job])
    assert planner.work.chain.relays == 4
    assert "uav6" not in planner.work.goals

    fleet[2] = replace(fleet[2], link="LOST", state="FAILED")
    planner.commands.clear()
    plan = planner.plan(2.0, fleet, [job])
    assert plan.owners == {job.id: "uav1"}
    assert "uav3" not in planner.work.goals and "uav6" in planner.work.goals
    assert ("RESERVE_ASSIGNED", {"uav": "uav6", "poi_id": job.id}) in plan.events


def test_confirmed_relay_loss_does_not_block_work_on_the_connected_side():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    fleet = [
        UavView("ready", (0, 0, 0), 30, (0, 0)),
        UavView("silent", (180, 0, 30), 30, (15, 0), state="HOLD", connected=False),
        UavView("failed", (90, 0, 0), 30, (30, 0), state="FAILED", link="LOST"),
    ]
    plan = planner.plan(1.0, fleet, [PoiView("reachable", (50, 0))])
    assert plan.owners == {"reachable": "ready"}
    assert set(plan.tasks) == {"ready"}


@pytest.mark.parametrize("recovering", [False, True])
def test_isolated_aircraft_does_not_block_reassignment_or_relaunch(recovering):
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    ready = UavView("ready", (0, 0, 0), 30, (0, 0))
    isolated = UavView("isolated", (180, 0, 30), 30, (15, 0), state="MOVE", connected=False)
    landed = UavView("landed", (90, 0, 0), 30, (25, 0), state="LANDED", batt=0)
    job = PoiView("reachable", (50, 0))
    goal = (*job.pos, ready.alt)
    chain = planner.relay.decide(job.id, planner.gcs, goal, budget=0)
    planner.work = Work(job, isolated.id, {isolated.id: goal}, chain)
    last_leg = {"id": "MOVE:8", "kind": "move", "pos": [160, 0], "alt": 30}
    planner.commands[isolated.id] = last_leg
    if recovering:
        planner.recovery = "battery"
    plan = planner.plan(1.0, [ready, isolated, landed], [job])
    assert planner.recovery is None
    assert plan.owners == {job.id: ready.id}
    assert plan.tasks[ready.id][0]["kind"] == "move"
    assert planner.commands[isolated.id] == last_leg


def _landing_node(companion, pos, gps=None, pad_s=90):
    from unittest.mock import Mock
    rc = {"enabled": True, "max_cycles": 2, "pad_s": pad_s, "to_pct": 100}
    sc = {"mission": {"detection_at_gcs": True}}
    ap = SimpleNamespace(armed=False) if gps is None else SimpleNamespace(armed=False, gps_position=gps)
    node = SimpleNamespace(mode="gcs", cfg={"recharge": rc}, sc=sc, ap=ap, pad_tol_m=3.0,
                           pad=(-350, -26), return_reason="battery emergency", connected_policy=True,
                           current=None, state_t=0, recharges=0, max_speed=0, max_alt=10, flight_s=1163.4,
                           done_ids=[], forwarded=0, battery=SimpleNamespace(pct=0, reset=Mock()),
                           radio=None, events=Mock(), _pos=lambda: pos, _set=Mock(), _broadcast_status=Mock())
    for name in ("_recharge_allowed", "_begin_recharge", "_pad_errors", "_over_pad"):
        setattr(node, name, getattr(companion.Companion, name).__get__(node))
    return node


def test_home_landing_on_the_launch_pad_recharges_after_90_seconds(monkeypatch):
    pytest.importorskip("rclpy")
    pytest.importorskip("uavx_interfaces.msg")
    from uavx_swarm.nodes import companion

    node = _landing_node(companion, (-352.26, -26, 0))
    monkeypatch.setattr(companion, "now_s", lambda _: 10.0)
    companion.Companion._st_landing(node)
    node._set.assert_called_once_with("RECHARGE", cycle=1)
    monkeypatch.setattr(companion, "now_s", lambda _: 99.9)
    companion.Companion._st_recharge(node)
    node.battery.reset.assert_not_called()
    monkeypatch.setattr(companion, "now_s", lambda _: 100.0)
    companion.Companion._st_recharge(node)
    node.battery.reset.assert_called_once_with(100.0)
    node._set.assert_called_with("READY")
    node._broadcast_status.assert_called_with(urgent=True)


@pytest.mark.parametrize("pos,gps", [((-354.5, -26, 0), None),                 # 4.5 m off the pad
                                     ((-351.0, -26, 0), (-364.0, -26.0))])     # estimate and GPS disagree
def test_no_charge_off_the_launch_pad(monkeypatch, pos, gps):
    pytest.importorskip("rclpy")
    pytest.importorskip("uavx_interfaces.msg")
    from uavx_swarm.nodes import companion

    node = _landing_node(companion, pos, gps)
    monkeypatch.setattr(companion, "now_s", lambda _: 10.0)
    companion.Companion._st_landing(node)
    node._set.assert_called_once_with("LANDED")


def test_waiting_priority_prevents_repeated_newer_pois_from_overtaking():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    uav = UavView("uav1", (0, 0, 0), 30, (0, 0))
    waiting = PoiView("T2", (45, 0), priority=2, known_t=20.0)
    newer = PoiView("T9", (55, 0), priority=3, known_t=135.0)
    assert waiting.effective_priority(141.0) == 3
    assert planner.plan(141.0, [uav], [newer, waiting]).owners == {"T2": "uav1"}


def test_urgent_poi_preempts_lower_priority_transit_at_a_waypoint():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    uav = UavView("uav1", (0, 0, 0), 25, (0, 0))
    routine = PoiView("routine", (65, 0))
    urgent = PoiView("urgent", (45, 0), priority=5)
    first = planner.plan(1, [uav], [routine])
    command = first.tasks[uav.id][0]
    in_flight = replace(uav, state="MOVE", pos=(0, 0, 10))
    assert planner.plan(2, [in_flight], [routine, urgent]).tasks == first.tasks
    arrived = replace(uav, state="HOLD", pos=(*command["pos"], command["alt"]), motion_done=command["id"])
    next_plan = planner.plan(3, [arrived], [routine, urgent])
    assert next_plan.owners == {"urgent": "uav1"}
    assert ("PREEMPTED", {"target": "routine", "by": "urgent"}) in next_plan.events


def test_clean_links_deliver_every_frame_and_keep_the_hard_cutoff():
    assert delivery_pdr(0.85, True, 1.0, False) == 1.0
    assert delivery_pdr(0.85, True, 0.5, True) == pytest.approx(0.425)
    assert delivery_pdr(0.0, False, 1.0, False) == 0.0


def test_router_switches_to_an_already_heard_relay_when_direct_signal_ends():
    router = RouteTable("surveyor")
    for node, cost, hops in (("gcs", 0.0, 0), ("relay", 1.0, 1)):
        router.on_frame(node, 1, 1.0)
        router.on_frame(node, 2, 2.0)
        router.on_advert(node, cost, hops=hops, t=2.0)
    router.update(2.0)
    assert router.next_hop == "gcs"
    router.observe_links([SimpleNamespace(a="surveyor", b="gcs", up=False, pdr=0),
                          SimpleNamespace(a="relay", b="surveyor", up=True, pdr=1)])
    router.update(2.1)
    assert router.connected and router.next_hop == "relay"


@pytest.mark.parametrize("scenario", ["level3", "level4", "level5", "demo3d", "gc1"])
def test_bundled_fixed_targets_can_be_dispatched_and_recalled_in_the_motion_model(scenario):
    """Exercise the planner with ideal command completion. Gazebo dynamics are separate."""
    sc = load_scenario(scenario)
    gcs = tuple(sc["gcs"]["position_m"])
    relay = RelayPlanner(load_radio_params(sc), RelayParams(**sc.get("relay", {})), WorldMap.for_scenario(sc))
    relay.set_gcs(gcs)
    params = ConnectedParams.from_cfg(sc.get("gcs_logic"))
    planner = ConnectedPlanner(relay, gcs, params)
    fleet = {u["id"]: UavView(u["id"], (*u["pad_m"][:2], 0.0),
                              u["cruise_alt_m"], tuple(u["pad_m"][:2])) for u in sc["uavs"]}
    pois = {p["id"]: PoiView(p["id"], tuple(p["reported_m"][:2]), p["priority"], p["survey_s"])
            for p in sc["pois"]}
    surveyed = set()

    for tick in range(160):
        recall = "test recall" if len(surveyed) == len(pois) else None
        out = planner.plan(tick, list(fleet.values()), list(pois.values()), recall=recall)
        if all(u.state == "LANDED" for u in fleet.values()):
            assert surveyed == set(pois)
            return
        assert out.tasks, out.events
        for uid, tasks in out.tasks.items():
            task = tasks[0]
            u = fleet[uid]
            if task["kind"] == "move":
                fleet[uid] = replace(u, pos=(*task["pos"], task["alt"]),
                                     state="HOLD", motion_done=task["id"])
            elif task["kind"] == "land":
                fleet[uid] = replace(u, pos=(*u.pad, 0.0), state="LANDED", motion_done=task["id"])
            else:
                assert task["kind"] == "survey"
                job = task["id"]
                surveyed.add(job)
                pois[job] = replace(pois[job], status="DONE")
    pytest.fail(f"{scenario} did not finish guarded deployment and recall")
