"""The live-only planner must preserve coverage during dispatch and return."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from uavx_swarm.common import load_scenario
from uavx_swarm.connected_motion import MotionGate
from uavx_swarm.mission_plan import ConnectedParams, ConnectedPlanner, PoiView, UavView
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


def test_unreachable_poi_is_deferred_with_no_launch():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    fleet = [UavView("uav1", (0, 0, 0), 25, (0, 0))]
    out = planner.plan(1, fleet, [PoiView("far", (170, 0))])
    assert not out.tasks and not out.owners
    assert any(name == "WORK_DEFERRED" for name, _ in out.events)


def test_waits_for_contact_and_does_not_replace_a_move_before_arrival():
    planner = ConnectedPlanner(RelayPlanner(RadioParams()), (0, 0, 10))
    fleet = [UavView("uav1", (0, 0, 0), 25, (0, 0))]
    job = PoiView("near", (70, 0))
    assert not planner.plan(1, [replace(fleet[0], connected=False)], [job]).tasks
    first = planner.plan(2, fleet, [job]).tasks
    assert first["uav1"][0]["kind"] == "move"
    assert planner.plan(3, fleet, [job], recall="abort").tasks == first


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
