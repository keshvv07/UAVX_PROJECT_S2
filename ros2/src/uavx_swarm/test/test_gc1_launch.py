from dataclasses import replace

from uavx_swarm.common import load_scenario
from uavx_swarm.mission_plan import ConnectedParams, ConnectedPlanner, PoiView, UavView, Work
from uavx_swarm.radio_model import load_radio_params
from uavx_swarm.relay_plan import RelayParams, RelayPlanner
from uavx_swarm.world_map import WorldMap


def setup_formation(second_pad_y=15.0):
    scenario = load_scenario("gc1")
    antenna = scenario["gcs"]["position_m"]
    radio = RelayPlanner(load_radio_params(scenario), RelayParams(**scenario["relay"]),
                         WorldMap.for_scenario(scenario))
    radio.set_gcs(antenna)
    planner = ConnectedPlanner(radio, antenna, ConnectedParams.from_cfg(scenario["gcs_logic"]))
    near = UavView("near", (-606.0, -15.0, 0.0), 30.0, (-606.0, -15.0))
    far = UavView("far", (-606.0, second_pad_y, 0.0), 38.0, (-606.0, second_pad_y))
    surveyor = UavView("survey", (-612.0, -3.0, 0.0), 34.0, (-612.0, -3.0))
    fleet = {uav.id: uav for uav in (near, far, surveyor)}
    job = PoiView("T-test", (-421.0, 0.0))
    target = (*job.pos, 35.0)
    chain = radio.decide(job.id, antenna, target, budget=2)
    assert chain.relays == 2
    goals = dict(zip(fleet, (*chain.points, target)))
    return planner, fleet, Work(job, "survey", goals, chain)


def test_relays_launch_in_chain_order_and_use_independent_apron_exits():
    planner, fleet, work = setup_formation()
    planner._move_batch(fleet, work.goals, work=work)
    assert list(planner.commands) == ["near", "far"]
    for uid, task in planner.commands.items():
        assert task["takeoff"]
        assert task["alt"] == planner._lane_alt(fleet[uid], 35.0)   # 32 m north lane, 8 m south lane
    for uid in planner.commands:
        uav = fleet[uid]
        fleet[uid] = replace(uav, state="HOLD", pos=(*uav.pad, planner._lane_alt(uav, 35.0)))
    planner.commands.clear()
    planner._move_batch(fleet, work.goals, work=work)
    assert planner.commands["near"]["pos"][0] > -600.0
    assert planner.commands["far"]["pos"][0] > -600.0


def test_nearby_pads_hold_when_running_climbs_would_trap_the_egress():
    planner, fleet, work = setup_formation(second_pad_y=-9.0)
    planner._move_batch(fleet, work.goals, work=work)
    assert list(planner.commands) == ["near"]


def test_surveyor_delay_depends_on_relay_travel_remaining():
    planner, fleet, work = setup_formation()
    assert not planner._surveyor_launch_ready(work, fleet)
    fleet.update({uid: replace(fleet[uid], state="HOLD", pos=(*fleet[uid].pad, 5.0))
                  for uid in ("near", "far")})
    assert not planner._surveyor_launch_ready(work, fleet)
    fleet.update({uid: replace(fleet[uid], pos=work.goals[uid]) for uid in ("near", "far")})
    assert planner._surveyor_launch_ready(work, fleet)
