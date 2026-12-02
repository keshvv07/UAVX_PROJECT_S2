"""The large fleet schedules overlapping jobs without relaxing the flight guard."""
from dataclasses import replace

import pytest

from uavx_swarm.mission_plan import ConnectedParams, ConnectedPlanner, Plan, PoiView, UavView
from uavx_swarm.radio_model import RadioParams
from uavx_swarm.relay_plan import RelayParams, RelayPlanner


def planner(r_comm=100.0, **params):
    gcs = (0, 0, 10)
    relay = RelayPlanner(RadioParams(max_range_m=r_comm), RelayParams(relay_alt_m=25.0))
    relay.set_gcs(gcs)
    return ConnectedPlanner(relay, gcs, ConnectedParams(
        speed_mps=10.0, parallel_jobs=2, max_relays=6, survey_alt_m=25.0, **params))


def aircraft(uid, pos, **kwargs):
    return UavView(uid, pos, 25.0, pos[:2], **kwargs)


def test_separate_pois_have_distinct_live_owners():
    scheduler = planner()
    jobs = [PoiView("east", (62, 0)), PoiView("west", (-62, 0))]
    fleet = [aircraft("u1", (10, 0, 25), state="HOLD"),
             aircraft("u2", (-30, 0, 25), state="HOLD")]
    result = scheduler.plan(1.0, fleet, jobs)
    assert set(result.owners) == {"east", "west"}
    assert len(set(result.owners.values())) == 2
    assert all(work.chain.mode == "LIVE" for work in scheduler.works.values())


@pytest.mark.parametrize("r_comm", [60.0, 100.0, 150.0])
def test_second_job_can_use_a_settled_relay_with_one_free_aircraft(r_comm):
    scheduler = planner(r_comm)
    anchor = (0.65 * r_comm, 0, 25)
    target = (1.25 * r_comm, 25, 25)
    relay = aircraft("relay", anchor, state="HOLD")
    crew = [aircraft("surveyor", (0, 0, 25), state="HOLD")]
    job = PoiView("beyond_direct_range", target[:2])
    result = scheduler._choose(Plan(), {u.id: u for u in crew}, [job], None,
                               shared={relay.id: anchor}, shared_fleet={relay.id: relay})
    assert result is not None
    assert result.goals[relay.id] == anchor
    assert result.goals[result.surveyor] == target
    assert result.chain.relays == 1


def test_aircraft_can_start_next_job_without_landing():
    scheduler = planner()
    fleet = [aircraft("u1", (60, 0, 25), state="HOLD")]
    first = PoiView("first", (60, 0))
    second = PoiView("next", (68, 8))
    assert scheduler.plan(1, fleet, [first]).owners == {"first": "u1"}
    plan = scheduler.plan(23, fleet, [replace(first, status="DONE"), second])
    assert plan.owners == {"next": "u1"}
    assert plan.tasks["u1"][0]["kind"] == "move"
    assert plan.tasks["u1"][0]["takeoff"] is False


def test_relay_is_kept_airborne_for_consecutive_jobs():
    scheduler = planner()
    first = PoiView("first", (140, 0))
    target = (*first.pos, 25)
    chain = scheduler.relay.decide(first.id, scheduler.gcs, target, budget=1)
    fleet = [aircraft("u1", target, state="HOLD"),
             aircraft("u2", chain.points[0], state="HOLD")]
    scheduler.plan(1, fleet, [first])
    station = scheduler.work_for("first").goals["u2"]
    followup = PoiView("next", (143, 3))
    plan = scheduler.plan(25, fleet, [replace(first, status="DONE"), followup])
    assert plan.owners == {"next": "u1"}
    assert scheduler.work_for("next").goals["u2"] == pytest.approx(station, abs=3)
    assert "u2" not in plan.tasks


def test_dispatch_accounts_for_mission_clock_and_survey_time():
    scheduler = planner(mission_time_s=100.0)
    fleet = [aircraft("u1", (60, 0, 25), state="HOLD")]
    job = PoiView("late", (62, 0), survey_s=20.0)
    out = scheduler.plan(1000.0, fleet, [job], mission_t=90.0)
    assert not out.owners
    assert any(event == "WORK_DEFERRED" and "mission time" in row["reason"] for event, row in out.events)


def test_finishing_nearby_uses_margin_only_with_safe_return_reserve():
    scheduler = planner(reserve_pct=20.0)
    job = PoiView("near", (55, 0), survey_s=5.0)
    uav = UavView("u1", (55, 0, 25), 25.0, (0, 0), state="HOLD")
    scheduler.plan(1, [uav], [job])
    need = scheduler._fold_needs([uav])[uav.id]
    enough = replace(uav, batt=need + 3.0)
    assert scheduler._return_trigger([enough])
    assert scheduler._can_finish_nearby([enough])
    assert not scheduler._can_finish_nearby([replace(uav, batt=need)])
    assert not scheduler._can_finish_nearby([replace(enough, battery_rth=True)])
