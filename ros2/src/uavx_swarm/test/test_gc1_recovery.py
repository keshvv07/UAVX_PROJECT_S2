"""GC1 parallel jobs after the 1 Dec Gazebo run (0/10 PoIs): each formation folds on its own,
idle aircraft recharge early, the soonest aircraft surveys, a sweep can run beside two PoI
jobs, and the planner log reports a deferred job once per retry window."""
from dataclasses import replace

from uavx_swarm import coverage as cov
from uavx_swarm.mission_plan import (DEFER_RETRY_S, IDLE_HOLD_S, ConnectedParams, ConnectedPlanner, Plan,
                                     PoiView, UavView)
from uavx_swarm.radio_model import RadioParams
from uavx_swarm.relay_plan import RelayParams, RelayPlanner


def planner(parallel_jobs=2, sectors=(), **params):
    gcs = (0, 0, 10)
    relay = RelayPlanner(RadioParams(max_range_m=100.0), RelayParams(relay_alt_m=25.0))
    relay.set_gcs(gcs)
    return ConnectedPlanner(relay, gcs, ConnectedParams(
        speed_mps=10.0, parallel_jobs=parallel_jobs, max_relays=6, survey_alt_m=25.0, **params), sectors)


def aircraft(uid, pos, pad=None, **kwargs):
    return UavView(uid, pos, 25.0, pad or pos[:2], state="HOLD", **kwargs)


def test_parallel_surveyor_is_the_aircraft_that_gets_there_first():
    job = PoiView("p", (60, 0))
    # "far" flew the last survey and has the lowest cruise level: the single-job choice.
    far = UavView("far", (-60, 0, 25), 20.0, (-60, 0), state="HOLD")
    near = UavView("near", (55, 5, 25), 40.0, (55, 5), state="HOLD")
    single = planner(parallel_jobs=1)
    single.last_surveyor = "far"
    assert single._candidate([far, near], job, None)[0].surveyor == "far"
    fleet = planner()
    fleet.last_surveyor = "far"
    assert fleet._candidate([far, near], job, None)[0].surveyor == "near"


def test_idle_aircraft_below_the_recharge_level_goes_home_at_once():
    scheduler = planner()
    low = aircraft("low", (40, 0, 25), pad=(0, -5), batt=45.0)
    full = aircraft("full", (40, 30, 25), pad=(0, 5), batt=90.0)
    first = scheduler.plan(1.0, [low, full], [])
    assert first.tasks["low"][0]["kind"] in ("move", "land")      # on its way to the charger
    assert "full" not in first.tasks                               # waits for the next job
    later = scheduler.plan(2.0 + IDLE_HOLD_S, [replace(low, pos=(0, -5, 0.0), state="LANDED"), full], [])
    assert later.tasks["full"][0]["kind"] in ("move", "land")


def test_a_low_aircraft_recalls_only_its_own_formation():
    scheduler = planner()
    jobs = [PoiView("east", (62, 0)), PoiView("west", (-62, 0))]
    east = aircraft("u1", (10, 0, 25), pad=(0, -3))
    west = aircraft("u2", (-30, 0, 25), pad=(0, 3))
    scheduler.plan(1.0, [east, west], jobs)
    assert set(scheduler.works) == {"east", "west"}
    out = scheduler.plan(2.0, [replace(east, batt=15.0), west], jobs)
    assert scheduler.recovery is None                              # no fleet-wide recall
    assert set(scheduler.works) == {"west"}
    assert any(name == "CONNECTED_RECHARGE" and row["target"] == "east" and row["uav"] == "u1"
               for name, row in out.events)
    assert out.tasks["u1"][0]["kind"] in ("move", "land")         # folding home
    assert out.owners.get("west") == "u2"


def test_a_low_aircraft_that_cannot_get_home_folds_the_whole_fleet():
    scheduler = planner()
    jobs = [PoiView("east", (62, 0)), PoiView("west", (-62, 0))]
    east = aircraft("u1", (10, 0, 25), pad=(0, -3))
    west = aircraft("u2", (-30, 0, 25), pad=(0, 3))
    scheduler.plan(1.0, [east, west], jobs)
    scheduler.plan(2.0, [replace(east, batt=15.0), west], jobs)
    assert scheduler.recovery is None and "u1" in scheduler.going_home
    # u1 has had no admissible leg home for BLOCKED_ESCALATE_S: back to the fleet-wide fold.
    scheduler.commands.pop("u1", None)
    scheduler.blocked_since["u1"] = 2.0
    out = scheduler.plan(30.0, [replace(east, batt=14.0), west], jobs)
    assert scheduler.recovery == "battery"
    assert not scheduler.works
    assert any(name == "CONNECTED_RECHARGE" and "target" not in row for name, row in out.events)


def test_a_deferred_job_is_reported_once_per_retry_window():
    scheduler = planner()
    out = Plan()
    for second in range(300):
        scheduler.now = float(second)
        scheduler._report_deferral(out, "T9", f"not enough charge to finish and fold home (uav3 at {60 - second // 10} %)")
        scheduler._report_deferral(out, "T9", "no live chain to the target")
    kinds = [row["reason"].split(" (")[0] for name, row in out.events if name == "WORK_DEFERRED"]
    windows = len(range(0, 300, int(DEFER_RETRY_S)))
    assert kinds.count("no live chain to the target") == windows
    assert kinds.count("not enough charge to finish and fold home") == windows


def test_an_idle_aircraft_sweeps_beside_two_poi_jobs():
    mast = (0, 0, 10)
    sectors = cov.configured_sectors((20, 60, -15, 15), {"coverage": True}, mast)
    scheduler = ConnectedPlanner(RelayPlanner(RadioParams()), mast,
                                 ConnectedParams(survey_alt_m=35, parallel_jobs=2), sectors)
    fleet = [UavView("north", (0, 40, 35), 35, (0, 40), state="HOLD"),
             UavView("south", (0, -40, 35), 35, (0, -40), state="HOLD"),
             UavView("spare", (10, 0, 35), 35, (10, 0), state="HOLD")]
    plan = scheduler.plan(0.0, fleet, [PoiView("N", (0, 55)), PoiView("S", (0, -55))])
    assert set(plan.owners) == {"N", "S"}
    assert any(work.sector for work in scheduler.works.values())
    assert any(name == "SECTOR_ASSIGNED" and row["uav"] == "spare" for name, row in plan.events)
