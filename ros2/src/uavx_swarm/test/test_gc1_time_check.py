"""GC1 time check and emergency PoIs: 30 s pad charge, a PoI that cannot finish and land
before the end is marked out of time instead of being flown, and emergency PoIs are
configured for the console."""
from uavx_swarm.common import load_scenario
from uavx_swarm.mission_plan import ConnectedParams, ConnectedPlanner, PoiView
from uavx_swarm.radio_model import RadioParams
from uavx_swarm.relay_plan import RelayParams, RelayPlanner


def planner(**params):
    gcs = (0, 0, 10)
    relay = RelayPlanner(RadioParams(max_range_m=100.0), RelayParams(relay_alt_m=25.0))
    relay.set_gcs(gcs)
    return ConnectedPlanner(relay, gcs, ConnectedParams(
        speed_mps=10.0, parallel_jobs=2, max_relays=6, survey_alt_m=25.0,
        mission_time_s=2600.0, end_s=2680.0, **params))


def test_gc1_charges_for_30_seconds_and_checks_time():
    sc = load_scenario("gc1")
    assert sc["companion"]["recharge"]["pad_s"] == 30.0
    assert sc["gcs_logic"]["time_check"] is True
    assert sc["pass"]["pois_out_of_time"] in ("declared", "allowed")
    em = sc["emergency"]
    assert em["priority"] == 5 and em["max_per_request"] >= 10


def test_a_near_poi_fits_early_and_late():
    p = planner()
    near = PoiView("near", (60, 0), priority=5)
    early = p.time_check(near, 100.0)
    assert early["fits"] and early["start_by_s"] > 2000
    assert p.time_check(near, 2500.0)["fits"]               # 100 s of work, 180 s left


def test_a_far_poi_late_in_the_mission_is_out_of_time():
    p = planner()
    far = PoiView("far", (500, 0), priority=5)
    assert p.time_check(far, 300.0)["fits"]
    late = p.time_check(far, 2600.0 - 30.0)
    assert not late["fits"] and "direct flight" in late["reason"]
    assert late["min_s"] > late["left_s"]


def test_nothing_fits_once_work_time_is_over():
    p = planner()
    assert not p.time_check(PoiView("x", (20, 0)), 2600.0)["fits"]


def test_a_time_deferral_counts_only_if_a_fresh_start_is_too_late_too():
    p = planner()
    job = PoiView("mid", (300, 0), priority=3)
    p.deferred_jobs["mid"] = {"t": 0.0, "reason": "insufficient mission time to finish and land", "fleet": frozenset()}
    needed = p.time_check(job, 0.0)["needed_s"]
    assert p.time_check(job, 100.0)["fits"]                   # plenty of time from the pads
    assert not p.time_check(job, 2680.0 - needed + 5.0)["fits"]


def test_the_emergency_poi_jumps_the_queue():
    p = planner()
    jobs = [PoiView("T3", (100, 0), priority=3), PoiView("E1", (120, 0), priority=5, known_t=50.0)]
    ranked = sorted(jobs, key=lambda j: p._concurrent_rank(j, 60.0))
    assert ranked[0].id == "E1"


def test_no_take_off_under_an_aircraft_flying_itself_home():
    from uavx_swarm.mission_plan import UavView
    p = planner()
    inbound = UavView("u3", (6, -3, 45.0), 25.0, (6, -3), batt=20.0, state="RETURN")
    far = UavView("u9", (400, 0, 60.0), 25.0, (6, 3), batt=20.0, state="RETURN")
    assert p._inbound_over_apron({"u3": inbound})
    assert not p._inbound_over_apron({"u9": far})
    assert not p._inbound_over_apron({})
