"""The 45-minute GC1 mission: PoIs until 38 min, every landing charges, idle aircraft charge
instead of hovering, the fleet gathers for a chain that needs most of it, and the outer
relay stations go to the aircraft with the most charge."""
import math

from uavx_swarm.common import load_scenario
from uavx_swarm.mission_plan import ConnectedParams, ConnectedPlanner, PoiView, UavView
from uavx_swarm.radio_model import RadioParams
from uavx_swarm.relay_plan import Chain, RelayParams, RelayPlanner


def planner(**params):
    gcs = (0, 0, 10)
    relay = RelayPlanner(RadioParams(max_range_m=100.0), RelayParams(relay_alt_m=25.0))
    relay.set_gcs(gcs)
    return ConnectedPlanner(relay, gcs, ConnectedParams(
        speed_mps=10.0, parallel_jobs=2, max_relays=6, survey_alt_m=25.0, **params))


def test_gc1_runs_45_minutes_with_the_last_poi_at_30_minutes():
    sc = load_scenario("gc1")
    assert sc["duration_s"] == 2700.0 or sc["duration_s"] == 2700
    assert sc["gcs_logic"]["poi_window_s"] == 1800.0
    assert sc["targets"]["appear_window_s"][1] == 1800.0
    assert sc["targets"]["last_at_s"] == 1800.0
    assert sc["gcs_logic"]["mission_time_s"] < sc["duration_s"]          # time left to land
    rc = sc["companion"]["recharge"]
    assert rc["park_below_pct"] >= 100.0 and rc["pad_s"] == 30.0 and not rc.get("proportional") and rc["max_cycles"] >= 6


def test_a_ready_aircraft_below_the_top_up_level_charges_first():
    scheduler = planner(topup_below_pct=95.0, recharge_max_cycles=8)
    half = UavView("u1", (0, 0, 0.0), 25.0, (0, 0), batt=70.0, state="READY")
    out = scheduler.plan(1.0, [half], [])
    assert out.tasks["u1"][0]["kind"] == "recharge"
    full = UavView("u2", (6, 0, 0.0), 25.0, (6, 0), batt=97.0, state="READY")
    assert "u2" not in scheduler.plan(2.0, [full], []).tasks


def test_an_idle_aircraft_goes_home_to_charge_instead_of_hovering():
    scheduler = planner(idle_hold_s=10.0)
    idle = UavView("u1", (40, 0, 25), 25.0, (0, -5), batt=80.0, state="HOLD")
    assert "u1" not in scheduler.plan(1.0, [idle], []).tasks         # a moment for a new job
    assert scheduler.plan(12.0, [idle], []).tasks["u1"][0]["kind"] in ("move", "land")


def test_the_outer_station_goes_to_the_aircraft_with_the_most_charge():
    scheduler = planner()
    chain = Chain("far", (250, 0, 25), [(80, 0, 25), (160, 0, 25)], "LIVE", 2, 4)
    low = UavView("low", (40, 0, 25), 25.0, (0, 0), batt=55.0, state="HOLD")
    high = UavView("high", (40, 2, 25), 25.0, (0, 2), batt=100.0, state="HOLD")
    goals = scheduler._assign_anchors(chain, {"low": low, "high": high})
    assert goals["high"] == (160, 0, 25) and goals["low"] == (80, 0, 25)


def test_a_long_waiting_job_that_needs_most_of_the_fleet_gathers_it():
    scheduler = planner(gather_after_s=300.0, mission_time_s=3000.0)
    fleet = [UavView(f"u{i}", (6 * i, 0, 0.0), 25.0, (6 * i, 0), state="READY") for i in range(4)]
    far = PoiView("far", (300, 0), priority=1)      # needs 3 relays + a surveyor: the whole fleet
    near = PoiView("near", (40, 0), priority=1)
    early = scheduler.plan(10.0, fleet, [far, near])
    assert "near" in early.owners and "far" not in early.owners
    assert not any(name == "FLEET_GATHER" for name, _ in early.events)
    scheduler = planner(gather_after_s=300.0, mission_time_s=3000.0)
    late = scheduler.plan(400.0, fleet, [far, PoiView("near", (40, 0), priority=1, known_t=390.0)])
    assert any(name == "FLEET_GATHER" and row["target"] == "far" for name, row in late.events)
    assert "near" not in late.owners                 # nothing else starts while the fleet gathers
    assert late.owners.get("far")                    # four charged aircraft on the pads: it flies


def test_an_emergency_is_not_held_behind_a_fleet_gather():
    scheduler = planner(gather_after_s=300.0, mission_time_s=3000.0)
    fleet = [UavView(f"u{i}", (6 * i, 0, 0.0), 25.0, (6 * i, 0), state="READY") for i in range(4)]
    far = PoiView("far", (300, 0), priority=1)
    emergency = PoiView("E1", (40, 0), priority=5, known_t=390.0)
    late = scheduler.plan(400.0, fleet, [far, emergency])
    assert any(name == "FLEET_GATHER" for name, _ in late.events)
    assert late.owners.get("E1")                     # the emergency flies first
