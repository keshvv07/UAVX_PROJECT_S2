from uavx_swarm.forest_metrics import forest_scores, relay_history


def test_priority_score_requires_gcs_evidence_and_discloses_inaccessible_sites():
    done = dict(coverable=True, detector="gcs", completed_at_gcs=True, report_at_gcs_t=0.0, priority=3)
    sites = {"A": done, "B": dict(done, detector="uav1", priority=1),
             "C": dict(done, coverable=False, completed_at_gcs=False, priority=9)}
    score = forest_scores(sites, "gcs")
    assert score["mission_completion_rate"] == 1 / 3
    assert score["whole_field_completion_rate"] == 1 / 3
    assert score["priority_weighted_score"] == 3 / 13
    assert score["outside_relay_coverage"] == ["C"]
    sites["B"] = dict(done, report_at_gcs_t=None)
    assert forest_scores(sites, "gcs")["reachable_pois_completed"] == 1


def test_relay_handoff_counts_only_arrivals_at_the_assigned_station():
    start = dict(src="gcs", type="RELAY_ASSIGNED", t=4, station=1, point=(40, 0, 60), uav="u1")
    change = dict(start, type="RELAY_REALLOCATED", t=10, uav="u2", previous_uav="u1")
    late = dict(src="u1", type="RELAY_ON_STATION", t=12, point=start["point"])
    reached = dict(late, src="u2", t=15)
    result = relay_history([start, change, late, reached], "gcs")
    assert result["deployment_success_fraction"] == 0.5
    assert result["allocation_history"][1]["on_station_s"] == 5


def test_parallel_jobs_publish_each_relay_once_until_the_last_job_releases_it():
    from types import SimpleNamespace
    from unittest.mock import Mock

    import pytest

    pytest.importorskip("rclpy")
    pytest.importorskip("uavx_interfaces.msg")
    from uavx_swarm.nodes.gcs import Gcs

    point = (40, 0, 60)
    jobs = {poi: SimpleNamespace(job=SimpleNamespace(id=poi), surveyor=surveyor,
                                 goals={"relay": point, surveyor: (70, 0, 35)})
            for poi, surveyor in (("A", "uav1"), ("B", "uav2"))}
    gcs = SimpleNamespace(cfg={"parallel_jobs": 2}, cplan=SimpleNamespace(works=jobs),
                          uavs={"relay": {"sysid": 3}}, relay_slots={}, events=Mock())
    gcs._planned_work = Gcs._planned_work.__get__(gcs)
    publish = Gcs._publish_relay_changes.__get__(gcs)
    publish()
    del jobs["A"]
    publish()
    gcs.events.emit.assert_called_once_with("RELAY_ASSIGNED", station=3, previous_uav=None,
                                            previous_point=None, uav="relay", point=point, target="A")
    del jobs["B"]
    publish()
    gcs.events.emit.assert_called_with("RELAY_RELEASED", station=3, previous_uav="relay",
                                      previous_point=point, uav=None, point=None, target=None)


def test_final_announcement_precedes_recall_and_four_minutes_remain_for_landing():
    import pytest
    from types import SimpleNamespace
    from unittest.mock import Mock
    pytest.importorskip("rclpy")
    pytest.importorskip("uavx_interfaces.msg")
    from uavx_swarm.common import load_scenario
    from uavx_swarm.nodes.gcs import Gcs

    sc = load_scenario("level5")
    node = SimpleNamespace(sc=sc, cfg=sc["gcs_logic"], recall_reason=None,
                           _mission_t=lambda: 2280, sectors=[], covered_sectors=set(),
                           pois={"earlier": {"status": "DONE"}}, events=Mock())
    Gcs._maybe_recall(node)
    assert node.recall_reason is None
    node.pois["FINAL"] = {"status": "PENDING"}
    Gcs._maybe_recall(node)
    assert node.recall_reason is None
    node._mission_t = lambda: 2460
    Gcs._maybe_recall(node)
    assert node.recall_reason == "mission time"


def test_console_does_not_publish_a_hidden_site_in_the_map_or_event_feed():
    import json
    import threading
    import pytest
    from types import SimpleNamespace
    pytest.importorskip("rclpy")
    from uavx_swarm.nodes.control_panel import ControlPanel
    panel = SimpleNamespace(sc={"mission": {"detection_at_gcs": True}}, _lock=threading.Lock(),
                            log=[], pois={}, relay_slots={}, relay_changes=[])
    def event(**fields):
        ControlPanel._on_event(panel, SimpleNamespace(data=json.dumps(fields)))
    event(type="POI_APPEARED", poi_id="far", coverable=False)
    assert not panel.log and not panel.pois
    event(type="POI_VISIBILITY", poi_id="near", pos=[10, 20], priority=3, visible=True)
    assert set(panel.pois) == {"near"}
    event(type="POI_VISIBILITY", poi_id="near", visible=False)
    assert not panel.pois

def test_scheduled_forest_sites_have_nominal_coverage(tmp_path):
    import random
    from types import SimpleNamespace
    from unittest.mock import Mock

    import pytest
    pytest.importorskip("rclpy")
    from uavx_swarm.common import load_scenario
    from uavx_swarm.nodes.scenario_manager import ScenarioManager
    from uavx_swarm.radio_model import load_radio_params
    from uavx_swarm.relay_plan import RelayPlanner, RelayParams
    from uavx_swarm.world_map import WorldMap

    for seed in (1, 7, 42):
        sc = load_scenario("level5")
        world = WorldMap.for_scenario(sc)
        relay = RelayPlanner(load_radio_params(sc), RelayParams(**sc["relay"]), world)
        mast = tuple(sc["gcs"]["position_m"])
        relay.set_gcs(mast)
        node = SimpleNamespace(sc=sc, map=world, relay=relay, mast=mast, seed=seed,
                               rng=random.Random(seed), run_dir=tmp_path, get_logger=Mock())
        node._coverable = ScenarioManager._coverable.__get__(node)
        node._site_in_coverage = ScenarioManager._site_in_coverage.__get__(node)
        ScenarioManager._draw_targets(node)
        assert len(sc["pois"]) == len({p["id"] for p in sc["pois"]}) == 10
        assert all(node._site_in_coverage(p) for p in sc["pois"])
        assert sc["pois"][-1]["appear_s"] == 2280

def test_level5_rejects_a_direct_camera_frame_before_detection():
    from types import SimpleNamespace
    from unittest.mock import Mock
    import pytest
    pytest.importorskip("rclpy")
    from uavx_swarm.nodes.gcs import Gcs

    node = SimpleNamespace(sc={"pass": {"all_reports_relayed": True}}, events=Mock())
    Gcs._inspect_image(node, {"id": "uav2"}, SimpleNamespace(hops=0), {"poi_id": "T1"}, 12)
    node.events.emit.assert_called_once_with("UNRELAYED_IMAGE_REJECTED", poi_id="T1", uav="uav2")
