"""Organisers' update (30 Nov 2026): R_COMM as a parameter, GCS at (-615, 0), the L-shaped
geofence (forest + corridor + apron), and the light scenery for 14 cameras on one GPU."""
import math
import os
import re
import xml.etree.ElementTree as ET

import pytest

from uavx_swarm.common import load_scenario
from uavx_swarm.practice_world import lighten_scenery, simplify_tree_visuals, tune_vehicle_sensors
from uavx_swarm.radio_model import (PLANNING_LINK_FRACTION, RadioParams, load_radio_params, predict_pdr,
                                    range_for_pdr)
from uavx_swarm.relay_plan import RelayParams, RelayPlanner
from uavx_swarm.world_map import WorldMap

HERE = os.path.dirname(os.path.abspath(__file__))
GAZEBO = os.path.join(HERE, "..", "..", "uavx_gazebo")
WORLD = os.path.join(GAZEBO, "worlds", "uavx_forest.sdf")
MODEL = os.path.join(GAZEBO, "models", "uavx_quad", "model.sdf")


@pytest.fixture(scope="module")
def gc1():
    return load_scenario("gc1")


# ------------------------------------------------------------------ R_COMM
@pytest.mark.parametrize("r_comm", [60.0, 100.0, 150.0])
def test_link_budget_follows_r_comm(r_comm):
    """A healthy link keeps 85 % PDR at R_COMM and nothing beyond it, whatever R_COMM is."""
    p = RadioParams(max_range_m=r_comm)
    a = (0.0, 0.0, 60.0)
    assert predict_pdr(p, a, (r_comm - 0.5, 0.0, 60.0)) == pytest.approx(0.85, abs=0.02)
    assert predict_pdr(p, a, (r_comm + 0.5, 0.0, 60.0)) == 0.0
    assert range_for_pdr(p, 0.85) == pytest.approx(r_comm, rel=0.01)
    assert p.planning_link_m == pytest.approx(PLANNING_LINK_FRACTION * r_comm)


def test_r_comm_environment_override(gc1, monkeypatch):
    assert load_radio_params(gc1).max_range_m == 100.0
    monkeypatch.setenv("R_COMM", "60")
    assert load_radio_params(gc1).max_range_m == 60.0
    monkeypatch.setenv("R_COMM", "1")
    with pytest.raises(ValueError):
        load_radio_params(gc1)


@pytest.mark.parametrize("r_comm,target,live,relays", [
    (60.0, (-450.0, 100.0), True, None),      # a near PoI is still reachable at 60 m
    (60.0, (485.0, 485.0), False, None),      # T10 needs more than the 13 spare aircraft at 60 m
    (100.0, (485.0, 485.0), True, 13),        # the GC1 design point
    (150.0, (485.0, 485.0), True, None),
])
def test_relay_chain_scales_with_r_comm(gc1, r_comm, target, live, relays):
    """A live chain's every hop fits inside the planning link at that R_COMM (first hop
    included, with its climb from the GCS antenna); an unreachable PoI is refused."""
    world = WorldMap.for_scenario(gc1)
    planner = RelayPlanner(RadioParams(max_range_m=r_comm), RelayParams(**gc1["relay"]), world)
    gcs = tuple(gc1["gcs"]["position_m"])
    planner.set_gcs(gcs)
    goal = (*target, gc1["gcs_logic"]["survey_alt_m"])
    chain = planner.decide("T", gcs, goal, 13)
    assert (chain.mode == "LIVE") is live
    if live:
        hops = [gcs, *chain.points, goal]
        assert all(math.dist(a, b) <= PLANNING_LINK_FRACTION * r_comm + 1e-6 for a, b in zip(hops, hops[1:]))
    if relays is not None:
        assert chain.relays == relays
    if r_comm == 150.0:
        assert chain.relays < 13


# ------------------------------------------------------------------ GCS and geofence
def test_gcs_and_l_shaped_fence(gc1):
    m = WorldMap.for_scenario(gc1)
    assert tuple(gc1["gcs"]["position_m"][:2]) == (-615.0, 0.0)
    assert m.fence_boxes == [(-600.0, 500.0, -500.0, 500.0), (-630.0, -600.0, -21.0, 21.0)]
    assert m.geofence == (-630.0, 500.0, -500.0, 500.0)
    for u in gc1["uavs"]:
        assert m.inside_fence(*u["pad_m"][:2], 0.0)
    assert m.inside_fence(-550.0, 400.0, 50.0)            # corridor, full width
    assert not m.inside_fence(-610.0, 30.0, 30.0)          # beside the apron: outside
    assert not m.inside_fence(-631.0, 0.0, 10.0)           # behind the apron
    assert not m.inside_fence(0.0, 0.0, 101.0)             # ceiling
    # the concave corner at (-600, 21) counts against a margin
    assert m.inside_fence(-600.0, 19.0, 0.0) and not m.inside_fence(-600.0, 20.5, 0.0, margin=1.0)


def test_paths_leave_and_enter_the_apron_through_its_front(gc1):
    m = WorldMap.for_scenario(gc1)
    for start, goal in [((-612.0, 15.0), (-560.0, 300.0)), ((-550.0, 200.0), (-612.0, 15.0)),
                        ((-618.0, -9.0), (-560.0, -480.0))]:
        path = m.plan(start, goal, 60.0, 8.0)
        pts = [start, *path]
        assert pts[-1] == goal
        assert all(m.segment_in_fence(a, b, 1.0) for a, b in zip(pts, pts[1:])), path


def test_apron_operations_rule_only_on_a_tight_pad_grid(gc1):
    m = WorldMap.for_scenario(gc1)
    assert m.apron_ops                                     # 6 m pads
    assert m.in_apron_ops(-612.0, 3.0, 10.0) and not m.in_apron_ops(-612.0, 3.0, 50.0)
    assert not m.in_apron_ops(-560.0, 0.0, 10.0)
    level5 = WorldMap.for_scenario(load_scenario("level5"))
    assert not level5.apron_ops                            # 29 m pads: full separation everywhere


# ------------------------------------------------------------------ light scenery
def test_forest_thinning_is_even_and_deterministic(gc1):
    a, b = WorldMap.for_scenario(gc1), WorldMap.for_scenario(gc1)
    assert a.canopy.count == gc1["scenery"]["max_trees"] == 300
    assert a.canopy.trees == b.canopy.trees
    full = WorldMap.load("forest_rescue")
    assert set(a.canopy.trees) <= set(full.canopy.trees)
    # every 100 m x 100 m block of the forest keeps some trees
    blocks = {(int((x + 500) // 100), int((y + 500) // 100)) for x, y, _ in a.canopy.trees}
    assert len(blocks) >= 90


def test_light_world_matches_the_planner_forest(gc1, tmp_path):
    m = WorldMap.for_scenario(gc1)
    out = m.write_world(WORLD, str(tmp_path / "uavx_forest.sdf"))
    stats = lighten_scenery(out, keep_trees=m.canopy.trees)
    assert stats["trees"] == 300 and stats["grass_visuals"] == 1 and stats["post_visuals"] == 1
    simplify_tree_visuals(out)
    link = ET.parse(out).getroot().find("world/model[@name='forest_scenery']/link")
    visuals = link.findall("visual")
    assert len(visuals) <= 6                               # grass, posts, trunks, oak, pine
    grass = link.find("visual[@name='grass_field']")
    assert grass.findtext("geometry/box/size").split()[:2] == ["1000.000", "1000.000"]
    trees = sorted((round(float(c.findtext("pose").split()[0]), 2), round(float(c.findtext("pose").split()[1]), 2))
                   for c in link.findall("collision") if c.get("name", "").startswith(("Oak_", "Pine_")))
    assert trees == sorted((x, y) for x, y, _ in m.canopy.trees)
    assert len([c for c in link.findall("collision") if c.get("name", "").startswith("boundary_")]) == 101


def test_vehicle_sensors_follow_the_scenario(gc1):
    with open(MODEL, encoding="utf-8") as fh:
        sdf = tune_vehicle_sensors(fh.read(), gc1["sensors"])
    camera = re.search(r'<sensor name="survey_camera".*?</sensor>', sdf, flags=re.S).group(0)
    assert "<update_rate>4</update_rate>" in camera and "<far>150</far>" in camera
    assert 'name="rangefinder"' not in sdf
