"""The GC1 practice contact patch must preserve the airframe and ground envelopes."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from uavx_swarm.practice_world import practice_landing_feet, tune_ground_friction


@pytest.mark.parametrize("flat_contact", [False, True])
def test_practice_foot_uses_same_touchdown_height_and_legacy_profile(tmp_path, flat_contact):
    source = tmp_path / "iris"
    source.mkdir()
    (source / "model.config").write_text("<model/>", encoding="utf-8")
    root = ET.Element("sdf", version="1.9")
    link = ET.SubElement(ET.SubElement(root, "model", name="iris"), "link", name="base_link")
    pads = [(0.123, 0.22), (0.123, -0.22), (-0.14, 0.21), (-0.14, -0.21)]
    for index, (x, y) in enumerate(pads):
        leg = ET.SubElement(link, "collision", name=f"{index}_leg_collision")
        leg.extend(ET.fromstring(f"""
          <leg>
            <pose>{x} {y} -0.11 0 0 0</pose>
            <geometry><cylinder><radius>0.005</radius><length>0.170</length></cylinder></geometry>
            <surface><friction><ode><mu>100000.0</mu><mu2>100000.0</mu2></ode></friction></surface>
          </leg>"""))
    ET.ElementTree(root).write(source / "model.sdf", encoding="utf-8")
    (tmp_path / "models").mkdir()

    model_dir = Path(practice_landing_feet(source, tmp_path, flat_contact=flat_contact))
    generated = ET.parse(model_dir / "model.sdf").find("./model/link")
    assert len(generated.findall("collision")) == 8
    for index, (x, y) in enumerate(pads):
        foot = generated.find(f"collision[@name='{index}_leg_collision_tip']")
        px, py, pz, *_ = map(float, foot.findtext("pose").split())
        assert (px, py) == (x, y)
        if flat_contact:
            width, depth, height = map(float, foot.findtext("geometry/box/size").split())
            assert width == depth == 0.035
            half_height = height / 2
            friction = 2
        else:
            half_height = float(foot.findtext("geometry/sphere/radius"))
            friction = 100000
        assert pz - half_height == pytest.approx(-0.195)
        for axis in ("mu", "mu2"):
            assert float(foot.findtext(f"surface/friction/ode/{axis}")) == friction


def test_gc1_practice_ground_grip_preserves_single_collision_plane(tmp_path):
    source = Path(__file__).resolve().parents[2] / "uavx_gazebo" / "worlds" / "uavx_forest.sdf"
    world = tmp_path / source.name
    world.write_bytes(source.read_bytes())
    original = ET.parse(world)
    tune_ground_friction(world)
    tuned = ET.parse(world)

    assert len(original.findall(".//collision")) == len(tuned.findall(".//collision"))
    assert len(tuned.findall(".//collision/geometry/plane")) == 1
    ground = tuned.find("./world/model[@name='ground_plane']/link/collision")
    assert ground.findtext("geometry/plane/normal") == "0 0 1"
    for axis in ("mu", "mu2"):
        assert float(ground.findtext(f"surface/friction/ode/{axis}")) == 2.0
