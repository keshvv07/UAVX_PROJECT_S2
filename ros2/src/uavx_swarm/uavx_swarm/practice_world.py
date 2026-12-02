"""Rendering and ground-contact geometry for the real-time practice runs (Level 5, GC1).

simplify_tree_visuals  every tree as three merged low-poly meshes instead of 1452 DAE meshes
lighten_scenery        a thinned forest, one grass tile, the boundary posts as one mesh
tune_vehicle_sensors   camera rate / far clip and the rangefinder for every aircraft
practice_landing_feet  Level 5 rounded tips or wider flat GC1 tips at the 4 ms practice step
tune_ground_friction   grip for the GC1 practice tips on the world's single ground plane
"""
import copy
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET


def _add_rings(lines, x, y, levels):
    """Append a closed eight-sided mesh. OBJ negative indices refer to these rings."""
    sides = 8
    for radius, z in levels:
        for i in range(sides):
            angle = math.tau * i / sides
            vx, vy = x + radius * math.cos(angle), y + radius * math.sin(angle)
            lines.append(f"v {vx:.4f} {vy:.4f} {z:.4f}")

    first = -sides * len(levels)
    for ring in range(len(levels) - 1):
        for i in range(sides):
            a = first + sides * ring + i
            b = first + sides * ring + (i + 1) % sides
            lines.append(f"f {a} {b} {b + sides} {a + sides}")
    lines.append("f " + " ".join(map(str, range(-sides, 0))))
    lines.append("f " + " ".join(str(first + i) for i in reversed(range(sides))))


def simplify_tree_visuals(world_path):
    path = Path(world_path)
    doc = ET.parse(path)
    link = doc.find("./world/model[@name='forest_scenery']/link")
    if link is None:
        raise ValueError("Real-time practice needs the Level 5 forest scenery")

    meshes = {kind: [] for kind in ("trunks", "oak", "pine")}
    prefixes = ("Oak_Tree_", "Pine_Tree_")
    for collision in link.findall("collision"):
        name = collision.get("name", "")
        if not name.startswith(prefixes):
            continue
        x, y = map(float, collision.findtext("pose").split()[:2])
        cylinder = collision.find("geometry/cylinder")
        radius = float(cylinder.findtext("radius"))
        height = float(cylinder.findtext("length"))
        oak = name.startswith("Oak_")
        trunk = 0.45 if oak else 0.30
        _add_rings(meshes["trunks"], x, y, [(trunk, 0), (trunk, 0.55 * height)])
        if oak:
            crown = [(0.48 * radius, 0.36 * height), (radius, 0.65 * height), (0.54 * radius, height)]
        else:
            crown = [(radius, 0.30 * height), (0.03 * radius, height)]
        _add_rings(meshes["oak" if oak else "pine"], x, y, crown)

    for visual in link.findall("visual"):
        if visual.get("name", "").startswith(prefixes):
            link.remove(visual)
    colors = {"trunks": "0.26 0.17 0.10 1", "oak": "0.17 0.36 0.15 1", "pine": "0.13 0.30 0.18 1"}
    for kind, lines in meshes.items():
        if not lines:
            continue
        mesh_path = path.with_name(f"practice_{kind}.obj")
        mesh_path.write_text("\n".join(lines) + "\n", encoding="ascii")
        visual = ET.SubElement(link, "visual", name=f"practice_{kind}")
        ET.SubElement(visual, "cast_shadows").text = "false"
        geom = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
        ET.SubElement(geom, "uri").text = str(mesh_path.resolve())
        material = ET.SubElement(visual, "material")
        for channel in ("ambient", "diffuse"):
            ET.SubElement(material, channel).text = colors[kind]
    doc.write(path, encoding="utf-8", xml_declaration=True)


def _tree_base(name: str) -> str:
    """'Oak_Tree_12_branch' / 'Oak_Tree_12_collision' -> 'Oak_Tree_12'."""
    return name.rsplit("_", 1)[0]


def lighten_scenery(world_path, keep_trees=None, single_grass_tile=True, merge_posts=True) -> dict:
    """Cut the forest scenery down to what 14 cameras on one GPU can render every frame.

    * keep_trees: (x, y) of the trees to keep - the set WorldMap.for_scenario thinned the
      canopy to - so Gazebo, the planner, the radio model and the referee share one forest
    * single_grass_tile: the 1156 30 m grass tiles become ONE textured tile over the same area
    * merge_posts: the 101 boundary posts become one mesh (their collisions stay)
    Returns counts of what is left, for the launch log.
    """
    path = Path(world_path)
    doc = ET.parse(path)
    link = doc.find("./world/model[@name='forest_scenery']/link")
    if link is None:
        raise ValueError("Light scenery needs the forest scenery (forest_scenery model)")
    prefixes = ("Oak_Tree_", "Pine_Tree_")
    stats = {}

    if keep_trees is not None:
        keep = {(round(float(x), 2), round(float(y), 2)) for x, y, *_ in keep_trees}
        drop = set()
        for collision in list(link.findall("collision")):
            name = collision.get("name", "")
            if not name.startswith(prefixes):
                continue
            x, y = map(float, collision.findtext("pose").split()[:2])
            if (round(x, 2), round(y, 2)) not in keep:
                drop.add(_tree_base(name))
                link.remove(collision)
        for visual in list(link.findall("visual")):
            if visual.get("name", "").startswith(prefixes) and _tree_base(visual.get("name")) in drop:
                link.remove(visual)
        stats["trees"] = sum(1 for c in link.findall("collision") if c.get("name", "").startswith(prefixes))

    if single_grass_tile:
        tiles = [v for v in link.findall("visual") if v.get("name", "").startswith("grass_")]
        if tiles:
            bounds = []
            for tile in tiles:
                x, y, z = map(float, tile.findtext("pose").split()[:3])
                w, h, d = map(float, tile.findtext("geometry/box/size").split()[:3])
                bounds.append((x - w / 2, x + w / 2, y - h / 2, y + h / 2, z, d))
            x0, x1 = min(b[0] for b in bounds), max(b[1] for b in bounds)
            y0, y1 = min(b[2] for b in bounds), max(b[3] for b in bounds)
            z, depth = bounds[0][4], bounds[0][5]
            material = copy.deepcopy(tiles[0].find("material"))
            for tile in tiles:
                link.remove(tile)
            field = ET.Element("visual", name="grass_field")
            ET.SubElement(field, "pose").text = f"{(x0 + x1) / 2:.3f} {(y0 + y1) / 2:.3f} {z} 0 0 0"
            ET.SubElement(field, "cast_shadows").text = "false"
            box = ET.SubElement(ET.SubElement(field, "geometry"), "box")
            ET.SubElement(box, "size").text = f"{x1 - x0:.3f} {y1 - y0:.3f} {depth}"
            if material is not None:
                field.append(material)
            link.insert(0, field)
        stats["grass_visuals"] = sum(1 for v in link.findall("visual") if v.get("name", "").startswith("grass_"))

    if merge_posts:
        posts = [v for v in link.findall("visual") if v.get("name", "").startswith("boundary_")]
        if posts:
            lines = []
            for post in posts:
                x, y, z = map(float, post.findtext("pose").split()[:3])
                cyl = post.find("geometry/cylinder")
                if cyl is None:
                    continue
                r, length = float(cyl.findtext("radius")), float(cyl.findtext("length"))
                _add_rings(lines, x, y, [(r, z - length / 2), (r, z + length / 2)])
                link.remove(post)
            mesh_path = path.with_name("scenery_posts.obj")
            mesh_path.write_text("\n".join(lines) + "\n", encoding="ascii")
            visual = ET.SubElement(link, "visual", name="boundary_posts")
            ET.SubElement(visual, "cast_shadows").text = "false"
            geom = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
            ET.SubElement(geom, "uri").text = str(mesh_path.resolve())
            material = ET.SubElement(visual, "material")
            for channel in ("ambient", "diffuse"):
                ET.SubElement(material, channel).text = "0.78 0.74 0.62 1"
        stats["post_visuals"] = sum(1 for v in link.findall("visual") if v.get("name", "").startswith("boundary_"))

    stats["visuals"] = len(link.findall("visual"))
    stats["collisions"] = len(link.findall("collision"))
    doc.write(path, encoding="utf-8", xml_declaration=True)
    return stats


def tune_vehicle_sensors(sdf: str, sensors: dict | None) -> str:
    """Scenario-wide sensor settings for every aircraft: camera rate and far clip, and the
    downward rangefinder (a gpu_lidar - one more render pass per aircraft) on or off."""
    import re
    sensors = sensors or {}
    camera = re.search(r'<sensor name="survey_camera".*?</sensor>', sdf, flags=re.S)
    if camera:
        block = camera.group(0)
        if sensors.get("camera_rate_hz"):
            block = re.sub(r"<update_rate>[^<]*</update_rate>",
                           f"<update_rate>{float(sensors['camera_rate_hz']):g}</update_rate>", block, count=1)
        if sensors.get("camera_far_m"):
            block = re.sub(r"<far>[^<]*</far>", f"<far>{float(sensors['camera_far_m']):g}</far>", block, count=1)
        sdf = sdf[:camera.start()] + block + sdf[camera.end():]
    if sensors.get("rangefinder") is False:
        sdf = re.sub(r'<sensor name="rangefinder".*?</sensor>', "", sdf, flags=re.S)
    return sdf


PRACTICE_PAD_FRICTION = 2.0
PRACTICE_PAD_WIDTH_M = 0.035


def _set_grip(collision):
    friction = collision.find("surface/friction/ode")
    for axis in ("mu", "mu2"):
        friction.find(axis).text = str(PRACTICE_PAD_FRICTION)


def tune_ground_friction(world_path):
    """Increase grip without introducing a second collision surface at the apron."""
    doc = ET.parse(world_path)
    ground = doc.find("./world/model[@name='ground_plane']/link/collision")
    _set_grip(ground)
    doc.write(world_path, encoding="utf-8", xml_declaration=True)


def practice_landing_feet(source_dir, run_dir, *, flat_contact=False):
    """Preserve touchdown height, with flat high-grip feet on the tight GC1 apron."""
    source = Path(source_dir)
    out = Path(run_dir) / "models" / "iris_practice"
    out.mkdir(exist_ok=True)
    doc = ET.parse(source / "model.sdf")
    link = doc.find(".//link[@name='base_link']")
    legs = [c for c in link.findall("collision") if c.get("name", "").endswith("_leg_collision")]
    if len(legs) != 4:
        raise ValueError("Expected four cylindrical Iris landing legs")
    for leg in legs:
        pose = list(map(float, leg.findtext("pose").split()))
        cylinder = leg.find("geometry/cylinder")
        radius = float(cylinder.findtext("radius"))
        length = float(cylinder.findtext("length"))
        foot = copy.deepcopy(leg)
        foot.set("name", leg.get("name") + "_tip")
        geo = foot.find("geometry")
        geo.clear()
        if flat_contact:
            # Several stable contact points resist rocking on closely spaced GC1 pads.
            # Keep the sole below the cylinder and at the original leg's bottom.
            size = ET.SubElement(ET.SubElement(geo, "box"), "size")
            size.text = f"{PRACTICE_PAD_WIDTH_M} {PRACTICE_PAD_WIDTH_M} {2 * radius}"
            _set_grip(foot)
        else:
            ET.SubElement(ET.SubElement(geo, "sphere"), "radius").text = str(radius)
        bottom = pose[2] - length / 2
        foot.find("pose").text = " ".join(map(str, [*pose[:2], bottom + radius, *pose[3:]]))
        pose[2] += radius / 2
        leg.find("pose").text = " ".join(map(str, pose))
        cylinder.find("length").text = str(length - radius)
        link.append(foot)
    shutil.copyfile(source / "model.config", out / "model.config")
    doc.write(out / "model.sdf", encoding="utf-8", xml_declaration=True)
    return str(out)
