"""Rendering and ground-contact geometry for the Level 5 real-time practice run."""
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


def round_landing_feet(source_dir, run_dir):
    """Preserve the Iris leg envelope and friction, using a rounded tip for ground contact."""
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
