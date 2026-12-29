#!/usr/bin/env python3
"""Build the I36 kinematic/clearance prototype; not a fabrication release."""
from pathlib import Path
import xml.etree.ElementTree as ET

import manifold3d as md
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
MESHES = ROOT / "meshes"
BASELINE = ROOT / "baseline.xml"
OUTPUT = ROOT / "thubo_i36_ypy.xml"
SCALE = ".001 .001 .001"
HIP_SPACING_MM = 90
Z = np.array([0., 0., 1.])
X = np.array([1., 0., 0.])
ROT_YAW_SERVO = (0.707106781, 0., -0.707106781, 0.)


def fmt(values):
    return " ".join(f"{x:.9g}" for x in values)


def load(name):
    mesh = trimesh.load_mesh(MESHES / (name + ".stl"))
    solid = md.Manifold(md.Mesh(np.ascontiguousarray(mesh.vertices, dtype=np.float32),
                                np.ascontiguousarray(mesh.faces, dtype=np.uint32)))
    if solid.status() != md.Error.NoError or solid.is_empty():
        raise ValueError(f"Invalid source solid {name}: {solid.status()}")
    return solid


def translate_box(center, size):
    return md.Manifold.cube(size, center=True).translate(center)


def stitched_web(end_a, end_b, size_a, size_b):
    return md.Manifold.batch_hull([translate_box(end_a, size_a), translate_box(end_b, size_b)])


def export(solid, name):
    if solid.status() != md.Error.NoError or solid.volume() <= 0:
        raise ValueError(f"Invalid generated solid {name}: {solid.status()}")
    mesh = solid.to_mesh()
    out = trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts, process=False)
    if not out.is_watertight:
        raise ValueError(f"Generated mesh not watertight: {name}")
    components = len(solid.decompose())
    if components != 1:
        raise ValueError(f"Expected one connected solid: {name} has {components} components")
    out.export(MESHES / (name + ".stl"))


def build_frames(letter, side):
    first = load(f"{letter}1_frame")
    second = load(f"{letter}2_frame")
    # Preserve the first horn mount (Z) while swinging the downstream housing from X to Y.
    first_link = first.rotate((0, 0, side * 90)).trim_by_plane(Z, -79)
    # Trim at discrete yaw positions with six 0.5 mm directional offsets. This is
    # a relief allowance, not a certified isotropic clearance or strength check.
    chassis = load("I36_one_piece_print").trim_by_plane(Z, 9).rotate((180, 0, 0))
    chassis = chassis.translate((50, -55 * side, 50))
    for angle in range(-16, 17, 2):
        tool = chassis.rotate((0, 0, angle))
        for offset in ((0, 0, 0), (.5, 0, 0), (-.5, 0, 0),
                       (0, .5, 0), (0, -.5, 0), (0, 0, .5), (0, 0, -.5)):
            first_link = first_link - tool.translate(offset)
    if len(first_link.decompose()) > 1:
        components = sorted(first_link.decompose(), key=lambda part: -part.volume())
        removed = sum(part.volume() for part in components[1:])
        if removed > 2:
            raise ValueError(f"Chassis relief split {letter}1 into substantial fragments ({removed:.2f} mm³)")
        first_link = components[0]
    export(first_link, f"{letter}1_ypy")
    # Keep the second horn interface; transplant the third servo housing with its axis vertical.
    horn = second.trim_by_plane(Z, -42).rotate((0, 0, side * 90))
    housing = (first.trim_by_plane(-Z, 27).trim_by_plane(-X, -16)
               .translate((0, 0, 43)).rotate((0, -90, 0)).trim_by_plane(-Z, -24)
               .translate((0, 0, -HIP_SPACING_MM)))
    upper_web = stitched_web((16, side * 30, -38), (43, side * 30, -53), (8, 7, 7), (6, 7, 7))
    lower_web = stitched_web((43, side * 30, -53), (22, side * 16, -HIP_SPACING_MM - 10), (6, 7, 7), (10, 8, 8))
    web = upper_web + lower_web
    export(horn + housing + web, f"{letter}2_ypy")
    # Keep the original knee housing rather than substituting the L1 housing,
    # which collided with the moving knee from ~62.5° in the first full audit.
    yaw_horn = first.trim_by_plane(Z, -14).rotate((0, 0, side * 90))
    knee_housing = load(f"{letter}3_frame").trim_by_plane(-Z, 57)
    arms = [stitched_web((x * 12, side * 46, -11), (x * 12, side * 7, -65),
                         (8, 6, 5), (7, 8, 8)) for x in (-1, 1)]
    export(yaw_horn + knee_housing + arms[0] + arms[1], f"{letter}3_ypy")


def build_xml():
    root = ET.parse(BASELINE).getroot()
    root.set("model", "THUBO_I36_YPY_PROTOTYPE")
    root.insert(0, ET.Comment(" Prototype only. Based on I35 deployment kinematics; I36 assembly was not supplied. Inertia and ranges are provisional. "))
    asset = root.find("asset")
    pelvis = root.find("./worldbody/body[@name='pelvis']")
    pelvis.set("pos", fmt((0, 0, .409 + (HIP_SPACING_MM - 75) / 1000)))
    actuator = root.find("actuator")
    for key in ("P0_I30", "B1_OrangePi5_M3", "N1_front_nameplate", "D1_driver_tray", "T1_battery_tray"):
        pelvis.remove(pelvis.find(f"geom[@name='{key}']"))
    # Four matched perimeter holes establish X/Y and the seating plane. Inner holes do not all align.
    for name, file, pos, quat, rgba in (
        ("I36_chassis", "I36_one_piece_print.stl", "0 0 .093", "0 1 0 0", ".13 .42 .50 1"),
        ("plate_v1", "plate_v1.STL", "-.088 -.09 .093", "0.5 0.5 0.5 0.5", ".9 .65 .19 1"),
    ):
        ET.SubElement(asset, "mesh", name=name, file=file, scale=SCALE)
        ET.SubElement(pelvis, "geom", name=name, mesh=name, pos=pos, quat=quat, rgba=rgba, attrib={"class": "vis"})
    for label, letter, side in (("left", "L", 1), ("right", "R", -1)):
        prefix = label + "_hip_"
        first = pelvis.find(f"body[@name='{prefix}yaw']")
        second = first.find(f"body[@name='{prefix}roll']")
        third = second.find(f"body[@name='{prefix}pitch']")
        third.set("pos", fmt((0, 0, -HIP_SPACING_MM / 1000)))
        second.find(f"geom[@name='motor_{letter}3']").set("pos", third.get("pos"))
        for body, old, new, axis, angle in (
            (second, "roll", "pitch", "0 1 0", ".785398"),
            (third, "pitch", "distal_yaw", "0 0 1", ".261799"),
        ):
            body.set("name", prefix + new)
            joint = body.find("joint")
            joint.set("name", prefix + new)
            joint.set("axis", axis)
            joint.set("range", f"-{angle} {angle}")
            # Use the original motor objects so force/effort settings are preserved.
        for actuator_index, new in ((1, "pitch"), (2, "distal_yaw")):
            node = list(actuator)[(0 if side > 0 else 6) + actuator_index]
            node.set("joint", prefix + new)
            node.set("name", prefix + new + "_motor")
        transverse = fmt((0.707106781, 0., 0., side * 0.707106781))
        for i, (body, motor_quat) in enumerate(((first, transverse), (second, fmt(ROT_YAW_SERVO)), (third, transverse)), 1):
            name = f"{letter}{i}_ypy"
            ET.SubElement(asset, "mesh", name=name, file=name + ".stl", scale=SCALE)
            body.find(f"geom[@name='{letter}{i}_frame']").set("mesh", name)
            body.find(f"geom[@name='motor_{letter}{i+1}']").set("quat", motor_quat)
        third.find(f"geom[@name='{prefix}pitch_envelope']").set("name", prefix + "distal_yaw_envelope")
    used = {g.get("mesh") for g in root.iter("geom")}
    for mesh in list(asset.findall("mesh")):
        if mesh.get("name") not in used:
            asset.remove(mesh)
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(OUTPUT, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    for leg, sign in (("L", 1), ("R", -1)):
        build_frames(leg, sign)
    build_xml()
