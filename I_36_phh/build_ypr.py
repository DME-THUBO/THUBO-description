#!/usr/bin/env python3
"""Build the compact I36 yaw/pitch/roll alternative without overwriting YPY."""
from argparse import ArgumentParser
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import manifold3d as md
import numpy as np
import trimesh

from build_candidate import MESHES, ROOT, SCALE, Z, export, fmt, load, translate_box

REFERENCE = ROOT / "thubo_i36_ypy.xml"
YPR = ROOT / "thubo_i36_ypr.xml"
CAD_OUT = ROOT / "results" / "ypr_cad"
CAD_PYTHON = Path.home() / ".local/share/cad-build123d/venv/bin/python"
HIP_SPACING_MM = 75
FIRST_DROP_MM = 12
ROLL_LIMIT_DEG = 30


def cad_solid(path):
    mesh = trimesh.load_mesh(path)
    solid = md.Manifold(md.Mesh(np.ascontiguousarray(mesh.vertices, dtype=np.float32),
                                np.ascontiguousarray(mesh.faces, dtype=np.uint32)))
    if not mesh.is_watertight or solid.status() != md.Error.NoError or solid.is_empty():
        raise ValueError(f"CAD exchange mesh is invalid: {path}")
    return solid


def build_frames(letter, side, rib):
    original_first = load(f"{letter}1_frame").rotate((0, 0, side * 90))
    # Finite open notch, instead of carving the old 0.2 mm residual cap by a surface-following cut.
    # Its footprint comes from the sampled chassis intersections after the 12 mm nominal mount drop.
    notch = translate_box((-5.6, -17.5 * side, 35.5), (15, 10.6, 10))
    first = original_first - notch
    export(first, f"{letter}1_ypr")

    # The old X→Y bracket is a Y→X pitch/roll bracket after a ±90° change of its mounting plane.
    second = load(f"{letter}2_frame").rotate((0, 0, side * 90))
    export(second, f"{letter}2_ypr")

    # Reuse true STL horn/knee interfaces; replace their middle only with the smaller CAD loft.
    roll_horn = load(f"{letter}2_frame").trim_by_plane(Z, -33).rotate((0, 0, 180))
    knee_housing = load(f"{letter}3_frame").trim_by_plane(-Z, 52)
    if (roll_horn ^ rib).volume() < 10 or (knee_housing ^ rib).volume() < 10:
        raise ValueError(f"Transition joins <10 mm³ of an interface on side {letter}")
    export(roll_horn + rib + knee_housing, f"{letter}3_ypr")


def build_xml():
    root = ET.parse(REFERENCE).getroot()
    root.set("model", "THUBO_I36_YPR_PROTOTYPE")
    root.insert(0, ET.Comment(" YPR geometry prototype, not a fabrication or control release. "))
    asset = root.find("asset")
    for node in asset.findall("mesh"):
        if node.get("name", "").endswith("_ypy"):
            node.set("name", node.get("name").replace("_ypy", "_ypr"))
            node.set("file", node.get("file").replace("_ypy", "_ypr"))
    for geom in root.iter("geom"):
        if geom.get("mesh", "").endswith("_ypy"):
            geom.set("mesh", geom.get("mesh").replace("_ypy", "_ypr"))
    pelvis = root.find("./worldbody/body[@name='pelvis']")
    pelvis.set("pos", fmt((0, 0, .409 + FIRST_DROP_MM / 1000)))
    for side, letter in (("left", "L"), ("right", "R")):
        prefix = side + "_hip_"
        first = pelvis.find(f"body[@name='{prefix}yaw']")
        second = first.find(f"body[@name='{prefix}pitch']")
        third = second.find(f"body[@name='{prefix}distal_yaw']")
        yaw_pivot = np.fromstring(first.get("pos"), sep=" ")
        yaw_pivot[2] -= FIRST_DROP_MM / 1000
        first.set("pos", fmt(yaw_pivot))
        pelvis.find(f"geom[@name='motor_{letter}1']").set("pos", first.get("pos"))
        third.set("pos", fmt((0, 0, -HIP_SPACING_MM / 1000)))
        third.set("name", prefix + "roll")
        joint = third.find("joint")
        joint.set("name", prefix + "roll")
        joint.set("axis", "1 0 0")
        r = np.deg2rad(ROLL_LIMIT_DEG)
        joint.set("range", fmt((-r, r)))
        item = root.find(f"./actuator/motor[@joint='{prefix}distal_yaw']")
        item.set("name", prefix + "roll_motor")
        item.set("joint", prefix + "roll")
        third.find(f"geom[@name='{prefix}distal_yaw_envelope']").set("name", prefix + "roll_envelope")
        motor = second.find(f"geom[@name='motor_{letter}3']")
        motor.set("pos", third.get("pos"))
        motor.set("quat", "0 0 0 1")  # Native STL shaft X aligns with -X; hinge axis is +X.
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(YPR, encoding="utf-8", xml_declaration=True)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--cad-python", type=Path, default=CAD_PYTHON)
    args = parser.parse_args()
    subprocess.run([str(args.cad_python), str(ROOT / "make_ypr_cad.py"),
                    "--output", str(CAD_OUT)], check=True)
    rib = cad_solid(CAD_OUT / "third_stage_transition.stl")
    for leg, sign in (("L", 1), ("R", -1)):
        build_frames(leg, sign, rib)
    build_xml()
    print(f"Generated {YPR} and 6 watertight bracket meshes")


if __name__ == "__main__":
    main()
