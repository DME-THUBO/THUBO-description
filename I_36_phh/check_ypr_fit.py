#!/usr/bin/env python3
"""Inspect the YPR representative solids, mirrored Roll, and compactness with MuJoCo FK."""
import xml.etree.ElementTree as ET

import manifold3d as md
import mujoco as mj
import numpy as np

from build_ypr import REFERENCE, YPR, cad_solid
from check_structure import loaded, normalize_side, relief


class AssemblyFit:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(YPR))
        self.data = mj.MjData(self.model)
        self.doc = ET.parse(YPR)
        self.cache = {}

    def solid_pose(self, name):
        if name not in self.cache:
            model = self.model
            geom_id = model.geom(name).id
            k = int(model.geom_dataid[geom_id])
            compiler = self.doc.find("compiler")
            part = self.doc.find(f"./asset/mesh[@name='{model.mesh(k).name}']")
            if part.get("scale") != ".001 .001 .001":
                raise ValueError("Expected a millimetre STL scaled by .001")
            path = YPR.parent / compiler.get("meshdir") / part.get("file")
            q = np.empty(9)
            mj.mju_quat2Mat(q, model.mesh_quat[k])
            self.cache[name] = (geom_id, q.reshape(3, 3).T, model.mesh_pos[k].copy(), cad_solid(path))
        geom_id, correction, center, solid = self.cache[name]
        rot = self.data.geom_xmat[geom_id].reshape(3, 3) @ correction
        pos = (self.data.geom_xpos[geom_id] - rot @ center) * 1000
        return rot, pos, solid

    def mm3(self, a, b):
        ra, ta, sa = self.solid_pose(a)
        rb, tb, sb = self.solid_pose(b)
        hit = sa ^ sb.transform(np.column_stack((ra.T @ rb, ra.T @ (tb - ta))))
        if hit.status() != md.Error.NoError:
            raise ValueError(f"Boolean failure for {a} / {b}: {hit.status()}")
        return max(0., hit.volume())

    def pose(self, **degrees):
        self.data.qpos[:] = self.model.qpos0
        for name, value in degrees.items():
            joint = self.model.joint(name)
            self.data.qpos[joint.qposadr[0]] = np.clip(np.deg2rad(value), *joint.range)
        mj.mj_forward(self.model, self.data)


def main():
    a = AssemblyFit()
    previous = mj.MjModel.from_xml_path(str(REFERENCE))
    for side, letter, sign in (("left", "L", -1), ("right", "R", 1)):
        keys = [f"{side}_hip_{kind}" for kind in ("yaw", "pitch", "roll")]
        hinges = [a.model.joint(key) for key in keys]
        np.testing.assert_array_equal([j.axis.tolist() for j in hinges], [[0, 0, 1], [0, 1, 0], [1, 0, 0]])
        for parent, child in zip(hinges, hinges[1:]):
            assert a.model.body_parentid[child.bodyid[0]] == parent.bodyid[0]
        old_mm = abs(previous.body(f"{side}_hip_distal_yaw").pos[2])*1000
        new_mm = abs(a.model.body(keys[2]).pos[2])*1000
        print(f"{side}: YAW Z / PITCH Y / ROLL X; joint slots {[j.id for j in hinges]}; PITCH→ROLL axis spacing {old_mm:.1f}→{new_mm:.1f} mm")

        meshes = YPR.parent / "meshes"
        old = [loaded(meshes / f"{letter}{i}_ypy.stl") for i in (2, 3)]
        new = [loaded(meshes / f"{letter}{i}_ypr.stl") for i in (2, 3)]
        old_vol, new_vol = (sum(mesh.volume for mesh in seq) for seq in (old, new))
        print(f"  Stage 2 X-direction width: {old[0].extents[0]:.2f}→{new[0].extents[0]:.2f} mm; "
              f"stage 3 Y-direction width: {old[1].extents[1]:.2f}→{new[1].extents[1]:.2f} mm; "
              f"stage 3 X-direction width: {old[1].extents[0]:.2f}→{new[1].extents[0]:.2f} mm")
        print(f"  Stage-2-plus-3 STL volume: {old_vol:.1f}→{new_vol:.1f} mm³ ({(1-new_vol/old_vol)*100:.1f}% less)")
        patch = relief(normalize_side(loaded(meshes / f"{letter}1_ypr.stl"), letter),
                       loaded(meshes / f"{letter}1_frame.stl"), letter)[0]
        points = [p["final_chord_mm"] for p in patch["rays"] if "final_chord_mm" in p]
        assert len(points) == 81 and min(points) > 9.9, (letter, len(points), min(points))
        print(f"  Prior 0.20-mm cap patch: {len(points)} lines, current local Z chords {min(points):.3f}–{max(points):.3f} mm (not a global wall minimum)")

        bucket = []
        for yaw in range(-15, 16):
            a.pose(**{keys[0]: yaw})
            bucket.append(a.mm3("I36_chassis", f"{letter}1_frame"))
        peak = max(bucket)
        print(f"  Chassis vs yaw bracket: {len(bucket)} poses; max {peak:.6f} mm³; {bucket.index(peak)-15:+d}° first maximum")
        assert peak < 1e-4, (side, peak)

        feet = ("L6_integrated_frame", "R6_integrated_frame")
        vols = []
        for roll in range(31):
            a.pose(**{keys[2]: roll * sign})
            vols.append(a.mm3(*feet))
        first = next((i for i, v in enumerate(vols) if v > 1e-4), None)
        print(f"  Feet at inward third-axis Roll (other joints zero): first hit at "
              f"{None if first is None else first * sign}° on 1° grid; max {max(vols):.3f} mm³; at limit {vols[-1]:.3f} mm³")
    a.pose()
    print(f"Chassis vs plate at neutral: {a.mm3('I36_chassis', 'plate_v1'):.6f} mm³")


if __name__ == "__main__":
    main()
