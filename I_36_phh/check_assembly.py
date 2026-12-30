#!/usr/bin/env python3
"""MuJoCo fit invariants, watertight joint interference checks, and optional renders."""
from argparse import ArgumentParser
from itertools import product
from pathlib import Path
import xml.etree.ElementTree as ET

import manifold3d as md
import mujoco as mj
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
XML = ROOT / "thubo_i36_ypy.xml"


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("--render-dir", type=Path)
    args = cli.parse_args()
    model = mj.MjModel.from_xml_path(str(XML))
    data = mj.MjData(model)
    xml = ET.parse(XML)
    assets = {m.attrib["name"]: m.attrib["file"] for m in xml.findall("./asset/mesh")}
    keys = {g.get("name"): g.get("mesh") for g in xml.iter("geom") if g.get("mesh")}
    cache = {}

    def geom(name):
        if name not in cache:
            i = model.geom(name).id
            mesh_id = model.geom_dataid[i]
            q = np.empty(9)
            mj.mju_quat2Mat(q, model.mesh_quat[mesh_id])
            mesh = trimesh.load_mesh(ROOT / "meshes" / assets[keys[name]])
            solid = md.Manifold(md.Mesh(np.ascontiguousarray(mesh.vertices, dtype=np.float32),
                                        np.ascontiguousarray(mesh.faces, dtype=np.uint32)))
            if solid.status() != md.Error.NoError or not mesh.is_watertight:
                raise ValueError(f"{name} requires a watertight solid for Boolean volume")
            cache[name] = (i, q.reshape(3, 3).T, model.mesh_pos[mesh_id], solid)
        i, q, off, solid = cache[name]
        r = data.geom_xmat[i].reshape(3, 3) @ q
        t = 1000 * (data.geom_xpos[i] - r @ off)
        return r, t, solid

    def volume(a, b):
        ra, ta, sa = geom(a)
        rb, tb, sb = geom(b)
        placed = sb.transform(np.column_stack((ra.T @ rb, ra.T @ (tb - ta))))
        overlap = sa ^ placed
        if overlap.status() != md.Error.NoError:
            raise ValueError(f"Boolean failed: {a}, {b}: {overlap.status()}")
        return max(0.0, overlap.volume())

    mj.mj_forward(model, data)
    assert model.nu == 12
    rc, tc, _ = geom("I36_chassis")
    rp, tp, _ = geom("plate_v1")
    holes = np.array([(x, 0, z) for x, z in product((11, 169), (10, 140))])
    chassis_points = np.array([(z - 88, 90 - x, 0) for x, _, z in holes])
    fit_mm = np.max(np.linalg.norm(holes @ rp.T + tp - chassis_points @ rc.T - tc, axis=1))
    print(f"Perimeter registration error from four measured hole centers: {fit_mm:.5f} mm")
    assert fit_mm < 1e-4
    print(f"Chassis x plate, Boolean overlap: {volume('I36_chassis', 'plate_v1'):.6f} mm³")

    for side, letter in (("left", "L"), ("right", "R")):
        chain = [model.joint(f"{side}_hip_{s}") for s in ("yaw", "pitch", "distal_yaw")]
        assert np.allclose([joint.axis for joint in chain], [[0, 0, 1], [0, 1, 0], [0, 0, 1]])
        assert model.body_parentid[chain[1].bodyid[0]] == chain[0].bodyid[0]
        assert model.body_parentid[chain[2].bodyid[0]] == chain[1].bodyid[0]
        for joint in chain:
            assert np.count_nonzero(model.actuator_trnid[:, 0] == joint.id) == 1
        print(f"{side}: yaw → pitch → distal yaw; ranges (deg) "
              f"{np.rad2deg([j.range for j in chain]).round(3).tolist()}")
        frames = [f"{letter}{i}_frame" for i in (1, 2, 3)]
        checks = {("I36_chassis", frames[0]): (0,),
                  (frames[0], frames[1]): (1,),
                  (frames[0], frames[2]): (1, 2),
                  (frames[1], frames[2]): (2,)}
        indices = [j.qposadr[0] for j in chain]
        zero = data.qpos.copy()
        for pair, active in checks.items():
            grid = [np.unique(np.r_[np.linspace(*chain[i].range, 17), 0.0]) if i in active else [0.]
                    for i in range(3)]
            cases = 0
            worst = (0.0, (0., 0., 0.))
            for q in product(*grid):
                data.qpos[indices] = q
                mj.mj_forward(model, data)
                val = volume(*pair)
                cases += 1
                if val > worst[0]:
                    worst = (val, q)
            print(f"{pair[0]} x {pair[1]}: {cases} poses; max {worst[0]:.6f} mm³ at "
                  f"{np.rad2deg(worst[1]).round(3).tolist()} deg")
        data.qpos[:] = zero
        mj.mj_forward(model, data)

    for side, sign in (("left", -1), ("right", 1)):
        for axis in ("hip_yaw", "hip_distal_yaw"):
            joint = model.joint(f"{side}_{axis}")
            i = joint.qposadr[0]
            for deg in (14, 15):
                data.qpos[i] = np.clip(np.deg2rad(sign * deg), *joint.range)
                mj.mj_forward(model, data)
                v = volume("L6_integrated_frame", "R6_integrated_frame")
                print(f"Foot x foot with {joint.name}={sign * deg:+d}° alone: {v:.6f} mm³")
            data.qpos[i] = model.qpos0[i]
    mj.mj_forward(model, data)

    if args.render_dir:
        from PIL import Image
        args.render_dir.mkdir(parents=True, exist_ok=True)
        model.vis.global_.offwidth = 1240
        model.vis.global_.offheight = 960
        camera = mj.MjvCamera()
        for file, q, lookat, distance, azimuth, elevation in (
            ("neutral.png", {}, [-0.02, 0, 0.26], .93, 138, -18),
            ("hips_sweep.png", {"left_hip_yaw": 15, "left_hip_pitch": -45, "left_hip_distal_yaw": 15,
                                "right_hip_yaw": -15, "right_hip_pitch": 30, "right_hip_distal_yaw": -15},
             [-.045, 0, .38], .55, 145, -14),
            ("feet_interference.png", {"left_hip_distal_yaw": -15},
             [.015, 0, .048], .43, 137, -39),
        ):
            mj.mj_resetData(model, data)
            for name, deg in q.items():
                joint = model.joint(name)
                data.qpos[joint.qposadr[0]] = np.clip(np.deg2rad(deg), *joint.range)
            mj.mj_forward(model, data)
            camera.lookat[:] = lookat
            camera.distance, camera.azimuth, camera.elevation = distance, azimuth, elevation
            with mj.Renderer(model, height=900, width=1200) as renderer:
                renderer.update_scene(data, camera)
                Image.fromarray(renderer.render()).save(args.render_dir / file)


if __name__ == "__main__":
    main()
