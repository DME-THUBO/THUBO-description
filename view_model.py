#!/usr/bin/env python3
"""Open any supported THUBO MJCF with MuJoCo and a separate joint-control panel."""
from argparse import ArgumentParser
import os
from pathlib import Path
from queue import Empty, SimpleQueue
import time
import tkinter as tk
from tkinter import ttk
import xml.etree.ElementTree as ET

import mujoco as mj
import mujoco.viewer
import numpy as np

DEFAULT_XML = Path(__file__).resolve().parent / "I_36_phh" / "thubo_i36_ypr.xml"
FEET = ("L6_integrated_frame", "R6_integrated_frame")
AXES = {"hip_yaw": "HIP YAW", "hip_pitch": "HIP PITCH", "hip_roll": "HIP ROLL",
        "knee_pitch": "KNEE", "ankle_pitch": "ANK P", "ankle_roll": "ANK R"}


class FootOverlap:
    """Intersection volume of the original watertight STL footprints (not solver contacts)."""

    def __init__(self, model, data, xml):
        import manifold3d as md
        import trimesh

        self.data = data
        doc = ET.parse(xml)
        meshdir = doc.find("compiler").get("meshdir", "")
        self.originals = []
        for foot in FEET:
            g = model.geom(foot).id
            asset_name = doc.find(f".//geom[@name='{foot}']").get("mesh")
            asset = doc.find(f"./asset/mesh[@name='{asset_name}']")
            scale = np.fromstring(asset.get("scale", "1 1 1"), sep=" ") * 1000
            mesh = trimesh.load_mesh(xml.parent / meshdir / asset.get("file"))
            if not mesh.is_watertight:
                raise ValueError(f"Non-watertight foot mesh: {foot}")
            sol = md.Manifold(md.Mesh(np.ascontiguousarray(mesh.vertices * scale, dtype=np.float32),
                                      np.ascontiguousarray(mesh.faces, dtype=np.uint32)))
            if sol.status() != md.Error.NoError or sol.is_empty():
                raise ValueError(f"Could not construct foot solid: {foot}")
            mesh_id = model.geom_dataid[g]
            q = np.empty(9)
            mj.mju_quat2Mat(q, model.mesh_quat[mesh_id])
            self.originals.append((g, q.reshape(3, 3).T.copy(), model.mesh_pos[mesh_id].copy(), sol))

    def mm3(self):
        def pose(g, q, off, solid):
            r = self.data.geom_xmat[g].reshape(3, 3) @ q
            p = 1000 * (self.data.geom_xpos[g] - r @ off)
            return r, p, solid

        a, b = (pose(*x) for x in self.originals)
        r, p, fixed = a
        s, q, moving = b
        return max(0.0, (fixed ^ moving.transform(np.column_stack((r.T @ s, r.T @ (q - p))))).volume())


def joints_in_index_order(model):
    return [model.joint(i) for i in range(model.njnt)
            if model.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE]


def servo_bindings(model, joints):
    """Resolve the physical servo geom and actual actuator for each hinge."""
    result = []
    per_side = {"left": 0, "right": 0}
    for joint in joints:
        side = joint.name.split("_", 1)[0]
        per_side[side] += 1
        geom = model.geom(f"motor_{side[0].upper()}{per_side[side]}")
        actuator = np.flatnonzero((model.actuator_trntype == mj.mjtTrn.mjTRN_JOINT)
                                  & (model.actuator_trnid[:, 0] == joint.id))
        if (len(actuator) != 1
                or geom.bodyid[0] != model.body_parentid[joint.bodyid[0]]):
            raise ValueError(f"Unexpected servo binding for {joint.name}")
        result.append((joint, geom.id, int(actuator[0])))
    return result


def draw_labels(scene, data, bindings):
    scene.ngeom = 0
    if scene.maxgeom < 2 * len(bindings):
        return
    ident = np.eye(3).reshape(-1)
    line_size = np.zeros(3)
    dot_size = np.full(3, 0.0031)
    for joint, geom_id, actuator_id in bindings:
        side, name = joint.name.split("_", 1)
        left = side == "left"
        anchor = data.geom_xpos[geom_id]
        # Start from the servo housing mesh, not the joint pivot or its attached frame.
        tip = anchor + np.array([.012, .065 if left else -.065, .002 + .003 * (joint.id % 2)])
        color = np.array([.25, .79, 1., 1.] if left else [1., .65, .17, 1.], dtype=np.float32)
        leader = scene.geoms[scene.ngeom]
        mj.mjv_initGeom(leader, mj.mjtGeom.mjGEOM_CAPSULE, line_size, anchor, ident, color)
        mj.mjv_connector(leader, mj.mjtGeom.mjGEOM_CAPSULE, .00075, anchor, tip)
        scene.ngeom += 1
        dot = scene.geoms[scene.ngeom]
        mj.mjv_initGeom(dot, mj.mjtGeom.mjGEOM_SPHERE, dot_size, tip, ident, color)
        dot.label = f"#{joint.id + 1} J{joint.id}/A{actuator_id} {AXES.get(name, name)}"
        scene.ngeom += 1


class JointPanel:
    """Explicit degree sliders: MuJoCo passive mode disables its native edit widgets."""

    def __init__(self, bindings, pending, model, model_name):
        self.root = tk.Tk(className="THUBOJointControl")
        self.root.title(f"{model_name} Joint Control - degrees")
        self.alive = True
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.columnconfigure(0, weight=1)
        page = ttk.Frame(self.root, padding=12)
        page.grid(sticky="nsew")
        page.columnconfigure(1, weight=1)
        ttk.Label(page, text=f"{model_name}  |  Joint control (degrees)", font=("TkDefaultFont", 14, "bold")).grid(
            row=0, column=0, columnspan=3, sticky="w", pady=(0, 8))
        ttk.Label(page, text="J: MuJoCo joint ID   A: actuator ID   #: 1-based number").grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(0, 8))
        self.vars = []
        for i, (joint, _, actuator) in enumerate(bindings):
            side, name = joint.name.split("_", 1)
            row = i + 3 + (1 if side == "right" else 0)
            if i in (0, len(bindings) // 2):
                ttk.Label(page, text=side.upper(), font=("TkDefaultFont", 10, "bold")).grid(
                    row=row - 1, column=0, sticky="w", pady=(4, 0))
            var = tk.DoubleVar(value=float(np.rad2deg(model.qpos0[joint.qposadr[0]])))
            value = tk.StringVar(value="+0.0°")
            low, high = np.round(np.rad2deg(joint.range), 5)
            ttk.Label(page, text=f"#{joint.id + 1:02d}  J{joint.id}/A{actuator}  {AXES[name]}", width=23).grid(
                row=row, column=0, sticky="w")
            scale = tk.Scale(page, orient=tk.HORIZONTAL, from_=low, to=high, variable=var,
                             resolution=.1, showvalue=False, length=216, highlightthickness=0,
                             command=lambda v, out=value: out.set(f"{float(v):+.1f}°"))
            scale.grid(row=row, column=1, sticky="ew")
            ttk.Label(page, textvariable=value, width=8, anchor="e").grid(row=row, column=2, sticky="e")
            self.vars.append((var, value))
        bar = ttk.Frame(page)
        bar.grid(row=17, column=0, columnspan=3, sticky="w", pady=(8, 4))
        ttk.Button(bar, text="Reset angles", command=lambda: pending.put(ord("0"))).pack(side="left", padx=(0, 6))
        ttk.Button(bar, text="Foot clash example", command=lambda: pending.put(ord("K"))).pack(side="left", padx=(0, 6))
        ttk.Button(bar, text="Toggle servo labels", command=lambda: pending.put(ord("L"))).pack(side="left")
        self.status = tk.StringVar(value="Foot STL overlap: checking...")
        ttk.Label(page, textvariable=self.status).grid(row=18, column=0, columnspan=3, sticky="w")
        self.root.bind("<Escape>", lambda _event: self.close())

    def angles(self):
        return np.deg2rad([variable.get() for variable, _ in self.vars])

    def set_angles(self, angles):
        for (variable, label), value in zip(self.vars, np.rad2deg(angles)):
            variable.set(float(value))
            label.set(f"{value:+.1f}°")

    def close(self):
        self.alive = False
        self.root.destroy()


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_XML,
                        help="MJCF to control (defaults to I_36_phh/thubo_i36_ypr.xml)")
    parser.add_argument("--trace", action="store_true", help="log changed joint angles for UI acceptance testing")
    parser.add_argument("--require-overlap", action="store_true", help="fail if optional exact STL overlap support is unavailable")
    args = parser.parse_args()
    xml = args.model.expanduser().resolve()
    if not xml.is_file():
        parser.error(f"MJCF not found: {xml}")
    model = mj.MjModel.from_xml_path(str(xml))
    data = mj.MjData(model)
    fixed_root = data.qpos[:7].copy()
    joints = joints_in_index_order(model)
    bindings = servo_bindings(model, joints)
    qpos_ids = [int(j.qposadr[0]) for j in joints]
    foot_ids = [model.geom(foot).id for foot in FEET]
    colors = model.geom_rgba[foot_ids].copy()
    pending = SimpleQueue()
    last = None
    show_labels = True
    foot_volume = None
    try:
        overlap = FootOverlap(model, data, xml)
    except ImportError:
        if args.require_overlap:
            raise
        overlap = None

    mj.mj_forward(model, data)
    with mujoco.viewer.launch_passive(model, data, key_callback=pending.put, show_right_ui=False) as viewer:
        model_name = "I_35" if xml.name == "RAINBOW_v2.xml" else ("I_36_phh" if "I_36_phh" in xml.parts else xml.stem)
        panel = JointPanel(bindings, pending, model, model_name)
        with viewer.lock():
            viewer.cam.lookat[:] = [-.02, 0, .26]
            viewer.cam.distance = .94
            viewer.cam.azimuth = 155
            viewer.cam.elevation = -15
            viewer.opt.flags[mj.mjtVisFlag.mjVIS_CONVEXHULL] = False
            viewer.opt.flags[mj.mjtVisFlag.mjVIS_CONTACTPOINT] = False
        print(f"{model_name} viewer loaded; PID {os.getpid()}; exact foot overlap={overlap is not None}", flush=True)
        print("Joint Control degree sliders. 0 Reset | K collision example | L labels", flush=True)
        while viewer.is_running():
            panel.root.update()
            if not panel.alive:
                break
            command = None
            while True:
                try:
                    key = pending.get_nowait()
                except Empty:
                    break
                if key in (ord("0"), ord("K")):
                    command = key
                elif key == ord("L"):
                    show_labels = not show_labels
            if command is not None:
                angles = model.qpos0[qpos_ids].copy()
                if command == ord("K"):
                    j = model.joint("left_hip_roll")
                    angles[qpos_ids.index(int(j.qposadr[0]))] = np.deg2rad(-4.)
                panel.set_angles(angles)
            with viewer.lock():
                data.qpos[:7] = fixed_root
                data.qvel[:] = 0
                data.qpos[qpos_ids] = panel.angles()
                for joint, adr in zip(joints, qpos_ids):
                    data.qpos[adr] = np.clip(data.qpos[adr], *joint.range)
                mj.mj_forward(model, data)
                q = np.round(data.qpos[qpos_ids], 10)
                changed = last is None or not np.array_equal(q, last)
                if changed:
                    if args.trace:
                        report = [f"J{j.id} {j.name}={np.rad2deg(v):+.6f} deg"
                                  for j, v in zip(joints, q) if v != 0]
                        print("Joint angles: " + (", ".join(report) or "all zero"), flush=True)
                    last = q
                    if overlap is not None:
                        foot_volume = overlap.mm3()
                        model.geom_rgba[foot_ids] = [1., .09, .08, 1.] if foot_volume > .0001 else colors
                        if args.trace:
                            print(f"Foot STL overlap: {foot_volume:.6f} mm^3", flush=True)
                if show_labels:
                    draw_labels(viewer.user_scn, data, bindings)
                else:
                    viewer.user_scn.ngeom = 0
            if changed:
                status = (f"{foot_volume:.3f} mm^3" if foot_volume is not None
                          else "not measured (install manifold3d + trimesh)")
                panel.status.set("Foot STL overlap: " + status)
                viewer.set_texts((mj.mjtFontScale.mjFONTSCALE_100, mj.mjtGridPos.mjGRID_BOTTOMLEFT,
                                  "Joint sliders (deg)\nServo tags\nFoot STL overlap\nShortcuts",
                                  f"Separate {model_name} Joint Control window\nJ: joint ID | A: actuator ID | #: 1-based\n" + status + "\n0 reset | K example | L labels"))
            viewer.sync()
            time.sleep(1 / 60)
        if panel.alive:
            panel.close()


if __name__ == "__main__":
    main()
