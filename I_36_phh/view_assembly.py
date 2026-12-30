#!/usr/bin/env python3
"""Browse the I36 neutral assembly, or verify its transforms with --check."""

from argparse import ArgumentParser
from itertools import product
import os
from pathlib import Path
from queue import Empty, SimpleQueue
from time import monotonic, sleep

import mujoco as mj
import numpy as np


XML = Path(__file__).resolve().with_name("thubo_i36_ypr.xml")
CHASSIS, BOARD = "I36_chassis", "plate_v1"
WARNING = "Illustrative offsets; not service or assembly instructions."
MOUNT_WARNING = "* L1/R1 STS3250-to-chassis mounts: unverified"
CORNER_COLOR = (0.22, 1.0, 0.36, 1.0)
INNER_COLOR = (1.0, 0.50, 0.08, 1.0)
# Hole axes measured in the board STL's original (x, y, z) millimetres.
CORNERS = np.array([(x, 0, z) for x, z in product((11, 169), (10, 140))])
INNER = np.array([(x, 0, z) for x, z in [
    *product((43.07, 136.93), (78.055, 133.945)),
    *product((79.84, 100.16), (66.11, 83.89)),
]])


def component_layout():
    """Return an optional servo label and world-space offset (metres) per component."""
    parts = {CHASSIS: (None, (0, 0, 0)), BOARD: (None, (0, 0, .145))}
    for side, sign in (("L", 1), ("R", -1)):
        for i in range(1, 7):
            leg = f"{side}{i}"
            suffix = "integrated_frame" if i == 6 else "frame"
            parts[f"{leg}_{suffix}"] = (
                None, (0, sign * (.090 + .008 * i), -.044 * i - .018)
            )
            flag = "*" if i == 1 else ""
            parts[f"motor_{leg}"] = (
                f"{leg} STS3250{flag}", (0, sign * (.222 + .008 * i), -.044 * i)
            )
    return parts


def rotation(quat):
    mat = np.empty(9)
    mj.mju_quat2Mat(mat, quat)
    return mat.reshape(3, 3)


class Assembly:
    def __init__(self, xml=XML):
        self.model = mj.MjModel.from_xml_path(str(xml))
        self.data = mj.MjData(self.model)
        mj.mj_forward(self.model, self.data)
        self.parts = component_layout()
        self.ids = np.array([self.model.geom(name).id for name in self.parts])
        mesh_ids = np.flatnonzero(self.model.geom_type == mj.mjtGeom.mjGEOM_MESH)
        if set(self.ids) != set(mesh_ids):
            raise ValueError("Viewer component map does not cover the source model's mesh geoms")
        # Adjust only the in-memory visual geoms. Hide floor and collision/IMU proxies.
        self.model.geom_group[:] = 1
        self.model.geom_group[self.ids] = 0
        # Lift the dark motor finish off MuJoCo's black inspection background.
        servo_ids = [geom for (label, _), geom in zip(self.parts.values(), self.ids) if label]
        self.model.geom_rgba[servo_ids, :3] = (.38, .43, .50)
        self.base_pos = self.model.geom_pos[self.ids].copy()
        self.world_offsets = np.array([part[1] for part in self.parts.values()])
        bodies = self.model.geom_bodyid[self.ids]
        body_rotations = self.data.xmat[bodies].reshape(-1, 3, 3)
        self.local_offsets = np.einsum("nji,nj->ni", body_rotations, self.world_offsets)
        self.spread = 0.0

    def update(self, spread):
        self.spread = spread
        self.model.geom_pos[self.ids] = self.base_pos + spread * self.local_offsets
        # Keep the prototype at its reference qpos. Never integrate dynamics.
        self.data.qpos[:] = self.model.qpos0
        mj.mj_kinematics(self.model, self.data)

    def stl_to_world(self, name, points_mm):
        """Recover source-asset coordinates from MuJoCo's centered/rotated mesh."""
        geom = self.model.geom(name).id
        mesh = self.model.geom_dataid[geom]
        centered = .001 * points_mm - self.model.mesh_pos[mesh]
        local = centered @ rotation(self.model.mesh_quat[mesh])
        return self.data.geom_xpos[geom] + local @ self.data.geom_xmat[geom].reshape(3, 3).T

    def annotate(self, scene, *, labels=True, holes=True):
        scene.ngeom = 0
        if labels:
            for (label, _), geom_id in zip(self.parts.values(), self.ids):
                if label:
                    # Only servo meshes carry attached 3-D text.
                    marker(scene, self.data.geom_xpos[geom_id], .0015, (.85, .90, 1., 1.), label)
        if holes:
            for points, color in ((CORNERS, CORNER_COLOR), (INNER, INNER_COLOR)):
                # y=5 is the upper face in the STL; float just above it so markers
                # remain over the actual bore axes without modifying the plate mesh.
                top = points.astype(float)
                top[:, 1] = 8
                for pos in self.stl_to_world(BOARD, top):
                    marker(scene, pos, .0027, color)


def marker(scene, pos, radius, color, label=""):
    geom = scene.geoms[scene.ngeom]
    mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_SPHERE, np.full(3, radius),
                    pos, np.eye(3).ravel(), np.array(color, dtype=np.float32))
    geom.label = label
    scene.ngeom += 1


def check(xml=XML):
    assembly = Assembly(xml)
    model, data, ids = assembly.model, assembly.data, assembly.ids
    # An independently compiled model provides the untouched zero-pose reference.
    reference = mj.MjModel.from_xml_path(str(xml))
    neutral = mj.MjData(reference)
    mj.mj_forward(reference, neutral)
    np.testing.assert_array_equal(model.geom_dataid[ids], reference.geom_dataid[ids])
    np.testing.assert_array_equal(model.mesh_vert, reference.mesh_vert)
    np.testing.assert_array_equal(model.mesh_face, reference.mesh_face)
    for spread in (0., .5, 1., 0.):
        assembly.update(spread)
        np.testing.assert_allclose(data.geom_xpos[ids],
                                   neutral.geom_xpos[ids] + spread * assembly.world_offsets,
                                   rtol=0, atol=1e-12)
        np.testing.assert_allclose(data.geom_xmat[ids], neutral.geom_xmat[ids], rtol=0, atol=1e-12)
        np.testing.assert_array_equal(data.qpos, reference.qpos0)
        np.testing.assert_equal(data.time, 0.)
    # Verify registration with the measured coordinates in both raw STL assets.
    chassis_holes = np.array([(z - 88, 90 - x, 0) for x, _, z in CORNERS])
    board_world = assembly.stl_to_world(BOARD, CORNERS)
    chassis_world = assembly.stl_to_world(CHASSIS, chassis_holes)
    error = np.linalg.norm(board_world - chassis_world, axis=1).max() * 1000
    np.testing.assert_allclose(error, 0., atol=1e-4)
    assembly.update(1.)
    scene = mj.MjvScene(model, maxgeom=50)
    assembly.annotate(scene)
    servo_labels = {label for label, _ in assembly.parts.values() if label}
    np.testing.assert_equal(len(servo_labels), model.nu)
    np.testing.assert_equal(scene.ngeom, len(servo_labels) + len(CORNERS) + len(INNER))
    names = {g.label for g in scene.geoms[:len(servo_labels)]}
    np.testing.assert_equal(names, servo_labels)
    print(f"PASS: {len(ids)} parts / {model.nmesh} source meshes; t=0 transforms verified "
          "at 0%, 50%, 100%, and back to 0%.")
    print(f"PASS: max source-STL corner registration error {error:.8f} mm; "
          f"{len(servo_labels)} servo-only labels, {len(CORNERS)} corner markers, {len(INNER)} inner markers.")


def frame(cam, spread, *, board_focus=False, reset_angles=False):
    if board_focus:
        cam.lookat[:] = [-.01, 0, .52 + .145 * spread]
        cam.distance = .42
    else:
        cam.lookat[:] = [-.02, 0, .26 - .05 * spread]
        cam.distance = .94 + .55 * spread
    if reset_angles:
        cam.azimuth = 16
        cam.elevation = -67 if board_focus else -28


def overlay(viewer, spread, holes):
    font = mj.mjtFontScale.mjFONTSCALE_100
    grid = mj.mjtGridPos
    mode = "ASSEMBLED" if spread == 0 else f"EXPLODED {spread:.0%}"
    board_note = ("Green: 4 registered corner holes | Amber: inner holes (alignment not assured)"
                  "\nKnown inner 4-hole pattern offset: ~2 mm in candidate pose"
                  if holes else "Board hole markers off (H to show)")
    viewer.set_texts([
        (font, grid.mjGRID_TOPLEFT, f"THUBO I36 prototype  |  {mode}\n"
         "E  Explode     A  Assemble     [ / ]  Adjust\n"
         "L  Servo labels     H  Hole markers     B  Board close-up     V  Full view", None),
        (font, grid.mjGRID_BOTTOMLEFT, f"{WARNING}\n{board_note}\n{MOUNT_WARNING}", None),
    ])


def show(exploded, xml=XML):
    import mujoco.viewer

    assembly = Assembly(xml)
    keys = SimpleQueue()
    travel = target = float(exploded)
    labels = holes = False
    board_focus = False
    # GLFW's letter and bracket key codes equal their uppercase ASCII codes.
    with mujoco.viewer.launch_passive(assembly.model, assembly.data, key_callback=keys.put,
                                      show_left_ui=False, show_right_ui=False) as viewer:
        print(f"I36 assembly viewer loaded; PID {os.getpid()}", flush=True)
        previous = monotonic()
        redraw = True
        with viewer.lock():
            viewer.opt.geomgroup[1:] = 0
            viewer.opt.sitegroup[:] = 0
            frame(viewer.cam, travel, reset_angles=True)
            assembly.update(travel)
        while viewer.is_running():
            now = monotonic()
            dt, previous = now - previous, now
            reset_camera = False
            while True:
                try:
                    key = keys.get_nowait()
                except Empty:
                    break
                if key == ord("E"):
                    target = 1.
                elif key == ord("A"):
                    target = 0.
                elif key in (ord("["), ord("]")):
                    increment = .1 if key == ord("]") else -.1
                    target = min(1., max(0., round(target + increment, 2)))
                elif key == ord("L"):
                    labels = not labels
                elif key == ord("H"):
                    holes = not holes
                elif key in (ord("B"), ord("V")):
                    board_focus = key == ord("B")
                    reset_camera = True
                else:
                    continue
                redraw = True
            if redraw or travel != target:
                travel = min(travel + 1.9 * dt, target) if travel < target else max(travel - 1.9 * dt, target)
                spread = travel * travel * (3. - 2. * travel)  # smoothstep
                delta = spread - assembly.spread
                with viewer.lock():
                    # H/B also have native visualizer meanings; keep this inspection
                    # on the true STL surfaces without enabling their debug overlays.
                    viewer.opt.flags[mj.mjtVisFlag.mjVIS_CONVEXHULL] = False
                    viewer.opt.flags[mj.mjtVisFlag.mjVIS_PERTFORCE] = False
                    assembly.update(spread)
                    if reset_camera:
                        frame(viewer.cam, spread, board_focus=board_focus, reset_angles=True)
                    else:
                        # Follow the transition without resetting the user's orbit or zoom.
                        viewer.cam.lookat[2] += (.145 if board_focus else -.05) * delta
                        if not board_focus:
                            viewer.cam.distance = max(.08, viewer.cam.distance + .55 * delta)
                    assembly.annotate(viewer.user_scn, labels=labels, holes=holes)
                overlay(viewer, spread, holes)
                redraw = False
            viewer.sync()
            sleep(1 / 60)


def main():
    cli = ArgumentParser(description=__doc__, epilog=WARNING)
    cli.add_argument("--model", type=Path, default=XML, help="MJCF to display (defaults to the YPR model)")
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="verify the viewer headlessly and exit")
    mode.add_argument("--exploded", action="store_true", help="start at full explosion")
    args = cli.parse_args()
    if args.check:
        check(args.model)
    else:
        show(args.exploded, args.model)


if __name__ == "__main__":
    main()
