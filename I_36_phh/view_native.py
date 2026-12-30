#!/usr/bin/env python3
"""Inspect I36 using only the native MuJoCo Joint and Control panels."""

from argparse import ArgumentParser
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


DEFAULT_MODEL = Path(__file__).resolve().with_name("thubo_i36_ypr.xml")
LABEL_GROUP = 3


def build_demo(path):
    """Compile a fixed-base position-control copy without changing the source MJCF."""
    source = mj.MjModel.from_xml_path(str(path))
    xml = ET.parse(path).getroot()
    compiler = xml.find("compiler")
    if compiler is None or compiler.get("angle") != "radian" or xml.find("include") is not None:
        raise ValueError("Expected a generated I36 MJCF using radians and no includes")
    for attr in ("meshdir", "texturedir"):
        directory = compiler.get(attr, compiler.get("assetdir", ""))
        compiler.set(attr, str((path.parent / directory).resolve()))

    pelvis = xml.find("./worldbody/body[@name='pelvis']")
    free_root = None if pelvis is None else pelvis.find("freejoint[@name='root']")
    if free_root is None or source.njnt != 13 or source.joint("root").id != 0:
        raise ValueError("Expected the I36 pelvis free root and twelve leg joints")
    # Preserve the free-joint slot (J0) so the displayed leg IDs match the source.
    # Omitting body2 welds the pelvis to the world at its reference pose.
    equalities = xml.find("equality")
    if equalities is None:
        equalities = ET.SubElement(xml, "equality")
    ET.SubElement(equalities, "weld", name="demo_pelvis_fixture", body1="pelvis",
                  solref=".004 1", solimp=".9999 .9999 .001", torquescale=".2")
    xml.set("model", f"{path.stem} | I36 angle demo (rad)")
    # A fixed-base inspection fixture: retain self-contacts but no gravity or floor loading.
    xml.find("option").set("gravity", "0 0 0")
    floor = xml.find("./worldbody/geom[@name='floor']")
    if floor is not None:
        floor.set("contype", "0")
        floor.set("conaffinity", "0")

    actuators = xml.find("actuator")
    if actuators is None or source.nu != 12 or len(actuators) != 12:
        raise ValueError("Expected twelve I36 effort actuators")
    hinges = {}
    for i in range(1, source.njnt):
        joint = source.joint(i)
        if joint.type[0] != mj.mjtJoint.mjJNT_HINGE or not joint.limited[0]:
            raise ValueError(f"Expected a limited hinge: {joint.name}")
        hinges[joint.name] = joint

    by_actuator = {}
    for i, motor in enumerate(actuators):
        joint = hinges.get(motor.get("joint"))
        effort = source.actuator(i)
        if (motor.tag != "motor" or joint is None or not effort.ctrllimited[0]
                or effort.name != motor.get("name") or effort.trnid[0] != joint.id
                or joint.name in by_actuator
                or not np.array_equal(effort.gear, [1, 0, 0, 0, 0, 0])):
            raise ValueError(f"Unexpected I36 effort actuator: {motor.attrib}")
        by_actuator[joint.name] = i
        motor.tag = "position"
        motor.attrib.clear()
        motor.attrib.update(name=effort.name, joint=joint.name, gear="1", kp="35", kv="3",
                            ctrllimited="true", ctrlrange=" ".join(map(str, joint.range)),
                            forcelimited="true", forcerange=" ".join(map(str, effort.ctrlrange)))

    indices = {"left": 0, "right": 0}
    labels = []
    for joint in hinges.values():
        side, axis = joint.name.split("_", 1)
        indices[side] += 1
        servo = f"{side[0].upper()}{indices[side]}"
        parent_id = source.body_parentid[joint.bodyid[0]]
        parent = xml.find(f".//body[@name='{source.body(parent_id).name}']")
        housing = parent.find(f"geom[@name='motor_{servo}']")
        if housing is None:
            raise ValueError(f"Expected housing motor_{servo} on the parent of {joint.name}")
        # Keep the label attached to the upstream servo housing, not the driven link.
        pos = np.fromstring(housing.get("pos", "0 0 0"), sep=" ")
        pos += [-0.018, 0.019 if side == "left" else -0.019, 0.006]
        axis = axis.replace("_", " ").upper()
        label = f"{servo} {axis} J{joint.id}/A{by_actuator[joint.name]}"
        ET.SubElement(parent, "site", name=label, pos=" ".join(map(str, pos)), type="sphere",
                      group=str(LABEL_GROUP), size=".0025",
                      rgba=".25 .79 1 1" if side == "left" else "1 .65 .17 1")
        labels.append((joint.name, by_actuator[joint.name], f"motor_{servo}", label))

    model = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return source, model, data, labels


def configure_view(camera, options):
    camera.lookat[:] = [-0.02, 0, 0.26]
    camera.distance = 1.03
    camera.azimuth = 155
    camera.elevation = -15
    options.label = mj.mjtLabel.mjLABEL_SITE
    options.sitegroup[:] = 0
    options.sitegroup[LABEL_GROUP] = 1
    options.flags[mj.mjtVisFlag.mjVIS_CONTACTPOINT] = 0


def check_demo(source, model, data, labels):
    pelvis = model.body("pelvis").id
    root = model.joint("root")
    fixture = model.equality("demo_pelvis_fixture")
    if (model.nq != source.nq or model.nv != source.nv or model.nu != 12
            or model.njnt != 13 or len(labels) != 12 or root.id != 0
            or root.type[0] != mj.mjtJoint.mjJNT_FREE or root.bodyid[0] != pelvis
            or fixture.type[0] != mj.mjtEq.mjEQ_WELD or not fixture.active0[0]
            or fixture.obj1id[0] != pelvis or fixture.obj2id[0] != 0):
        raise ValueError("Expected twelve position controls with original IDs and a pelvis-to-world weld")
    root_at_start = data.xpos[pelvis].copy()
    orientation_at_start = data.xquat[pelvis].copy()
    for joint_name, aid, housing, label in labels:
        joint = model.joint(joint_name)
        actuator = model.actuator(aid)
        np.testing.assert_array_equal(joint.range, source.joint(joint_name).range)
        np.testing.assert_array_equal(actuator.ctrlrange, joint.range)
        np.testing.assert_array_equal(actuator.forcerange, source.actuator(aid).ctrlrange)
        assert joint.id == source.joint(joint_name).id and actuator.name == source.actuator(aid).name
        assert actuator.trnid[0] == joint.id and actuator.forcelimited[0] and actuator.ctrllimited[0]
        assert model.site(label).bodyid[0] == model.geom(housing).bodyid[0]
        assert label.endswith(f"J{joint.id}/A{actuator.id}")
        print(f"  {label:29s} {joint_name:23s} [{joint.range[0]:+.6f}, {joint.range[1]:+.6f}] rad")

    # Check the actual labels emitted by MuJoCo’s native scene builder (without OpenGL).
    camera, options = mj.MjvCamera(), mj.MjvOption()
    configure_view(camera, options)
    scene = mj.MjvScene(model, maxgeom=512)
    mj.mjv_updateScene(model, data, options, None, camera, mj.mjtCatBit.mjCAT_ALL, scene)
    assert sorted(g.label for g in scene.geoms[:scene.ngeom] if g.label) == sorted(row[3] for row in labels)

    max_error = max_translation = max_rotation = 0.0
    rotation = np.zeros(3)
    for name, actuator, *_ in labels:
        joint = model.joint(name)
        adr, body = joint.qposadr[0], joint.bodyid[0]
        goal = min(0.06, float(joint.range[1]) * 0.5)
        mj.mj_resetData(model, data)
        mj.mj_forward(model, data)
        initial = data.xmat[body].copy()
        # Joint sliders write qpos; kinematics responds without stepping.
        data.qpos[adr] = goal
        mj.mj_forward(model, data)
        assert data.time == 0 and np.linalg.norm(data.xmat[body] - initial) > 0.001, name
        # Control sliders write ctrl; the position actuator tracks when running.
        mj.mj_resetData(model, data)
        data.ctrl[actuator] = goal
        for _ in range(150):
            mj.mj_step(model, data, nstep=10)
            translation = np.linalg.norm(data.xpos[pelvis] - root_at_start)
            mj.mju_subQuat(rotation, data.xquat[pelvis], orientation_at_start)
            max_translation = max(max_translation, translation)
            max_rotation = max(max_rotation, np.linalg.norm(rotation))
        np.testing.assert_allclose(data.qpos[adr], goal, atol=0.002, rtol=0, err_msg=name)
        max_error = max(max_error, abs(data.qpos[adr] - goal))
    assert max_translation < 0.0001 and max_rotation < 0.001, (max_translation, max_rotation)
    print(f"PASS: 12 servo-only labels, paused qpos and position targets; max error {max_error:.6f} rad")
    print(f"Pelvis weld: peak drift {max_translation * 1000:.6f} mm, {np.rad2deg(max_rotation):.6f} deg")


def launch_native(model, data):
    from mujoco import viewer

    # Public launch() is active but cannot accept an initial mjvOption. Configure options
    # when 3.11 constructs the viewer, leaving the native UI and simulation loop intact.
    # Simulate.run is read-only in the shipped bindings; use the native Space key to pause.
    factory = getattr(viewer, "_Simulate", None)
    stock_reload = getattr(viewer, "_reload", None)
    if factory is None or not hasattr(factory, "run") or stock_reload is None:
        raise RuntimeError("Expected MuJoCo’s 3.11-style active viewer bridge")
    view_state = None

    def configured(camera, options, perturb, user_scene, active, key_callback):
        nonlocal view_state
        view_state = camera, options
        return factory(camera, options, perturb, user_scene, active, key_callback)

    def reconfigure(simulate, loader, notify_loaded=None):
        loaded = stock_reload(simulate, loader, notify_loaded)
        if loaded is not None and loaded[0] is model and view_state is not None:
            # Native model load resets the camera and MjvOption; apply after it returns.
            with simulate.lock():
                configure_view(*view_state)
        return loaded

    viewer._Simulate = configured
    viewer._reload = reconfigure
    try:
        viewer.launch(model, data, show_left_ui=True, show_right_ui=True)
    finally:
        viewer._reload = stock_reload
        viewer._Simulate = factory


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL,
                        help="generated I36 MJCF path (default: thubo_i36_ypr.xml)")
    parser.add_argument("--check", action="store_true",
                        help="validate the demo model, labels and motion without opening a window")
    args = parser.parse_args()
    path = args.model.expanduser().resolve()
    if not path.is_file():
        parser.error(f"I36 MJCF not found: {path}; build it or supply --model PATH")
    source, model, data, labels = build_demo(path)
    if args.check:
        print(f"Checking {path.name} with MuJoCo {mj.__version__}")
        check_demo(source, model, data, labels)
    else:
        print("Press Space to pause; open right panel > Joint to pose in radians (Alt+J).", flush=True)
        print("For position targets in radians: right panel > Control (Alt+C), while running.", flush=True)
        print("Shift+Tab toggles the right panel; J/A match source joint/actuator IDs.", flush=True)
        launch_native(model, data)


if __name__ == "__main__":
    main()
