#!/usr/bin/env python3
"""Audit sampled THUBO visual-surface clearance (MuJoCo FK + FCL triangle BVHs).

Run from any directory. Requires mujoco, numpy, trimesh, and python-fcl.
This is not a continuous or solid-volume collision certificate. See report notes.
"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass, field
from itertools import combinations, product
import math
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
COMMON = tuple(sorted(f"{side}_{joint}" for side in ("left", "right") for joint in (
    "hip_yaw", "hip_pitch", "knee_pitch", "ankle_pitch", "ankle_roll",
)))
EXTRA_HIP_AXES = ("hip_roll", "hip_distal_yaw")
FRAME = re.compile(r"([LR])([1-6])_(?:frame|integrated_frame)\Z")
MOTOR = re.compile(r"motor_([LR])([1-6])\Z")
PAD_M = 1e-9  # Conservative broadphase buffer, not a clearance threshold.


@dataclass
class Geometry:
    name: str
    geom_id: int
    body: int
    side: str | None
    mesh: object
    center: object
    half: object


@dataclass
class Pair:
    a: int
    b: int
    group: str
    intent: str | None
    moving: tuple[int, ...]
    hits: dict = field(default_factory=dict)
    distances: dict = field(default_factory=dict)


@dataclass
class Stats:
    hits: Counter = field(default_factory=Counter)
    first_hits: dict = field(default_factory=dict)
    hit_poses: int = 0
    peak: tuple = (0, None)
    gap: tuple = (math.inf, None, None)


def quat_matrix(quat):
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def nominal_interface(a, b):
    """Label exact interfaces for review, never suppress their triangles or hits."""
    for motor, other in ((a, b), (b, a)):
        match = MOTOR.fullmatch(motor.name)
        if match is None:
            continue
        side, index_text = match.groups()
        index = int(index_text)
        frame = FRAME.fullmatch(other.name)
        if frame and frame[1] == side:
            if int(frame[2]) == index:
                return "nominal output mount"
            if int(frame[2]) == index - 1:
                return "nominal housing mount"
        if index == 1 and other.name in {"P0_I30", "I36_chassis"}:
            return "nominal pelvis housing mount"
    return None


class Audit:
    def __init__(self, model, xml_path, joint_names):
        self.model = model
        self.data = mujoco.MjData(model)
        self.joint_names = joint_names
        self.joint_ids = [model.joint(name).id for name in joint_names]
        self.qadr = model.jnt_qposadr[self.joint_ids]
        self.invalid_distances = set()
        self.cache = {}
        self.collision_request = fcl.CollisionRequest(num_max_contacts=1)
        self.distance_request = fcl.DistanceRequest(enable_signed_distance=False)
        self.geometry = self.load_geometry(xml_path)
        self.pairs = self.make_pairs()
        self.a = np.array([p.a for p in self.pairs])
        self.b = np.array([p.b for p in self.pairs])
        self.centers = np.array([g.center for g in self.geometry])
        self.halves = np.array([g.half for g in self.geometry])
        self.geom_ids = [g.geom_id for g in self.geometry]
        self.groups = {}
        for i, pair in enumerate(self.pairs):
            self.groups.setdefault(pair.group, []).append(i)

    def load_geometry(self, xml_path):
        model = self.model
        root = ET.parse(xml_path).getroot()
        if root.findall(".//include"):
            raise ValueError("included MJCF visual assets are not supported")
        compiler = root.find("compiler")
        meshdir = compiler.get("meshdir", compiler.get("assetdir", "")) if compiler is not None else ""
        assets = {mesh.get("name", Path(mesh.get("file", "")).stem): mesh
                  for mesh in root.findall("./asset/mesh")}
        visual = {node.get("name") for node in root.findall("./worldbody//geom")
                  if node.get("class") == "vis"}
        if None in visual:
            raise ValueError("name all visual geoms before auditing")
        seen = set()
        meshes = {}
        output = []
        for name in sorted(visual):
            geom_id = model.geom(name).id
            body = int(model.geom_bodyid[geom_id])
            body_name = model.body(body).name
            motor = MOTOR.fullmatch(name)
            if motor:
                side = motor[1]
            elif body_name.startswith(("left_", "right_")):
                side = body_name[0].upper()
            elif body_name == "pelvis":
                side = None
            else:
                raise ValueError(f"cannot classify visual geom {name!r} on {body_name!r}")
            kind = model.geom_type[geom_id]
            if kind == mujoco.mjtGeom.mjGEOM_MESH:
                mesh_id = int(model.geom_dataid[geom_id])
                if mesh_id not in meshes:
                    asset = assets[model.mesh(mesh_id).name]
                    filename = xml_path.parent / meshdir / asset.attrib["file"]
                    if filename.suffix.lower() != ".stl" or {"refpos", "refquat"} & asset.attrib.keys():
                        raise ValueError(f"only file-backed STL assets without refpos/refquat are supported: {filename}")
                    scale = np.fromstring(asset.get("scale", "1 1 1"), sep=" ")
                    if scale.shape != (3,) or np.any(scale <= 0):
                        raise ValueError(f"expected three positive mesh scales: {filename}")
                    # Keep the original triangle list; merge identical/sufficiently close STL
                    # vertex coordinates only in the separate topology diagnostic.
                    raw = trimesh.load_mesh(filename, file_type="stl", process=False)
                    topology = raw.copy()
                    topology.merge_vertices()
                    print(f"  {filename.name}: {len(raw.faces):,} triangles, "
                          f"watertight={topology.is_watertight}, oriented_volume={topology.is_volume}")
                    # MuJoCo geom_xpos/xmat include the compiler mesh recentering/rotation.
                    # Undo it on STL vertices before applying the compiled geom transform.
                    rotation = quat_matrix(model.mesh_quat[mesh_id])
                    vertices = (raw.vertices * scale - model.mesh_pos[mesh_id]) @ rotation
                    meshes[mesh_id] = build_mesh(vertices, raw.faces)
                mesh, center, half = meshes[mesh_id]
            elif kind == mujoco.mjtGeom.mjGEOM_BOX and motor:
                raw = trimesh.creation.box(extents=2 * model.geom_size[geom_id])
                mesh, center, half = build_mesh(raw.vertices, raw.faces)
                print(f"  {name}: visual box proxy (no STL in model)")
            else:
                raise ValueError(f"unsupported visual geom type for {name!r}: {kind}")
            output.append(Geometry(name, geom_id, body, side, mesh, center, half))
            seen.add(name)
        for side in "LR":
            expected = {f"motor_{side}{i}" for i in range(1, 7)}
            brackets = {f"{side}{i}_frame" for i in range(1, 6)} | {f"{side}6_integrated_frame"}
            if missing := (expected | brackets) - seen:
                raise ValueError(f"missing expected visual geoms: {sorted(missing)}")
        if not any(g.side is None for g in output):
            raise ValueError("no chassis/pelvis visual geoms found")
        return output

    def make_pairs(self):
        parents = self.model.body_parentid

        def ancestors(body):
            path = set()
            while body:
                path.add(body)
                body = int(parents[body])
            return path

        paths = [ancestors(g.body) for g in self.geometry]
        pairs = []
        for i, j in combinations(range(len(self.geometry)), 2):
            a, b = self.geometry[i], self.geometry[j]
            if a.side is None and b.side is None:
                continue  # Fixed torso assembly internals are outside this audit.
            intent = nominal_interface(a, b)
            if intent:
                group = f"interface: {intent}"
            elif a.side is None or b.side is None:
                group = f"torso: {(a if a.side is None else b).name}"
            elif a.side != b.side:
                group = "inter-leg"
            elif a.body == b.body:
                group = "same-leg same body"
            elif parents[a.body] == b.body or parents[b.body] == a.body:
                group = "same-leg adjacent"
            else:
                group = "same-leg nonadjacent"
            moving = tuple(k for k, joint_id in enumerate(self.joint_ids)
                           if int(self.model.jnt_bodyid[joint_id]) in paths[i] ^ paths[j])
            pairs.append(Pair(i, j, group, intent, moving))
        return pairs

    def pair_name(self, i):
        pair = self.pairs[i]
        return f"{self.geometry[pair.a].name} / {self.geometry[pair.b].name}"

    def pose_geometry(self, q):
        self.data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.data)
        pos = self.data.geom_xpos[self.geom_ids]
        rot = self.data.geom_xmat[self.geom_ids].reshape(-1, 3, 3)
        centers = pos + (rot @ self.centers[..., None])[..., 0]
        halves = (np.abs(rot) @ self.halves[..., None])[..., 0] + PAD_M
        sep = np.abs(centers[self.a] - centers[self.b]) - halves[self.a] - halves[self.b]
        lower_bound = np.linalg.norm(np.maximum(sep, 0), axis=1)
        return pos, rot, lower_bound

    def objects(self, pair, pos, rot):
        a, b = pair.a, pair.b
        # Relative frame avoids conditioning loss from an arbitrary root pose.
        transform = fcl.Transform(rot[a].T @ rot[b], rot[a].T @ (pos[b] - pos[a]))
        return (fcl.CollisionObject(self.geometry[a].mesh),
                fcl.CollisionObject(self.geometry[b].mesh, transform))

    @staticmethod
    def relative_key(pair, q):
        return tuple(q[k] for k in pair.moving)

    def query_hits(self, q, pos, rot, lower_bound):
        if q in self.cache:
            return self.cache[q]
        hit = set()
        for i in np.flatnonzero(lower_bound == 0):
            pair = self.pairs[i]
            key = self.relative_key(pair, q)
            if key not in pair.hits:
                a, b = self.objects(pair, pos, rot)
                pair.hits[key] = fcl.collide(a, b, self.collision_request, fcl.CollisionResult()) > 0
            if pair.hits[key]:
                hit.add(int(i))
        self.cache[q] = hit
        return hit

    def update_gaps(self, stats, group, indices, q, hit, pos, rot, lower_bound):
        best = stats[group].gap[0]
        for i in sorted(indices, key=lower_bound.__getitem__):
            if lower_bound[i] >= best:
                break  # BVH distance cannot improve the best exact gap in this group.
            if i in hit:
                continue
            pair = self.pairs[i]
            key = self.relative_key(pair, q)
            if key not in pair.distances:
                a, b = self.objects(pair, pos, rot)
                d = fcl.distance(a, b, self.distance_request, fcl.DistanceResult())
                if not math.isfinite(d) or d < 0:
                    self.invalid_distances.add(i)
                    d = math.inf
                pair.distances[key] = d
            if pair.distances[key] < best:
                best = pair.distances[key]
                stats[group].gap = (best, i, q)

    def sample_suite(self, rows):
        stats = {group: Stats() for group in self.groups}
        overall = Stats()
        for q in rows:
            pos, rot, lower_bound = self.pose_geometry(q)
            hit = self.query_hits(q, pos, rot, lower_bound)
            per_group = {}
            for i in sorted(hit):
                per_group.setdefault(self.pairs[i].group, []).append(i)
            for group, indices in per_group.items():
                update_hits(stats[group], indices, q)
            active = [i for i in sorted(hit) if not self.pairs[i].intent]
            if active:
                update_hits(overall, active, q)
            for group, indices in self.groups.items():
                self.update_gaps(stats, group, indices, q, hit, pos, rot, lower_bound)
        overall.gap = min((s.gap for name, s in stats.items() if not name.startswith("interface:")),
                          key=lambda gap: gap[0])
        return stats, overall

    def fmt_pose(self, q):
        if q is None:
            return "n/a"
        return ", ".join(f"{name}={math.degrees(value):+.6f}"
                         for name, value in zip(self.joint_names, q) if value) or "all zero"

    def fmt_gap(self, gap):
        distance, index, q = gap
        if index is None:
            return "none reported"
        return f"{distance * 1000:.6f} mm ({self.pair_name(index)}; {self.fmt_pose(q)})"

    def print_hits(self, stat, top):
        for index, count in sorted(stat.hits.items(), key=lambda item: (-item[1], item[0]))[:top]:
            print(f"      {count} × {self.pair_name(index)}; first pose: "
                  f"{self.fmt_pose(stat.first_hits[index])}")


def update_hits(stats, hits, q):
    stats.hits.update(hits)
    for i in hits:
        stats.first_hits.setdefault(i, q)
    stats.hit_poses += 1
    if len(hits) > stats.peak[0]:
        stats.peak = (len(hits), q)


def build_mesh(vertices, faces):
    vertices = np.ascontiguousarray(vertices, dtype=np.float64)
    faces = np.ascontiguousarray(faces, dtype=np.int32)
    mesh = fcl.BVHModel()
    mesh.beginModel(len(faces), len(vertices))
    mesh.addSubModel(vertices, faces)
    mesh.endModel()
    lo, hi = vertices.min(axis=0), vertices.max(axis=0)
    return mesh, (lo + hi) * 0.5, (hi - lo) * 0.5


def model_bounds(name, model):
    actual = {model.joint(i).name for i in range(model.njnt)
              if model.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE}
    extras = actual.difference(COMMON)
    candidates = ({f"left_{axis}", f"right_{axis}"} for axis in EXTRA_HIP_AXES)
    if not set(COMMON).issubset(actual) or not any(extras == pair for pair in candidates):
        raise ValueError(f"unexpected {name} joint set (missing {sorted(set(COMMON) - actual)}, "
                         f"additional hinges {sorted(extras)})")
    joints = tuple(sorted(actual))
    ranges = {}
    for joint in joints:
        i = model.joint(joint).id
        low, high = model.jnt_range[i]
        if (model.jnt_type[i] != mujoco.mjtJoint.mjJNT_HINGE or not model.jnt_limited[i]
                or not math.isfinite(low) or not math.isfinite(high) or not low <= 0 <= high or low >= high):
            raise ValueError(f"expected a limited hinge enclosing zero: {joint}")
        ranges[joint] = (float(low), float(high))
    return joints, ranges


def common_bounds(models):
    return {joint: (max(model[3][joint][0] for model in models.values()),
                    min(model[3][joint][1] for model in models.values())) for joint in COMMON}


def pose_suites(joints, ranges, shared, args):
    zero = (0.,) * len(joints)
    yield "zero", [zero]
    for i, joint in enumerate(joints):
        values = np.linspace(*ranges[joint], num=args.sweep_steps)
        # De-duplicate zero after eliminating arithmetic noise in symmetric ranges.
        values[np.abs(values) < 1e-15] = 0
        rows = [zero[:i] + (float(value),) + zero[i + 1:] for value in sorted({0., *values})]
        yield f"sweep {joint}", rows
    proximal = [i for i, name in enumerate(joints) if "hip_yaw" in name or
                "hip_roll" in name or "hip_distal_yaw" in name]
    corners = []
    for signs in product((0, 1), repeat=len(proximal)):
        row = list(zero)
        for i, sign in zip(proximal, signs):
            row[i] = ranges[joints[i]][sign]
        corners.append(tuple(row))
    for left, right in product((0, 1), repeat=2):
        corners.append(tuple(ranges[name][left if name.startswith("left") else right] for name in joints))
    yield "coupled range corners (native)", list(dict.fromkeys(corners))
    if args.samples:
        # PCG64 and sorted joint names: the same angles are used on the shared joints.
        for label, limits, seed in (("coupled uniform (shared angles, alternate axes zero)", shared, args.seed),
                                     ("coupled uniform (native all-joint ranges)", ranges, args.seed + 1)):
            low, high = zip(*(limits.get(name, (0., 0.)) for name in joints))
            rng = np.random.Generator(np.random.PCG64(seed))
            rows = [tuple(row) for row in rng.uniform(low, high, size=(args.samples, len(joints)))]
            # Generate shared angles in COMMON order, independent of alternate axis position.
            if limits is shared:
                rng = np.random.Generator(np.random.PCG64(seed))
                low, high = zip(*(shared[name] for name in COMMON))
                rows = [tuple(angles.get(name, 0.) for name in joints)
                        for row in rng.uniform(low, high, size=(args.samples, len(COMMON)))
                        for angles in [dict(zip(COMMON, row))]]
            yield label, rows


def audit_model(name, model, path, joints, ranges, shared, args):
    print(f"\n=== {name}: {path} ===", flush=True)
    print("Visual geometry (topology flags are diagnostics, not solid validation):")
    audit = Audit(model, path, joints)
    print(f"Comparing {len(audit.pairs)} pairs of {len(audit.geometry)} visual parts; "
          "fixed torso-vs-torso internals and invisible simulation envelopes/floor are outside scope.")
    print("Joint bounds deg: " + ", ".join(
        f"{joint}=[{math.degrees(a):.6f}, {math.degrees(b):.6f}]"
        for joint, (a, b) in ranges.items()))
    seen_poses = {}
    for label, rows in pose_suites(joints, ranges, shared, args):
        seen_poses.update(dict.fromkeys(rows))
        stats, overall = audit.sample_suite(rows)
        interface_poses = sum(any(audit.pairs[i].intent for i in audit.cache[q]) for q in rows)
        interface_hits = sum(sum(s.hits.values()) for group, s in stats.items() if group.startswith("interface:"))
        peak, q = overall.peak
        print(f"  {label} ({len(rows)} poses): non-interface hits {overall.hit_poses}/{len(rows)} poses, "
              f"{sum(overall.hits.values())} pair-poses, {len(overall.hits)} distinct pairs; "
              f"interface hits {interface_poses}/{len(rows)} poses, {interface_hits} pair-poses", flush=True)
        if peak:
            active = sorted(i for i in audit.cache[q] if not audit.pairs[i].intent)
            print(f"    peak {peak} non-interface pairs at {audit.fmt_pose(q)}: "
                  + "; ".join(audit.pair_name(i) for i in active[:args.top]))
        print(f"    closest non-interface no-hit gap: {audit.fmt_gap(overall.gap)}")
        if label == "zero":
            for group, s in sorted(stats.items()):
                print(f"    {group}: {len(s.hits)}/{len(audit.groups[group])} pairs hit; "
                      f"closest no-hit gap {audit.fmt_gap(s.gap)}")
                audit.print_hits(s, len(s.hits))
    stats, overall = audit.sample_suite(seen_poses)
    print(f"  Overall ({len(seen_poses)} distinct poses): "
          f"non-interface hits at {overall.hit_poses} poses, {sum(overall.hits.values())} pair-poses.")
    for group, s in sorted(stats.items()):
        print(f"    {group}: {len(s.hits)}/{len(audit.groups[group])} distinct pairs hit at "
              f"{s.hit_poses} poses ({sum(s.hits.values())} pair-poses); "
              f"closest no-hit gap {audit.fmt_gap(s.gap)}")
        if s.peak[0]:
            print(f"      peak {s.peak[0]} simultaneous pairs at {audit.fmt_pose(s.peak[1])}")
        audit.print_hits(s, args.top)
    if audit.invalid_distances:
        print("  WARNING: FCL returned an invalid distance after no hit for "
              f"{len(audit.invalid_distances)} pairs: "
              + "; ".join(audit.pair_name(i) for i in sorted(audit.invalid_distances)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, default=HERE / "baseline.xml")
    parser.add_argument("--candidate", type=Path, default=HERE / "thubo_i36_ypy.xml")
    parser.add_argument("--only", choices=("baseline", "candidate"))
    parser.add_argument("--sweep-steps", type=int, default=9, help="evenly spaced per joint, plus zero (default: %(default)s)")
    parser.add_argument("--samples", type=int, default=96, help="uniform draws per coupled suite (default: %(default)s)")
    parser.add_argument("--seed", type=int, default=36, help="shared PCG64 seed; native uses seed+1 (default: %(default)s)")
    parser.add_argument("--top", type=int, default=8, help="max pairs listed per nonzero summary (default: %(default)s)")
    args = parser.parse_args()
    if args.sweep_steps < 2 or min(args.samples, args.seed, args.top) < 0:
        parser.error("--sweep-steps must be >= 2; --samples, --seed and --top must be >= 0")
    global fcl, mujoco, np, trimesh
    try:
        import fcl
        import mujoco
        import numpy as np
        import trimesh
    except ImportError as exc:
        parser.exit(2, f"Missing Python dependency ({exc}); install mujoco numpy trimesh python-fcl.\n")
    print("FCL triangle-surface audit; no signed solid penetration depths are inferred.")
    print("A hit means triangle surfaces meet/intersect (may be touching or crossing). A no-hit gap is",
          "unsigned surface separation, NOT a guarantee of disjoint solids: full containment can be",
          "missed and holes/open STL shells (including the motor) do not define reliable interiors.")
    print("Nominal motor mounts are exact named pairs kept in separate groups; a hit even there is not",
          "a validation of intended fit. Sampling is discrete, not a swept-volume or joint-limit proof.")
    print("Poses are degrees, unlisted joints zero, root fixed to MJCF default; worst hit pose means",
          "most simultaneous surface-hit pairs (first if tied), not greatest penetration.")
    print(f"Settings: sweep_steps={args.sweep_steps}, samples={args.samples}, seed={args.seed}; "
          f"mujoco={mujoco.__version__}, fcl={fcl.__version__}, trimesh={trimesh.__version__}, numpy={np.__version__}")
    models = {}
    try:
        for name in ((args.only,) if args.only else ("baseline", "candidate")):
            path = getattr(args, name).resolve(strict=True)
            model = mujoco.MjModel.from_xml_path(str(path))
            models[name] = (model, path, *model_bounds(name, model))
        shared = common_bounds(models)
        if args.only:
            print("One-model mode: the shared-angle suite uses that model’s common-axis limits.")
        for name, (model, path, joints, bounds) in models.items():
            audit_model(name, model, path, joints, bounds, shared, args)
    except (OSError, ValueError, KeyError, ET.ParseError) as exc:
        print(f"Audit failed: {exc}", file=sys.stderr)
        return 2
    return 0  # Surface hits are findings, not an execution failure.


if __name__ == "__main__":
    raise SystemExit(main())
