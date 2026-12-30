#!/usr/bin/env python3
"""Screen the as-exported I36 bracket STLs; this is not a structural analysis."""
from __future__ import annotations

import argparse
import hashlib
import importlib.metadata as metadata
import itertools
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from shapely.geometry import Point

ROOT = Path(__file__).resolve().parent
PARTS = tuple(f"{side}{n}" for side in "LR" for n in (1, 2, 3))
AXES = "XYZ"
VERSIONS = ("numpy", "trimesh", "scipy", "shapely", "rtree", "tetgen")
RAY_TOL = 1e-5  # mm; only coalesce coincident triangle/edge hits
TET_STEINER = 15_000
TET_TIMEOUT_S = 90


def mesh_path(part):
    return ROOT / "meshes" / f"{part}_ypy.stl"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def loaded(path):
    # Default trimesh processing welds coincident STL triangle vertices.
    mesh = trimesh.load_mesh(path)
    if not mesh.is_volume:
        raise ValueError(f"Cannot screen a non-oriented solid: {path}")
    return mesh


def normalize_side(mesh, side):
    if side == "R":
        mesh = mesh.copy()
        mesh.apply_transform(np.diag([1., -1., 1., 1.]))
    return mesh


def material_intervals(mesh, locations, axis):
    """Sorted outside-to-outside ray crossings paired by parity; None if ambiguous."""
    origins = np.asarray(locations, dtype=float).copy()
    origins[:, axis] = mesh.bounds[0, axis] - 1.
    direction = np.eye(3)[axis]
    xyz, ray_ids, _ = mesh.ray.intersects_location(
        origins, np.tile(direction, (len(origins), 1)), multiple_hits=True)
    result = []
    for i in range(len(origins)):
        crossings = np.sort(xyz[ray_ids == i, axis])
        crossings = crossings[np.r_[True, np.diff(crossings) > RAY_TOL]] if len(crossings) else crossings
        result.append(crossings.reshape(-1, 2) if len(crossings) % 2 == 0 else None)
    return result


def relief(mesh, original, side):
    # Orient the original first bracket like build_candidate.py. All probes lie
    # above its separate z=-79 trim, so the original need not be cut here.
    sign = 1 if side == "L" else -1
    rotate = [[0., -sign, 0., 0.], [sign, 0., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]]
    original.apply_transform(np.asarray(rotate))
    original = normalize_side(original, side)
    patches = (
        ("relief cap above Z=22.3", 2, (5.183, 6.183, 22.4), (range(-4, 5), range(-4, 5))),
        ("horn-side edge", 1, (0.183, 8.777, 25.183), (range(-2, 3), range(-4, 5))),
        ("negative-X relief edge", 0, (-18.196, -13.817, -24.817), (range(-2, 3), range(-4, 5))),
    )
    results = []
    for name, axis, seed, steps in patches:
        directions = [np.eye(3)[i] for i in range(3) if i != axis]
        grid = np.array([seed + .25 * (i * directions[0] + j * directions[1])
                         for i, j in itertools.product(*steps)])
        rows = []
        for xyz, old, new in zip(grid, material_intervals(original, grid, axis),
                                 material_intervals(mesh, grid, axis)):
            row = {"anchor_mm": xyz.tolist(), "status": "ambiguous crossings"}
            rows.append(row)
            if old is None or new is None:
                continue
            old_hit = [v for v in old if v[0] < xyz[axis] < v[1]]
            new_hit = [v for v in new if v[0] < xyz[axis] < v[1]]
            if not old_hit or not new_hit:
                row["status"] = "anchor outside original or residual material"
                continue
            lo0, hi0 = old_hit[0]
            lo, hi = new_hit[0]
            shortened = lo >= lo0-1e-4 and hi <= hi0+1e-4 and (hi-lo) < (hi0-lo0)-1e-3
            row.update(status="shortened" if shortened else "not verified shortened",
                       original_interval_mm=[lo0, hi0], final_interval_mm=[lo, hi],
                       original_chord_mm=hi0-lo0, final_chord_mm=hi-lo)
        selected = [r for r in rows if r["status"] == "shortened"]
        witness = next(r for r in rows if r["anchor_mm"] == list(seed))
        results.append(dict(name=name, direction=AXES[axis], spacing_mm=.25,
                            n_shortened=len(selected), n_total=len(rows), witness=witness,
                            min_shortened=min(selected, key=lambda r: r["final_chord_mm"], default=None),
                            max_shortened=max(selected, key=lambda r: r["final_chord_mm"], default=None),
                            rays=rows))
    return results


def sections(mesh, stage):
    # Station locations derive from the pad centerlines in build_candidate.py;
    # all section data are measured on the final STL, not on the pad primitives.
    if stage == 2:
        series = [
            ("upper/at horn", (16, 30, -38), (43, 30, -53), (0, .15, .25, .5, .8)),
            ("lower/at housing", (43, 30, -53), (22, 16, -100), (.2, .5, .75, .85, .90)),
        ]
        span_axis = np.array([0., 1., 0.])
    else:
        series = [(f"arm X={x:+d}", (x, 46, -11), (x, 7, -65), (0, .05, .1, .5, .85, .90, .95, 1))
                  for x in (-12, 12)]
        span_axis = np.array([1., 0., 0.])
    results = []
    for name, a, b, stations in series:
        d = np.subtract(b, a)
        normal = d / np.linalg.norm(d)
        u = span_axis - np.dot(span_axis, normal) * normal
        u /= np.linalg.norm(u)
        v = np.cross(normal, u)
        for t in stations:
            xyz = a + t * d
            row = dict(series=name, fraction=t, origin_mm=xyz.tolist(), normal=normal.tolist(),
                       U=u.tolist(), V=v.tolist())
            results.append(row)
            section = mesh.section(plane_normal=normal, plane_origin=xyz)
            if section is None or not section.is_closed:
                row["status"] = "missing or open section"
                continue
            flat, transform = section.to_2D()
            center = Point(trimesh.transform_points([xyz], np.linalg.inv(transform))[0, :2])
            polygons = flat.polygons_full
            selected = [p for p in polygons if p.is_valid and p.covers(center)]
            if len(selected) != 1:
                row["status"] = "no unique valid polygon at centerline point"
                continue
            polygon = selected[0]
            xy = np.asarray(polygon.exterior.coords)
            xyz_loop = trimesh.transform_points(np.c_[xy, np.zeros(len(xy))], transform)
            spans = np.ptp((xyz_loop - xyz) @ np.stack([u, v]).T, axis=0)
            row.update(status="measured", area_mm2=polygon.area, spans_mm=spans.tolist(),
                       total_components_on_plane=len(polygons), holes_in_component=len(polygon.interiors))
            if stage == 3:
                other_xyz = xyz * [-1., 1., 1.]
                other_xy = trimesh.transform_points([other_xyz], np.linalg.inv(transform))[0, :2]
                row["shared_with_other_arm"] = bool(polygon.covers(Point(other_xy)))
    return results


def tetra_worker(part):
    import tetgen

    mesh = loaded(mesh_path(part))
    nodes, elements, *_ = tetgen.TetGen(mesh.vertices, mesh.faces).tetrahedralize(
        plc=True, quality=True, order=1, minratio=2., steinerleft=TET_STEINER, quiet=True)
    q = nodes[elements]
    signed = np.linalg.det(q[:, 1:] - q[:, :1]) / 6.
    volumes = np.abs(signed)
    lengths2 = sum(np.sum((q[:, i] - q[:, j])**2, axis=1) for i, j in itertools.combinations(range(4), 2))
    mean_ratio = 12. * (3. * volumes)**(2./3.) / lengths2
    face_map = np.concatenate([elements[:, t] for t in itertools.combinations(range(4), 3)])
    _, face_counts = np.unique(np.sort(face_map, axis=1), axis=0, return_counts=True)
    def summary(a):
        return dict(zip(("min", "p01", "p05", "median", "max"), np.percentile(a, [0, 1, 5, 50, 100]).tolist()))

    result = dict(status="meshed", nodes=len(nodes), tetrahedra=len(elements),
                  nonpositive_signed=int(np.count_nonzero(signed <= 0)),
                  mean_ratio=summary(mean_ratio), mean_ratio_lt_0_10=int(np.count_nonzero(mean_ratio < .10)),
                  tetra_volume_mm3=summary(volumes), tetra_abs_volume_mm3=float(volumes.sum()),
                  volume_delta_pct=float(100 * (volumes.sum()/mesh.volume - 1.)),
                  boundary_faces=int(np.count_nonzero(face_counts == 1)),
                  faces_with_more_than_two_cells=int(np.count_nonzero(face_counts > 2)))
    print("STRUCTURE_PROBE_JSON " + json.dumps(result, allow_nan=False))


def tetra_probe(part):
    # Native mesher failures or hangs must not lose the geometry report.
    try:
        p = subprocess.run([sys.executable, str(Path(__file__).resolve()), "--tet-worker", part],
                           text=True, capture_output=True, timeout=TET_TIMEOUT_S, check=False)
    except subprocess.TimeoutExpired:
        return dict(status="timed out", timeout_s=TET_TIMEOUT_S)
    marker = "STRUCTURE_PROBE_JSON "
    if p.returncode == 0:
        for line in p.stdout.splitlines():
            if line.startswith(marker):
                return json.loads(line[len(marker):])
    return dict(status="failed", returncode=p.returncode, diagnostic=(p.stderr or p.stdout).strip()[-1200:])


def markdown(report):
    lines = [
        "# I36 bracket structural screening", "",
        "**Geometry and tetrahedral mesh feasibility only. Not a strength, print, or deployment release.**", "",
        "Scope: the six as-exported L/R stage 1–3 bracket STLs referenced by the candidate MJCF. "
        "Coordinates and dimensions are in STL millimetres (MJCF scale 0.001 m/mm). R data are reported "
        "in a mirrored measurement frame `(x, -y, z)`; no solid is mirrored for meshing. The JSON records "
        "input SHA-256 identifiers, source-surface statistics, exact stations and individual ray results.", "",
        "## Stage 1 — chassis-relief remnants", "",
        "Material chords are contiguous inside intervals from STL triangle crossings. Each patch samples an "
        "orthogonal 0.25 mm grid and selects the interval containing its fixed depth anchor. A final chord is "
        "counted as shortened only if it lies within, and is shorter than, the same anchored interval of the "
        "rotated unrelieved first frame. Non-selected rays do not imply zero thickness.", "",
        "| Part | Patch | Ray | Witness anchor (mm) | Final interval (mm) | Witness chord, before → after (mm) | Shortened / tested | Shortened chord range (mm) |",
        "|---|---|---|---|---|---|---:|---:|",
    ]
    def fmt(items, digits=3):
        return ", ".join(f"{v:.{digits}f}" for v in items)

    for part, entry in report["brackets"].items():
        for p in entry.get("relief", []):
            w = p["witness"]
            interval = f"[{fmt(w['final_interval_mm'], 5)}]" if "final_interval_mm" in w else "—"
            chord = (f"{w['original_chord_mm']:.5f} → {w['final_chord_mm']:.5f}"
                     if "final_chord_mm" in w else w["status"])
            span = (fmt([p[k]["final_chord_mm"] for k in ("min_shortened", "max_shortened")], 5)
                    if p["n_shortened"] else "—")
            lines.append(f"| {part} | {p['name']} | {p['direction']} | ({fmt(w['anchor_mm'])}) | "
                         f"{interval} | {chord} | {p['n_shortened']}/{p['n_total']} | {span} |")
    lines.extend(["", "The cap patch spans 2 × 2 mm in the X/Y sampling plane. The approximately 0.20 mm "
                  "vertical cap is a repeated local CAD remnant to review, "
                  "not a fabrication thickness target. The horn-side and negative-X measurements can graze a bore "
                  "or a taper; these short chords are not continuous load-bearing thicknesses. Before/after "
                  "figures are collinear material chords, not directly comparable structural ligament sizes.", "",
                  "## Stages 2 and 3 — web roots and arm transitions", "",
                  "Each station plane is normal to its design centerline. Area is that of the **final STL** "
                  "section polygon containing the centerline point, less holes; dimensions are full projected "
                  "spans along orthonormal axes U/V. U is projected local Y for stage 2 and local X for stage 3. "
                  "A shoulder section can merge into the horn or knee/housing and include parent material: the "
                  "larger values there are not root bond areas. Stage-3 arms use coplanar stations for each "
                  "fraction. A shared polygon contains both arm centerline points and is shown twice, not additive.", "",
                  "| Part | Series | Fraction | Center (mm) | Section area (mm²) | U × V span (mm) | Shared polygon |",
                  "|---|---|---:|---|---:|---:|---:|"])
    for part, entry in report["brackets"].items():
        for s in entry.get("sections", []):
            data = (f"{s['area_mm2']:.2f} | {s['spans_mm'][0]:.2f} × {s['spans_mm'][1]:.2f}"
                    if s["status"] == "measured" else f"— | {s['status']}")
            shared = {True: "yes", False: "no", None: "—"}[s.get("shared_with_other_arm")]
            lines.append(f"| {part} | {s['series']} | {s['fraction']:.2f} | ({fmt(s['origin_mm'], 2)}) | "
                         f"{data} | {shared} |")
    lines.extend(["", "## Tetrahedral mesh quality probe", "",
                  "TetGen on the original bracket geometry (coincident STL vertices welded; no smoothing, "
                  "decimation or manual geometric repair). Linear PLC tetrahedralization with quality refinement, "
                  f"minratio=2, Steiner budget {TET_STEINER}, {TET_TIMEOUT_S} s timeout per part, and no specified "
                  "target element size. Volume delta compares summed absolute element volume with the STL signed "
                  "solid volume. Mean ratio `12 (3 V)^(2/3) / Σ(l²)` is 1 for regular tets and approaches 0 "
                  "for degeneracy; `<0.10` is a descriptive diagnostic, not a validation criterion.", "",
                  "| Part | Nodes | Linear tets | Volume delta | Min tet V (mm³) | Quality min / p01 / p05 / median | Quality <0.10 | Nonpositive determinant | >2 cells/face |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|---:|"])
    for part, entry in report["brackets"].items():
        m = entry["tetra_probe"]
        if m["status"] != "meshed":
            lines.append(f"| {part} | {m['status']} | — | — | — | — | — | — | — |")
            continue
        qu = " / ".join(f"{m['mean_ratio'][k]:.4g}" for k in ("min", "p01", "p05", "median"))
        lines.append(f"| {part} | {m['nodes']:,} | {m['tetrahedra']:,} | {m['volume_delta_pct']:+.6f}% | "
                     f"{m['tetra_volume_mm3']['min']:.3g} | {qu} | {m['mean_ratio_lt_0_10']:,} | "
                     f"{m['nonpositive_signed']} | {m['faces_with_more_than_two_cells']} |")
    lines.extend(["", "Successful raw meshing and close volume agreement are feasibility evidence only. They do not "
                  "prove boundary fidelity, local convergence, resolution through a thin wall, or solver suitability. "
                  "Inspect Stage 1 relief slivers and all locations with poor elements; prefer cleanup in native CAD, "
                  "explicit fillets and controlled feature-local sizing before convergence studies.", "",
                  "## What this does not establish", "",
                  "- No volume or shell FEA, trial loading, stress, fatigue, factor of safety, or load rating. "
                  "Loads/load combinations, material and print direction/process, actual section tolerances, bolt/horn "
                  "constraints/contact, and fixtures are not established.",
                  "- Discrete chords and centerline sections do not give the absolute wall minimum, exact notch radius, "
                  "load transfer, or a printable-feature limit. Reported digits locate nominal STL intersections; they "
                  "do not represent fabrication or metrology precision.",
                  "- Before physical use: revisit the relief cap and cut edge in CAD, inspect/fillet the web-to-horn, "
                  "web-to-housing and paired arm transitions without losing clearance, and then rerun clearance, "
                  "mesh convergence with realistic contacts/load cases, and bench verification.", "",
                  "## Reproduce", "",
                  "From this directory run `python check_structure.py --tetra` (writes both reports to `results/`). "
                  "Without `--tetra`, the geometry-only run records tetra meshing as not requested. Use an environment "
                  "with numpy, trimesh, scipy, shapely and rtree, plus optional tetgen for the probe. Package versions used:", "",
                  ", ".join(f"{k}={v}" for k, v in report["versions"].items()), ""])
    return "\n".join(lines)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--tetra", action="store_true", help="run optional isolated TetGen quality probes")
    p.add_argument("--out-dir", type=Path, default=ROOT / "results")
    p.add_argument("--tet-worker", choices=PARTS, help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.tet_worker:
        tetra_worker(args.tet_worker)
        return
    xml = ROOT / "thubo_i36_ypy.xml"
    model = ET.parse(xml).getroot()
    assets = {el.get("name"): el for el in model.findall("./asset/mesh")}
    used = {el.get("mesh") for el in model.iter("geom")}
    versions = {"python": ".".join(map(str, sys.version_info[:3]))}
    for package in VERSIONS:
        try:
            versions[package] = metadata.version(package)
        except metadata.PackageNotFoundError:
            versions[package] = None
    report = dict(model=model.get("model"), model_sha256=digest(xml), versions=versions, brackets={})
    for part in PARTS:
        name = f"{part}_ypy"
        path = mesh_path(part)
        if (name not in used or name not in assets or assets[name].get("file") != path.name
                or list(map(float, assets[name].get("scale", "").split())) != [0.001]*3):
            raise ValueError(f"Candidate MJCF does not reference the expected mm STL for {part}")
        mesh = loaded(path)
        record = dict(stl_name=path.name, stl_sha256=digest(path), surface_faces=len(mesh.faces),
                      surface_vertices=len(mesh.vertices), stl_volume_mm3=float(mesh.volume),
                      stl_min_triangle_area_mm2=float(mesh.area_faces.min()))
        report["brackets"][part] = record
        normalized = normalize_side(mesh, part[0])
        if part.endswith("1"):
            reference = path.with_name(f"{part}_frame.stl")
            record.update(reference_name=reference.name, reference_sha256=digest(reference),
                          relief=relief(normalized, loaded(reference), part[0]))
        else:
            record["sections"] = sections(normalized, int(part[1]))
        record["tetra_probe"] = tetra_probe(part) if args.tetra else {"status": "not requested"}
        print(f"{part} measured, tetra: {record['tetra_probe']['status']}", flush=True)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "structure_screening.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    (args.out_dir / "structure_screening.md").write_text(markdown(report), encoding="utf-8")


if __name__ == "__main__":
    main()
