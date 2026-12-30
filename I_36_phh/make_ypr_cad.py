#!/usr/bin/env python3
"""Build the third-stage YPR transition rib with build123d, dimensions in mm."""
from argparse import ArgumentParser
from pathlib import Path

from build123d import BuildPart, BuildSketch, Plane, RectangleRounded, export_step, export_stl, loft

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / "results" / "ypr_cad"
# The rib joins the legacy Roll horn flange to the retained legacy knee housing.
# z, x center, x width, y width, rounded-corner radius in mm.
SECTIONS = (
    (-29.0, -29.4, 7.5, 28.0, 2.2),
    (-42.0, -23.0, 9.5, 24.0, 2.5),
    (-60.0, -12.4, 7.6, 19.0, 2.2),
)


def make_rib():
    with BuildPart() as rib:
        for z, x, width, depth, radius in SECTIONS:
            with BuildSketch(Plane(origin=(x, 0, z))):
                RectangleRounded(width, depth, radius)
        loft(ruled=True)
    if not rib.part.is_valid or len(rib.part.solids()) != 1 or rib.part.volume <= 0:
        raise RuntimeError("Transition loft did not form one valid solid")
    return rib.part


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    out = parser.parse_args().output
    out.mkdir(parents=True, exist_ok=True)
    rib = make_rib()
    export_step(rib, out / "third_stage_transition.step")
    export_stl(rib, out / "third_stage_transition.stl", tolerance=.035, angular_tolerance=.1)
    print(f"CAD rib: {rib.volume:.3f} mm³; STEP/STL in {out}", flush=True)


if __name__ == "__main__":
    main()
