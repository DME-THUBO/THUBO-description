# I36 bracket structural screening

**Geometry and tetrahedral mesh feasibility only. Not a strength, print, or deployment release.**

Scope: the six as-exported L/R stage 1–3 bracket STLs referenced by the candidate MJCF. Coordinates and dimensions are in STL millimetres (MJCF scale 0.001 m/mm). R data are reported in a mirrored measurement frame `(x, -y, z)`; no solid is mirrored for meshing. The JSON records input SHA-256 identifiers, source-surface statistics, exact stations and individual ray results.

## Stage 1 — chassis-relief remnants

Material chords are contiguous inside intervals from STL triangle crossings. Each patch samples an orthogonal 0.25 mm grid and selects the interval containing its fixed depth anchor. A final chord is counted as shortened only if it lies within, and is shorter than, the same anchored interval of the rotated unrelieved first frame. Non-selected rays do not imply zero thickness.

| Part | Patch | Ray | Witness anchor (mm) | Final interval (mm) | Witness chord, before → after (mm) | Shortened / tested | Shortened chord range (mm) |
|---|---|---|---|---|---|---:|---:|
| L1 | relief cap above Z=22.3 | Z | (5.183, 6.183, 22.400) | [22.29999, 22.50000] | 10.00000 → 0.20001 | 81/81 | 0.20001, 0.20001 |
| L1 | horn-side edge | Y | (0.183, 8.777, 25.183) | [8.68909, 8.86475] | 2.30452 → 0.17566 | 27/45 | 0.17566, 1.93918 |
| L1 | negative-X relief edge | X | (-18.196, -13.817, -24.817) | [-18.20000, -18.19201] | 36.40000 → 0.00799 | 36/45 | 0.00799, 0.14946 |
| R1 | relief cap above Z=22.3 | Z | (5.183, 6.183, 22.400) | [22.29999, 22.50000] | 10.00000 → 0.20001 | 81/81 | 0.20001, 0.20001 |
| R1 | horn-side edge | Y | (0.183, 8.777, 25.183) | [8.68909, 8.86475] | 2.30452 → 0.17566 | 27/45 | 0.17566, 1.93918 |
| R1 | negative-X relief edge | X | (-18.196, -13.817, -24.817) | [-18.20000, -18.19201] | 36.40000 → 0.00799 | 36/45 | 0.00799, 0.14946 |

The cap patch spans 2 × 2 mm in the X/Y sampling plane. The approximately 0.20 mm vertical cap is a repeated local CAD remnant to review, not a fabrication thickness target. The horn-side and negative-X measurements can graze a bore or a taper; these short chords are not continuous load-bearing thicknesses. Before/after figures are collinear material chords, not directly comparable structural ligament sizes.

## Stages 2 and 3 — web roots and arm transitions

Each station plane is normal to its design centerline. Area is that of the **final STL** section polygon containing the centerline point, less holes; dimensions are full projected spans along orthonormal axes U/V. U is projected local Y for stage 2 and local X for stage 3. A shoulder section can merge into the horn or knee/housing and include parent material: the larger values there are not root bond areas. Stage-3 arms use coplanar stations for each fraction. A shared polygon contains both arm centerline points and is shown twice, not additive.

| Part | Series | Fraction | Center (mm) | Section area (mm²) | U × V span (mm) | Shared polygon |
|---|---|---:|---|---:|---:|---:|
| L2 | upper/at horn | 0.00 | (16.00, 30.00, -38.00) | 149.49 | 8.80 × 17.33 | — |
| L2 | upper/at horn | 0.15 | (20.05, 30.00, -40.25) | 255.22 | 43.03 × 9.86 | — |
| L2 | upper/at horn | 0.25 | (22.75, 30.00, -41.75) | 68.34 | 7.00 × 9.76 | — |
| L2 | upper/at horn | 0.50 | (29.50, 30.00, -45.50) | 66.64 | 7.00 × 9.52 | — |
| L2 | upper/at horn | 0.80 | (37.60, 30.00, -50.00) | 64.60 | 7.00 × 9.23 | — |
| L2 | lower/at housing | 0.20 | (38.80, 27.20, -62.40) | 76.40 | 9.40 × 9.22 | — |
| L2 | lower/at housing | 0.50 | (32.50, 23.00, -76.50) | 90.76 | 9.89 × 10.44 | — |
| L2 | lower/at housing | 0.75 | (27.25, 19.50, -88.25) | 107.40 | 11.06 × 12.03 | — |
| L2 | lower/at housing | 0.85 | (25.15, 18.10, -92.95) | 186.11 | 10.99 × 24.03 | — |
| L2 | lower/at housing | 0.90 | (24.10, 17.40, -95.30) | 251.56 | 11.66 × 26.36 | — |
| L3 | arm X=-12 | 0.00 | (-12.00, 46.00, -11.00) | 395.43 | 44.00 × 10.69 | yes |
| L3 | arm X=-12 | 0.05 | (-12.00, 44.05, -13.70) | 149.17 | 44.00 × 7.96 | yes |
| L3 | arm X=-12 | 0.10 | (-12.00, 42.10, -16.40) | 64.46 | 7.96 × 8.13 | no |
| L3 | arm X=-12 | 0.50 | (-12.00, 26.50, -38.00) | 71.44 | 7.57 × 9.48 | no |
| L3 | arm X=-12 | 0.85 | (-12.00, 12.85, -56.90) | 76.67 | 7.23 × 10.66 | no |
| L3 | arm X=-12 | 0.90 | (-12.00, 10.90, -59.60) | 85.60 | 8.59 × 10.83 | no |
| L3 | arm X=-12 | 0.95 | (-12.00, 8.95, -62.30) | 116.02 | 10.46 × 14.53 | no |
| L3 | arm X=-12 | 1.00 | (-12.00, 7.00, -65.00) | 184.68 | 17.61 × 19.83 | no |
| L3 | arm X=+12 | 0.00 | (12.00, 46.00, -11.00) | 395.43 | 44.00 × 10.69 | yes |
| L3 | arm X=+12 | 0.05 | (12.00, 44.05, -13.70) | 149.17 | 44.00 × 7.96 | yes |
| L3 | arm X=+12 | 0.10 | (12.00, 42.10, -16.40) | 64.46 | 7.96 × 8.13 | no |
| L3 | arm X=+12 | 0.50 | (12.00, 26.50, -38.00) | 71.44 | 7.57 × 9.48 | no |
| L3 | arm X=+12 | 0.85 | (12.00, 12.85, -56.90) | 76.67 | 7.23 × 10.66 | no |
| L3 | arm X=+12 | 0.90 | (12.00, 10.90, -59.60) | 85.60 | 8.59 × 10.83 | no |
| L3 | arm X=+12 | 0.95 | (12.00, 8.95, -62.30) | 116.02 | 10.46 × 14.53 | no |
| L3 | arm X=+12 | 1.00 | (12.00, 7.00, -65.00) | 184.68 | 17.61 × 19.83 | no |
| R2 | upper/at horn | 0.00 | (16.00, 30.00, -38.00) | 149.49 | 8.80 × 17.33 | — |
| R2 | upper/at horn | 0.15 | (20.05, 30.00, -40.25) | 255.22 | 43.03 × 9.86 | — |
| R2 | upper/at horn | 0.25 | (22.75, 30.00, -41.75) | 68.34 | 7.00 × 9.76 | — |
| R2 | upper/at horn | 0.50 | (29.50, 30.00, -45.50) | 66.64 | 7.00 × 9.52 | — |
| R2 | upper/at horn | 0.80 | (37.60, 30.00, -50.00) | 64.60 | 7.00 × 9.23 | — |
| R2 | lower/at housing | 0.20 | (38.80, 27.20, -62.40) | 76.40 | 9.40 × 9.22 | — |
| R2 | lower/at housing | 0.50 | (32.50, 23.00, -76.50) | 90.76 | 9.89 × 10.44 | — |
| R2 | lower/at housing | 0.75 | (27.25, 19.50, -88.25) | 107.40 | 11.06 × 12.03 | — |
| R2 | lower/at housing | 0.85 | (25.15, 18.10, -92.95) | 186.11 | 10.99 × 24.03 | — |
| R2 | lower/at housing | 0.90 | (24.10, 17.40, -95.30) | 251.56 | 11.66 × 26.36 | — |
| R3 | arm X=-12 | 0.00 | (-12.00, 46.00, -11.00) | 395.43 | 44.00 × 10.69 | yes |
| R3 | arm X=-12 | 0.05 | (-12.00, 44.05, -13.70) | 149.17 | 44.00 × 7.96 | yes |
| R3 | arm X=-12 | 0.10 | (-12.00, 42.10, -16.40) | 64.46 | 7.96 × 8.13 | no |
| R3 | arm X=-12 | 0.50 | (-12.00, 26.50, -38.00) | 71.44 | 7.57 × 9.48 | no |
| R3 | arm X=-12 | 0.85 | (-12.00, 12.85, -56.90) | 76.67 | 7.23 × 10.66 | no |
| R3 | arm X=-12 | 0.90 | (-12.00, 10.90, -59.60) | 85.60 | 8.59 × 10.83 | no |
| R3 | arm X=-12 | 0.95 | (-12.00, 8.95, -62.30) | 116.02 | 10.46 × 14.53 | no |
| R3 | arm X=-12 | 1.00 | (-12.00, 7.00, -65.00) | 184.68 | 17.61 × 19.83 | no |
| R3 | arm X=+12 | 0.00 | (12.00, 46.00, -11.00) | 395.43 | 44.00 × 10.69 | yes |
| R3 | arm X=+12 | 0.05 | (12.00, 44.05, -13.70) | 149.17 | 44.00 × 7.96 | yes |
| R3 | arm X=+12 | 0.10 | (12.00, 42.10, -16.40) | 64.46 | 7.96 × 8.13 | no |
| R3 | arm X=+12 | 0.50 | (12.00, 26.50, -38.00) | 71.44 | 7.57 × 9.48 | no |
| R3 | arm X=+12 | 0.85 | (12.00, 12.85, -56.90) | 76.67 | 7.23 × 10.66 | no |
| R3 | arm X=+12 | 0.90 | (12.00, 10.90, -59.60) | 85.60 | 8.59 × 10.83 | no |
| R3 | arm X=+12 | 0.95 | (12.00, 8.95, -62.30) | 116.02 | 10.46 × 14.53 | no |
| R3 | arm X=+12 | 1.00 | (12.00, 7.00, -65.00) | 184.68 | 17.61 × 19.83 | no |

## Tetrahedral mesh quality probe

TetGen on the original bracket geometry (coincident STL vertices welded; no smoothing, decimation or manual geometric repair). Linear PLC tetrahedralization with quality refinement, minratio=2, Steiner budget 15000, 90 s timeout per part, and no specified target element size. Volume delta compares summed absolute element volume with the STL signed solid volume. Mean ratio `12 (3 V)^(2/3) / Σ(l²)` is 1 for regular tets and approaches 0 for degeneracy; `<0.10` is a descriptive diagnostic, not a validation criterion.

| Part | Nodes | Linear tets | Volume delta | Min tet V (mm³) | Quality min / p01 / p05 / median | Quality <0.10 | Nonpositive determinant | >2 cells/face |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| L1 | 42,479 | 115,945 | +0.003749% | 1.14e-11 | 2.393e-05 / 0.001259 / 0.004985 / 0.08431 | 64,912 | 0 | 0 |
| L2 | 20,797 | 57,346 | +0.000234% | 1.68e-08 | 0.001449 / 0.01539 / 0.02738 / 0.1101 | 26,495 | 0 | 0 |
| L3 | 17,554 | 46,905 | -0.000002% | 0.000375 | 0.007931 / 0.0217 / 0.03235 / 0.1322 | 17,462 | 0 | 0 |
| R1 | 42,504 | 116,234 | +0.003679% | 7.21e-13 | 1.859e-05 / 0.001327 / 0.004973 / 0.08232 | 65,984 | 0 | 0 |
| R2 | 20,797 | 58,297 | +0.000099% | 2.24e-08 | 0.001449 / 0.01362 / 0.02739 / 0.1093 | 26,608 | 0 | 0 |
| R3 | 17,554 | 46,879 | -0.000002% | 0.000363 | 0.007931 / 0.02185 / 0.03252 / 0.1323 | 17,435 | 0 | 0 |

Successful raw meshing and close volume agreement are feasibility evidence only. They do not prove boundary fidelity, local convergence, resolution through a thin wall, or solver suitability. Inspect Stage 1 relief slivers and all locations with poor elements; prefer cleanup in native CAD, explicit fillets and controlled feature-local sizing before convergence studies.

## What this does not establish

- No volume or shell FEA, trial loading, stress, fatigue, factor of safety, or load rating. Loads/load combinations, material and print direction/process, actual section tolerances, bolt/horn constraints/contact, and fixtures are not established.
- Discrete chords and centerline sections do not give the absolute wall minimum, exact notch radius, load transfer, or a printable-feature limit. Reported digits locate nominal STL intersections; they do not represent fabrication or metrology precision.
- Before physical use: revisit the relief cap and cut edge in CAD, inspect/fillet the web-to-horn, web-to-housing and paired arm transitions without losing clearance, and then rerun clearance, mesh convergence with realistic contacts/load cases, and bench verification.

## Reproduce

From this directory run `python check_structure.py --tetra` (writes both reports to `results/`). Without `--tetra`, the geometry-only run records tetra meshing as not requested. Use an environment with numpy, trimesh, scipy, shapely and rtree, plus optional tetgen for the probe. Package versions used:

python=3.13.17, numpy=2.5.5, trimesh=5.2.2, scipy=1.18.1, shapely=2.2.0, rtree=1.4.1, tetgen=0.8.4
