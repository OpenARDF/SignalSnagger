# Layout B · STEP revision 2

**For CAD work and design review.** Use the [38 individual solids](Parts/) for edits and [Installed-T.FCStd](Installed-T.FCStd) to inspect the 19 printed bodies in assembly coordinates. The FreeCAD reference includes the corrected pins and tape clamp. It shows the 7½-inch threaded configuration with the integral cup. Use the [R1 assembly](../X1C-R1/SignalSnagger-X1C-R1/10-Reference-only/SignalSnagger-7p5in-Threaded-Cup.FCStd) for electronics, hardware, wiring and motion controls.

Robert’s [R1 print package](../X1C-R1/README.md) and trial order remain current. Keep using its matching 3MF projects. R2 supplies exchange geometry only. The [separate funnel front](Backup-only/F03-Funnel-front.step) is a backup for the [tapered ring study](../studies/Layout-B/Funnel-backup/README.md) and remains on hold.

Part names follow the [R1 register](../X1C-R1/SignalSnagger-X1C-R1/Print-register.csv). Each part uses its R1 bed face, centered in XY before in-plane arrangement. The paired track project uses A01 and A02. C04 includes a sacrificial web. Choose C03 for the normal front and A07 for wheel T. Treat the alternate and compass parts as separate trials.

## What changed for [issue #87](https://github.com/OpenARDF/SignalSnagger/issues/87)

The original 38 STEP imports were closed solids. The stricter Boolean check found 543 edge and face pairs with inconsistent curve representations across 18 of them. The source pin also had two surfaces with a spline continuity warning. The 20 clean files are byte-identical to R1.

| Location | Cause and correction |
| --- | --- |
| A08 pin, faces 13 and 14 | A periodic spline crossed internal knots on both cheeks. Its surface trims disagreed with the circular edges by up to 0.000533 mm. Each cheek now uses one rational quadratic arc at either end of the original offset loft. The centers, radii, planes and 3D boundary edges are unchanged. |
| C05 tape clamp | Eight spline blend boundaries missed adjacent cylinders. Other surface curves had inaccurate parameter mappings. The worst original curve discrepancy was 0.000133 mm. Projecting the boundary rows onto the cylinders and sharing their new curves moved the sampled 3D edges by less than 0.000016 mm. |
| Other 16 parts and backup front | The original native solids passed. STEP conversion approximated some rounded profiles and reconstructed trim curves inaccurately. The rebuild preserves surface curves, refits affected profiles from the native torus sections and matches the surface coordinates to the 3D edge parameters across spline knots. It retains the existing edge tolerances during repair. |

[Baseline.csv](Baseline.csv) identifies the failing faces and edges before repair. Indices start at one within each individual oriented shape. `native` denotes the FreeCAD source, `r1` the archived STEP import, and `pc` a fresh trial export of F03 with surface curves enabled. Rows can describe the same edge on two faces. The distances measure disagreement between representations of an edge. Physical clearances are measured separately. The archived R1 files still reproduce the original diagnostics.

## Verification

[Checks.csv](Checks.csv) records each output path, maximum change in face limits, mesh count and any repeat slicing. A blank slice field means the original file was reused. Measurements below are computational.

- **Geometry.** FreeCAD 26.3.0 with Open CASCADE 8.0.2 passed standard and extended checks on all 38 sources and STEP reimports, plus F03. Each import has one closed solid. All 19 native installed bodies passed separately. The 2,700 faces in the registered set each matched a source face by six bounding limits. The largest limit change was 0.0000024 mm. Relative solid volume changes stayed below one part per million. These checks do not bound every interior point.
- **Fit.** The 25 regression pairs cover the pin stacks, battery, clamp, shell, guard, PCB and switches. A wider comparison included 44 pairs within 2 mm in the original installation. For both the corrected native bodies and reassembled imports, the largest change in minimum separation was under 0.000002 mm with no additional overlap volume detected. The antenna cavity stayed 18.886 mm deep at five stations. Guard clearance remained 0.750 mm at rest and 0.498 mm at 0.80 mm wheel travel.
- **Meshes.** All 39 imports yielded single connected closed meshes within 1% of solid volume under the R1 meshing settings. The unchanged 20 retained their R1 slicing evidence.
- **Repeat slices.** Bambu Studio 2.9.2.65 reopened and sliced temporary projects for all 18 repaired parts plus F03 in fresh CLI processes. Each used the matching R1 settings, with C03 as the baseline for F03. The saved and reopened settings matched. All returned one plate with zero plate warnings. The isolated CLI repeated the [R1 preset, color and nozzle startup messages](../X1C-R1/SignalSnagger-X1C-R1/Verification.md). The embedded mesh counts, placement, X1 Carbon 0.4 mm nozzle, PETG Basic profile, temperatures, layer heights, paths, support and bed limits were checked separately. No temporary projects or machine instructions are included.
- **Sliced fit.** All 18 replacements retained their R1 part layer counts, rotations and support heights. The four PCB seat gaps in the C01/C03 and C01/C04 sections remained 1.600 mm. The encoder shoulder estimate remained 6.72 mm above the PCB. F03 again sliced without generated supports. Physical fit, material behavior, actual hardware and other CAD importers remain unverified. Repeat the [handoff checklist](../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) before supplying any revised print package.

## Recheck or rebuild

From the repository root run `just step-check` for the native, exchange, mesh and installed fit checks. It uses the FreeCAD application’s Python on macOS. Elsewhere set `FREECAD_PYTHON` and `PYTHONPATH` so that FreeCAD, Part, MeshPart, NumPy and SciPy are available. Check file integrity separately with `(cd FreeCAD/rod-antenna/STEP-R2 && shasum -a 256 -c SHA256SUMS)`. Slicing is a separate verification step.

The [FreeCAD script](../../../scripts/step_geometry/check.py) reconstructs the coupons from the R1 cut bounds and the original removable webs. The [repair script](../../../scripts/step_geometry/repair.py) runs in a separate interpreter to isolate the OCCT libraries. The repair targets the topology of this specific R1 snapshot. Recheck face and edge indices before adapting it to a new design.

For a fresh macOS rebuild, use Python 3.13 with NumPy, SciPy and `cadquery-ocp-novtk==8.0.1.2.0` as `OCP_PYTHON`. The commands below create a separate working copy. The last command validates that copy. Compare geometry and checks, since timestamps and translator sequence numbers vary.

```sh
work="$(mktemp -d)/exchange"
fc=/Applications/FreeCAD.app/Contents/Resources
PYTHONPATH="$fc/lib" "$fc/bin/python" scripts/step_geometry/check.py --prepare "$work"
"$OCP_PYTHON" scripts/step_geometry/repair.py "$work" --diagnose > "$work/Baseline.csv"
"$OCP_PYTHON" scripts/step_geometry/repair.py "$work"
PYTHONPATH="$fc/lib" "$fc/bin/python" scripts/step_geometry/check.py --export "$work"
```
