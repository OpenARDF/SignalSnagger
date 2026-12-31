# Layout B · Encoder funnel and tapered ring

**Backup only · 31 December 2026.** The integral cup remains the primary design in [Robert’s R1 package](../../../X1C-R1/README.md). No funnel trial is requested. This study preserves the alternative if support removal damages the cup or makes a flat washer seat unreliable. The [roadmap](../../../../../Docs/enclosure-study/ROADMAP.md) keeps that decision separate from the current tests.

Start with the [threaded cutaway](SignalSnagger-Funnel-Threaded-Section.FCStd) to see the load path. The metal washer bears on the wide face of an orange PETG ring. Its sloped face transfers load to the front panel. The blue guard stays outside that load path.

![Axial section through wheel T and enlarged detail of the tapered ring beneath the washer](Threaded-section.svg)

## Complete FreeCAD assemblies

These populated models follow the [six integral-cup drawings](../README.md) at revision `729377c`. They retain the Rev 0.4 fit board, bare programming pads, components, wiring, antenna parts, battery assembly, skirt, drains and compass study. The rear and antenna lid match the selected rod length.

| Rod | Housing inside / outside | Threaded T · 22.5 mm shaft | Smooth S · 25 mm shaft |
| --- | --- | --- | --- |
| 7½ in · 190.5 mm | 200.0 / 203.0 mm | [Full receiver T](SignalSnagger-7p5in-Threaded-Funnel.FCStd) | [Full receiver S](SignalSnagger-7p5in-Smooth-Funnel.FCStd) |
| 6 in · 152.4 mm | 161.9 / 164.9 mm | [Full receiver T](SignalSnagger-6in-Threaded-Funnel.FCStd) | [Full receiver S](SignalSnagger-6in-Smooth-Funnel.FCStd) |
| 4 in · 101.6 mm | 111.1 / 114.1 mm | [Full receiver T](SignalSnagger-4in-Threaded-Funnel.FCStd) | [Full receiver S](SignalSnagger-4in-Smooth-Funnel.FCStd) |

In FreeCAD 26.3, select **00 Inspection** and change **Explode** in the Data tab. Use 0 for measurements and 100 for separation. **Rod Length** changes the insert within a fixed shell. Hide wheel 07 to inspect the hardware. In T, the ring is under **06 Fasteners and bushings**. The [cutaway](SignalSnagger-Funnel-Threaded-Section.FCStd) also explodes. Its sectioned solids are for viewing only.

The [locator drawing](SignalSnagger-Funnel-Locator.FCStd) shows the 42 mm panel sample, guard, sealant reference and temporary tool before electronics installation. Set Explode to 0 to seat the tool. The tool occupies the ring and shaft space during alignment. Remove it before final assembly. The yellow bond layer is illustrative.

## Why the taper works

With the exterior down, the R1 cup changes from Ø17.80 to Ø9.90 in a single horizontal ledge. Its inner perimeter starts 3.95 mm beyond the preceding wall. Widening the entrance to Ø19.60 while retaining the flat seat left that ledge in place. Both full covers generated support through 3.16 mm above the bed.

The backup keeps the Ø17.80 entrance and moves the transition into the front itself. A straight entry gives the socket room to reach the nut. The taper then closes gradually to the bore. Each 0.08 mm layer advances inward about 0.152 mm. The existing guard, sealant groove, drain outlet, shaft and wheel positions remain unchanged. The earlier proposal to put the cup in the guard is a separate [discarded alternative](../README.md#why-the-joints-changed).

### Dimensions in millimetres

Depth runs inward from the exterior of the front. In the assembled drawings the axis is at X 0, Y 36.94 and the exterior is at Z 11.6332. The straight bore ends at Z 6.3313.

| Feature | Geometry and fit |
| --- | --- |
| Common front, object `Part003` | Ø17.80 straight to depth 1.96, then a linear taper to Ø9.90 at depth 4.04. The straight bore continues to depth 5.3019. The axial thickness at the bore falls from 2.1019 to 1.2619. |
| T only, object `TaperedRing` | Ø9.90 bore. Wide end Ø16.281 at depth 2.36. Narrow end Ø12.027 at depth 3.48. Height 1.12. The nominal conical surfaces meet with no designed gap. Actual seating depends on both printed surfaces. |
| T hardware | PEC12R-3222F-S0024 model, M9 × 0.75 bushing, Ø14 × 9.3 × 0.50 washer, 12 across flats × 2.50 nut. The washer and nut move outward 0.84. Nominal thread beyond the nut falls from 1.898 to 1.058. A Ø17 tool cleared the modeled entrance to the washer. |
| S hardware | PEC12R-4225F-S0024 model, Ø8.50 smooth nose, PCB mounted. Omit the ring, washer and nut. Nominal shoulder gap 0.65. Retain wheel S. |
| Temporary locator | Ø17.54 pilot reaches 1.78 into the front instead of 2.8332. Ø9.66 tip and 13 overall length. The R1 A06 pilot intersects the taper. Use the shorter pilot on both variants. |

Fit the guard with its outlet toward the jack, then remove the locator. Seat the shells with the four case screws and check the actual shoulder first. For T, place the ring narrow end first, then the flat washer, nut and wheel T. Never pull the PCB or front into place with the nut. Remove the wheel and clamping hardware before separating the shells.

## Slicing evidence

Bambu Studio 2.9.2.65 used the R1 X1 Carbon settings with a 0.4 mm nozzle, PETG Basic and textured PEI. The comparison used the [R1 verification profiles](../../../X1C-R1/SignalSnagger-X1C-R1/Verification.md), exterior down, 0.20 mm first layer, 0.08 mm subsequent layers, Arachne, four walls, six top and bottom layers, 30% grid, no brim or raft. The automatic check used normal support, 15° threshold, two top interface layers and a 0.08 mm top gap. The saved settings matched C03 with automatic support and C04 with support off.

| Computational trial | Layers with support | PETG estimate | Time estimate |
| --- | ---: | ---: | ---: |
| R1 C03 cup | 12 | 26.04 g | 96.4 min |
| Wider entrance, flat seat | 12 | 25.99 g | 96.6 min |
| Funnel front, automatic support | 0 | 25.87 g | 96.3 min |
| Funnel front, support disabled | 0 | 25.87 g | 96.3 min |
| Funnel front and T ring together, automatic support | 0 | 25.98 g | 96.8 min |
| Ø42 funnel sample, automatic support | 0 | 4.06 g | 26.3 min |
| T ring alone, wide face down, automatic support | 0 | 0.44 g | 10.7 min |
| Shortened locator, handle down, automatic support | 0 | 2.54 g | 41.7 min |

The main benefit is avoiding support cleanup beneath the washer. The combined job saves little material or time. The full funnel slice had 156 layers. Sampled toolpaths at the taper showed about 0.245 mm minimum overlap with the preceding layer and no bridge or overhang-wall paths within 9.15 mm of the axis. Other regions still use bridging. The 1.12 mm ring sliced to 1.16 mm. Confirm actual stack height, bed texture and surface contact before interpreting the small nominal clearances.

The three [sample](Reference/Funnel-sample.step), [ring](Reference/Tapered-ring.step) and [locator](Reference/Funnel-locator.step) STEP references retain their individual bed orientations. Each passed FreeCAD solid and extended Boolean checks. The native full front passed both checks. Its trial STEP round trip passed standard solid and mesh checks but raised curve-on-surface diagnostics in the extended check, as seen on R1 C03. Use the native front as the reference. Resolve the export issue before a future handoff. This archive contains no printer projects or machine commands.

## Review before activating this backup

The eight native drawings reopened in FreeCAD 26.3 and cycled through their exploded and assembled positions. T has 271 shape objects and 1,373 solids. S has 268 and 1,370. The four intentional case screw contacts match R1. The nominal guard clearance is 0.75 at rest and 0.498 at a 0.80 press. Wheel T clears the raised nut by 0.758 at full modeled press. These are geometric checks. No physical funnel trial has been performed.

1. **Diagnose the cup issue first.** A wrong shoulder height affects both designs. Compare the installed shoulder with the modeled 6.75 and the R1 sliced estimate of 6.72 above the PCB. Retain the existing [A03 and A04 trial sequence](../../../X1C-R1/README.md) while the backup is on hold.
2. **If selected later, qualify the small sample first.** Inspect the taper for sag, verify the locator withdraws, check the ring for rocking and confirm full washer contact and usable thread engagement. Watch for splitting at the thin bore and settling under sustained nut load. Check switch closure and free return at several wheel angles, including rim presses.
3. **Recheck splash and assembly behavior.** The extra interface may carry water. Check the guard outlet, shaft and ring with a dry witness in an empty enclosure. There is no waterproof rating. Check PCB flatness, button travel, four boss pairs, skirt and drains on a complete assembly only after the sample passes.
4. **Create a separate handoff only after a decision to proceed.** Repeat the [enclosure print verification checklist](../../../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) with fresh projects and the intended hardware. Keep the R1 archive unchanged.

Verify this directory with `shasum -a 256 -c SHA256SUMS`.
