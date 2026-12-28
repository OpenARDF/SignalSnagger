# SignalSnagger 80m · 2V MK3 slicer review

**Design review only.** All six projects fit the Original Prusa i3 MK3 preset. The seven pieces for one receiver total an estimated **186.65 g of PETG and 25 h 45 min 17 s**. The printer, installed nozzle, board and encoder still need confirmation. No physical print or water test has been performed for this study.

[Download the review ZIP](SignalSnagger-2V-MK3-0.4-REVIEW.zip) · [View the slice data](MK3-slice-results.csv) · [Remaining checks](../../../../Docs/enclosure-study/ROADMAP.md)

Extract the ZIP and read `START-HERE.txt`. In PrusaSlicer, open each file under `Print` **as a project** to keep its orientation, settings and support blockers. Each project contains one part. The button job runs twice. The ZIP also includes the populated FreeCAD assembly, six part drawings, clearance table and two original PDFs in `Reference-2V-MK3S`. The slice PDF describes the MK3S baseline. Use the enclosed MK3 notes and CSV for this comparison. The ZIP contains no printer-ready G-code.

## Job estimates

PrusaSlicer 2.9.8 used the MK3 preset with a 0.4 mm nozzle, 1.75 mm PETG and three perimeters. The retained 2V settings use 20% stars infill except for the solid buttons. Times are normal-mode estimates for one run, excluding setup and cleanup.

| Job | Qty | X × Y × Z (mm) | First / later layers (mm) | Brim (mm) | Supports | g each | Time each |
| --- | ---: | --- | --- | ---: | --- | ---: | ---: |
| 01 Rear | 1 | 229.23 × 128.48 × 46.40 | 0.20 / 0.10 | 5 | Everywhere 20° | 115.88 | 15 h 47 m 19 s |
| 02 Front | 1 | 180.45 × 128.00 × 17.52 | 0.24 / 0.16 | 5 | Bed only 45° | 47.15 | 5 h 15 m 19 s |
| 03 Battery door | 1 | 96.82 × 66.82 × 5.20 | 0.20 / 0.10 | 5 | Everywhere 20° | 8.64 | 1 h 41 m 04 s |
| 04 Thumbwheel | 1 | 70.91 × 70.91 × 12.60 | 0.20 / 0.10 | 5 | Bed only 45° | 12.17 | 2 h 18 m 07 s |
| 05 Recessed button | 2 | 22.76 × 22.76 × 5.40 | 0.15 / 0.075 | 2 | Off | 0.30 | 7 m 30 s |
| 06 Blade clamp | 1 | 55.76 × 34.74 × 5.00 | 0.20 / 0.10 | 3 | Off | 2.21 | 28 m 28 s |

X and Y include the part, brim, skirt and supports. Z is the highest deposited layer. The separate startup purge line runs at Y −3 mm. Check that routine against the actual machine.

![First layer, all layers, supports and bridge infill for the six MK3 projects](MK3-preview.png)

## What the slices establish

- **Bed fit.** The [2S review](../../../../Docs/enclosure-study/rod-receiver-2V.md#lessons-from-the-2s-handoff) exposed a 212.17 mm length along the 210 mm Y axis. The saved 2V rear rests on its battery rim at 100% scale with that length along X. Its deposited paths span X 11.83–241.05 and Y 40.76–169.24 mm on the 250 × 210 mm bed. Keep the brim and inspect the broad supported undersides for sag and scarring.
- **PCB fit.** At each of four seat pairs, the sliced rear offset was 1.000 mm and the front offset was 0.640 mm. The resulting 1.640 mm gap compares with 1.625 mm in CAD and leaves 0.035 mm total play around a nominal 1.605 mm board. Measure the printed seats and actual board. Keep coating off the contact areas.
- **Drainage.** Two blockers per shell kept support out of all four Ø2.00 mm bores. Estimated widths at the centers were 1.998 mm rear and 1.994 mm front. Accounting for steps and bridge thickness gives smaller estimated round openings of about 1.40 and 1.44 mm respectively. Inspect the roofs and test flow through the empty enclosure.

## Verification and limits

The [MK3S projects](../../2V/Print/) at revision `246729a93f36` supplied the meshes, transforms, modifiers and part-specific settings. Each MK3 project was extracted from the ZIP, reopened in a fresh PrusaSlicer session and sliced without errors or warnings. The motion and extrusion commands matched fresh MK3S exports. Only the printer-model check differed among machine commands. Both profiles retained the 0.4 mm nozzle check. These results use the reference supports, separate from the [rear support experiments](../2V-rear-support/README.md).

Confirm the installed printer and nozzle before choosing a profile. Check the earlier board's switch positions against the recovered Rev 0.4 layout. The supplied wheel assumes a 25 mm D-shaft. A threaded encoder needs a bushing clearance check, and a shorter shaft may need another wheel. Follow the [verification checklist](../../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) on the final files.

The [receiver manifest](../../SHA256SUMS) covers this study. After extraction, run `shasum -a 256 -c SHA256SUMS` on macOS or `sha256sum -c SHA256SUMS` on Linux from the folder containing `START-HERE.txt` to verify all 19 files listed inside the ZIP.
