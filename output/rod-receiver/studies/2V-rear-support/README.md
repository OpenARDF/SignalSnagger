# SignalSnagger 80m · Rear chassis print study

**Try the flat rear with Snug supports at 5 mm spacing first.** It saves an estimated 13.41 g of PETG and 46 min 33 s per rear while keeping the original chassis toolpaths. Raising the headphone jack 25° saves more material, but the chassis starts on a single narrow edge. The [matched 2V projects](../../README.md) remain the prototype reference. No physical print has verified these alternatives.

[Enclosure roadmap and test record](../../../../Docs/enclosure-study/ROADMAP.md) · [All 64 setups and results](Rear-2V-Slice-Comparison.csv) · [2V slice specifications](../../2V/SignalSnagger-2V-Slice-Specifications.pdf)

## Four projects to compare

Open each 3MF **as a project** in PrusaSlicer to retain the settings and both drain blockers. Only the rear print changes. Use the [same 2V front](../../2V/Print/02-Combined-front.3mf) for all fit checks.

| Run and project | Support style and spacing | Brim | Support | Support saved | Total PETG | Total saved | Estimated time |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 · [Current flat rear](../../2V/Print/01-Integrated-rear.3mf) | Grid, 2.5 mm | 5 mm | 48.41 g | — | 115.88 g | — | 15 h 47 min |
| 2 · [Flat, wider spacing](Rear-2V-Flat-Snug-5mm.3mf) | Snug, 5 mm | 5 mm | 34.99 g | 27.7% | 102.47 g | 11.6% | 15 h 01 min |
| 3 · [Jack raised 25°](Rear-2V-Tilt25-Grid-Preview.3mf) | Grid, 2.5 mm | 5 mm | 12.74 g | 73.7% | 85.21 g | 26.5% | 15 h 47 min |
| 4 · [Jack raised 25°, three towers](Rear-2V-Tilt25-Three-Supports-Preview.3mf) | Snug, 3.5 mm | 10 mm | 19.03 g | 60.7% | 91.74 g | 20.8% | 16 h 04 min |

![Four toolpath views show a continuous support bed under the flat grip, a long open span under the tilted grip and three towers under the last version. The right column compares support paths at the same height.](Rear-2V-Orientation.png)

The right column shows a single support layer near 10.1 mm above the bed. The two flat prints look similar from the outside because both have a sheath around the support lattice. The internal spacing accounts for most of the savings.

## Why the results differ

**Flat on the battery rim.** The open PCB cavity faces up. The rim spans about 46 × 76 mm on the bed, but the back of the grip starts about 22.5 mm above it. Filling that space consumes nearly 42% of the original job's PETG. Switching only to Snug at 2.5 mm saves 2.1% of support. Widening the spacing to 5 mm with Snug saves 27.7%. All 270,741 chassis deposition moves in run 2 match run 1 in order, endpoints, layer heights and widths. Inspect the underside for sag across the more widely spaced supports.

**Headphone jack raised, antenna end lower.** The slope allows successive layers to carry much of the grip. With the original Grid settings, run 3 saves 35.67 g of support but only 30.67 g overall. The shell itself grows from 67.03 to 72.15 g as the toolpaths change. Part layers increase from 463 to 1,053 and height from 46.4 to 105.4 mm. Estimated time falls by just 28 seconds.

**Bed contact and stability.** Both 25° previews start the chassis on a strip about 0.41 × 71 mm along the battery rim, excluding supports and brim. Run 3 has tall, narrow supports at the jack and a long span beneath the grip. Run 4 places three 8 × 38 × 2 mm support enforcers under the grip and widens the brim. Check for three towers in Preview. These are removable supports with a contact gap. They cannot guarantee stability against rocking or lifting.

**Mating surfaces.** Tilting puts layer steps across the PCB seats, cover seam and exterior. The four boss pairs have 1.625 mm separation in CAD. The specified flat pair slices to 1.640 mm for a 1.605 mm board, leaving only 0.035 mm of nominal play. Run 2 preserves that geometry. Measure all four pairs and check cover closure before accepting a tilted rear. The [design record](../../../../Docs/enclosure-study/rod-receiver-2V.md#board-and-copper) identifies the modeled board.

## Other options screened

| Runs | Finding and disposition |
| --- | --- |
| 5–9, 20 | Raising the antenna 25° used 25.23 g of support. Raising the jack 45° used 20.84 g and took 18 h 29 min. A 22° jack lift used almost the same total PETG as 25° and took about 25 minutes longer. Either long side down or the cover seam down increased support to 58.81–63.79 g. |
| 10–12, 14–19 | Flat Snug at 4 mm is a fallback if the underside sags at 5 mm. At 5 mm, Grid used 37.11 g of support. Removing the Snug sheath saved another 2.51 g over run 2 but sacrificed the support perimeter. Organic supports took 24 h 40 min for 35.93 g of support. |
| 13, 21 | Automatic Snug at 25° used only about 1.4 g but left the raised grip without towers. Increasing the brim alone did not restore them. Reject these layouts for a full print. |
| 22–23 | Two broader towers or three narrower towers reduced support to 15.62 or 13.56 g. Keep these as later comparisons if the three wider towers in run 4 prove stable. |
| 24–46 | Other pitches, rolls and perimeter settings varied widely. A low calculated mass alone says little about the contact area, overhang finish or stability. These rows record estimates only. |
| 47–62 | PrusaSlicer reported reversed wall direction on these runs, including several near 34°. Exclude their estimates from print decisions even though the slicer wrote G-code. |
| 63–64 | Standing on either end requires 212.17 mm of height on a 210 mm printer. Both failed the size check before slicing. |

## Method and limits

- The source is the unmodified 2V rear at revision `7d606b9`. PrusaSlicer 2.9.8 used an MK3S, 250 × 210 × 210 mm build volume, 0.4 mm nozzle, PETG, 0.20 mm first layer, 0.10 mm subsequent layers, three perimeters and 20% stars infill.
- The reference uses automatic Grid supports, rectilinear pattern, 20° threshold, a sheath, three interface layers and 0.20 mm top contact distance. The CSV records the settings varied. Its first 13 rows preserve the initial comparison. Of 64 setups, 46 sliced without a reported error, 16 produced wall direction errors and two were too tall. Only runs 1–4 are linked as projects.
- Orientation is relative to the supplied rear 3MF. The jack is at negative X and the antenna at positive X. Pitch rotates about bed Y. Positive roll raises the positive-Y edge about bed X. The shell and both blockers move as one, centered on the bed with the lowest shell point at zero. Enforcer centers use the original 3MF mesh coordinates, at the listed X positions, Y = 0 and Z = 22.5 mm. The modifiers do not change the printable shell.
- Support mass sums positive relative extrusion on depositing XY moves labeled support or support interface, using 1.75 mm filament and 1.27 g/cm³ density. Interface mass is already included. Totals and normal-mode times come from the slicer. Totals include startup extrusion, skirt and brim. Savings are relative to run 1. Negative values mean increased use. Height is the last deposited layer, or the geometric height for the two unsliced cases.
- Reloading each of the three trial projects reproduced its toolpaths, estimated mass and time. All four projects fit the bed and had no support paths in either rear Ø2 mm drain. Bridge sag, adhesion, support removal, dimensional accuracy and rain performance still require [physical checks](../../../../Docs/enclosure-study/ROADMAP.md). The separate [sideways tilt study](../../2V/Tilt-check.csv) concerns water drainage in use.
