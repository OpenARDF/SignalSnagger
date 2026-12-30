# Modular rod housing comparison

**For the latest fit trials, use [Robert’s X1 Carbon R1 package](../../X1C-R1/README.md).** The B1–B8 records below explain the design history. The [subsequent studies](../../studies/Layout-B/README.md) show the flat rear, separate lid, matched rod lengths, closed skirt and front encoder cup. The B8 battery box and MK3S projects belong to the earlier assembly.

## Layout B8 integrated rear chassis

**Design review only.** [Populated receiver in FreeCAD](SignalSnagger-B8-202mm-Integrated-Rear.FCStd) · [Complete STEP assembly in ZIP](SignalSnagger-B8-202mm-Populated.step.zip) · [Rear chassis alone](SignalSnagger-B8-Rear-Chassis.FCStd) · [Exploded battery attachment](SignalSnagger-B8-Battery-Attachment-Exploded.FCStd) · [Slice specifications](SignalSnagger-B8-Slice-Specifications.pdf) · [Job results](SignalSnagger-B8-Slice-Results.csv)

The rear PCB housing, 202 mm antenna chamber and sense mast print as **one piece**, following the arrangement in Robert's V2. The two grip sockets, tongues, cross holes, side pins and adhesive joints are gone. No extra shoulder fasteners are needed. The separate battery box uses the [four recessed split pins and locking strips](#seats-and-assembly). Retain the two antenna lid pins and their bonds, the four front panel screws, the Ø46.8 mm wheel and the [B7 lid and latch](#layout-b7-concealed-battery-lid-stops).

### B8 inspection and fit

- **Complete STEP assembly.** Extract the ZIP before opening the 65,514,610-byte STEP file (SHA-256 `4b4bc72c3d418098a26d03d1bb0a471ce54d24df364e5d10fd4667dc34cb591a`). The AP214 file captures the 190.50 mm rod, populated Rev 0.4 fit model, wiring, latched battery box and deployed compass in millimeters at **Explode = 0**. Keep the assembly hierarchy during import. Under **01 Housing and covers**, hide **04 Front panel** and **05 Common lid** to see the board and rod. Use the native FreeCAD file for adjustable rod length and exploded views. The STEP assembly is for inspection. Use separate part files for printing.
- **STEP verification.** Reimporting in FreeCAD preserved all 19 groups including the root, 270 named components and 1,372 closed solids. Each component matched the source face count and solid count, with bounding coordinates within 0.001 mm. The rear chassis, front panel, antenna lid, battery box, sliding lid and pushbutton passed extended geometry checks. Some reference hardware and electronics still have curve or surface warnings in that check.
- **Full model.** Select **00 Inspection**. Use **Explode = 0** for measurements and exports, **100** for separation. The rear stays together. The pins, locks, cell and lid separate toward the battery side. The positions illustrate assembly order. The wire models stay at their installed positions. Use **V, F** to fit the view.
- **Battery joint.** In the attachment drawing set **Explode = 0**, then enable **Section** or **Internals**. The section passes through the two rows of catches. The dedicated drawing opens exploded and omits the covers. See the [B7 latch drawing](SignalSnagger-B7-Latch-Exploded.FCStd) for the unchanged press, slide and lift motion.
- **Geometry.** All three B8 drawings reopened. The populated drawing contains 270 components and 1,372 solids. All 269 retained components match B7 in placement, bounds, face count, surface area and volume at rest. The rear is one closed solid with one shell. The standalone rear and the ten complete attachment parts match the assembly. The original grip and chamber are fully contained in the new part. Added material is confined to the old joint on each shoulder. It clears the assembly at 101.60, 152.40 and 190.50 mm rod lengths. The 80 mm rod still requires different saddles.
- **Depth.** At X = −91, −48, 0, 48 and 91 mm, Y = 80.204 mm, the chamber floor is at Z = −8.567 and the closed lid at Z = 10.319 mm. Depth is **18.886 mm**. The nearest rear clearances are 0.100 mm to the PET liner, 0.291 mm to the copper and 0.351 mm to the soft end caps. Each outer pin tip sits 0.433 mm below the floor, 0.533 mm from the liner and 0.724 mm from the copper. The tips and strips clear the antenna components at all three lengths. Check actual liner sag, cap compression and the winding before fastening.
- **Controls and leads.** Minimum nominal rear clearance is 0.638 mm to the sense wire and 0.445 mm to each power lead. The separate battery box has [different clearances](#seats-and-assembly). The sense buttons clear the shell halves by 0.20 mm and the wheel clears the front panel by 0.35 mm at rest. Use the B7 populated Rev 0.4 fit reference with the programming header empty. Verify switch positions, encoder shaft, bushing and push travel against the intended board.
- **Geometry checks.** The new rear passed FreeCAD's extended geometry check after adjusting the edge tolerance to 0.000235 mm locally on the angled power lead opening. This keeps the modeled surfaces and wire path in place. Robert's original split pins still report spline continuity and curve-on-surface issues in the extended Boolean check. The solids pass basic validation and each pin meshes as one closed component. Check a fresh mesh and trial fit before production. Do not force a tight pin.

### B8 battery STEP files

Open the [battery box](B8-Battery-STEP/B8-01-Battery-box.step), [sliding lid](B8-Battery-STEP/B8-02-Sliding-lid.step) and [snap-in pushbutton](B8-Battery-STEP/B8-03-Pushbutton.step) individually or import all three into one document without moving them. They share the B8 assembly coordinates at **Explode = 0** and match the B7 parts. The 3 × 10 mm stainless spring and mounting fasteners are separate hardware. For printing, orient each part using the [slice guide](SignalSnagger-B8-Slice-Specifications.pdf).

Each STEP file reopened as one closed solid in millimeters and passed FreeCAD's extended geometry check. The box and lid use exact toroidal corner surfaces to avoid spline approximation errors on import. The reimported solids matched the assembly in both directions of a Boolean difference check. Both lid stops engaged at 0.25 mm with the button centered. The 1.20 mm press, 1.80 mm slide, return and lift cleared in the sampled motion test. Check the actual spring return, free play and retention on printed parts.

### B8 slice checks

Open the **[rear](SignalSnagger-B8-Rear-MK3S.3mf)** and **[front](SignalSnagger-B8-Front-MK3S.3mf)** separately as **projects** in PrusaSlicer. These are internal MK3S review projects for PETG and a 0.40 mm nozzle. They contain the B8 solids and support blockers. The remaining 12 jobs keep their B7 estimates. Do not mix in the 2V or 2W shell projects.

- **Rear G.** Rotate +90° about Z, mast to the left, antenna ends and both pads down. Center at X 125, Y 105. Keep the 0.20 mm first layer, 0.08 mm subsequent layers, four Arachne perimeters, six top and bottom layers, 30% stars, 2 mm outer brim, no skirt and zero elephant foot compensation. Use Snug supports everywhere at 35°, 50% XY separation, 2 mm closing radius, three top interface layers and 0.20 mm contact gap. The flat grip back is 3.657 mm above the sheet. Check adhesion and support removal across the back and shoulders, including the ends of the lid ridge. Clear both outer pin holes from both sides. Sampled bore widths are about 5.19 mm. No generated support crossed the sampled interior of either blind mast pocket.
- **Front S.** Rotate 180° about X, outside down. Keep 0.10 mm after layer one, Grid at 35°, a 3 mm brim and one skirt loop at 6 mm. Both projects have two drain blockers. Page 2 of the [guide](SignalSnagger-B8-Slice-Specifications.pdf) gives their sizes and bed coordinates. Without blockers, support entered the Ø2 mm drains. Reducing the angle to 20° or skipping bridges failed to clear both rear drains. Bed-only support left the retaining ridge unsupported. With the local blockers, no support crossed any of the four bores. Sampled mid-height widths are 1.99–2.00 mm rear and 1.97–2.00 mm front. Verify the bridge roofs and water flow.
- **Seat heights.** The CAD gap stays 1.625 mm. At all four boss pairs, the measured paths give (11.80 − 10.76) + (17.50 − 16.90) = **1.640 mm**, 0.035 mm over the modeled 1.605 mm PCB. A 0.10 mm rear trial gave 1.700 mm. Recheck after changing the slicer, material, orientation or layer heights.
- **Envelope and estimates.** Both 3MFs sliced from their embedded settings in fresh PrusaSlicer 2.9.8 sessions with no slicer warnings. Rear paths including brim and supports span X 10.92–239.08 and Y 3.07–206.94 mm on a 250 × 210 mm bed. The rear job uses 86.16 g in 18 h 00 min 18 s. Estimated support rises from 6.32 g across the two B7 jobs to **13.55 g**. The joined print takes about 2 h 24 min longer. The 11 receiver jobs total 206.65 g and 39 h 22 min 56 s. With the three compass jobs, allow 252.65 g and 47 h 03 min 08 s, excluding setup and cleanup.
- **Still open.** This is a two-project review, with no physical prints qualified. Confirm the actual machine, sheet and filament. Measure flatness, mating lips, PCB seats, buttons, dial, latch, drain flow and pin pullout. Run the [print verification checklist](../../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) for all jobs before handoff.

## Layout B7 concealed battery lid stops

**Design review only.** [Populated receiver](SignalSnagger-B7-202mm-Concealed-Latch.FCStd) · [Exploded latch](SignalSnagger-B7-Latch-Exploded.FCStd) · [Section drawing](SignalSnagger-B7-Latch-Guide.png) · [Slice specifications](SignalSnagger-B7-Slice-Specifications.pdf) · [Job results](SignalSnagger-B7-Slice-Results.csv)

Only the sliding lid changed from B6. Keep the [B6 box and recessed pins](#layout-b6-recessed-battery-attachment), stepped button and 3 × 10 mm stainless spring. The rectangular opening measures 8.75 × 9.00 mm at the outside and tapers to 6.95 × 7.20 mm. The extra space beside the pad lets the lid slide 1.80 mm while the pad is held flush.

![Outside and inside of the lid, with sections showing both ends of the 0.25 mm free travel](SignalSnagger-B7-Latch-Guide.png)

Two pockets on the underside each measure 4.25 × 1.82 mm and are 1.05 mm deep. The 0.80 mm steps on the button enter these pockets. Moving the two opening stops 0.15 mm closer to the steps reduces travel from 0.40 to **0.25 mm** with the button centered. The box already stops the lid in the closing direction. Keeping 0.40 mm on the opposite pocket faces gives the button room to return. Pressing the pad 1.20 mm clears both steps by 0.40 mm before sliding.

### B7 inspection and fit

- **Full receiver.** Set **00 Inspection → Explode** to 0 for measurements and exports. Both drawings reopened. The assembly contains 275 components and 1,377 solids. The other 274 components retained their geometry and expressions. The changes cleared the assembly at all three rod settings and the exploded views recomputed.
- **Latch.** Select **00 Inspection** in the latch drawing. Compare **Stage 0** (fully seated) with **Stage 5** (first contact). Stages **1, 2, 3** show the press, slide and lift. **4** is exploded. Toggle **Cutaway** and use **V, F** to fit the view. All six stages worked in both views. The section drawing cuts through one locking step at Y = 84.15 mm.
- **Motion.** Each step touched its stop at 0.250 mm and blocked further travel at 0.251 mm with the button fixed. The press, slide, return and lift checks passed at 25, 37, 13 and 33 positions respectively. The [B5 fingertip checks](#b5-geometry-checks) gave the same results, including 0.075 mm minimum clearance for the largest centered sphere. Measure the actual play under light pressure. Guide clearance, flex, print variation and off-center presses can change it.

### B7 slice checks

PrusaSlicer 2.9.8, MK3S, PETG, 0.40 mm nozzle. The lid and button were meshed again from the saved assembly and sliced separately. The other 13 jobs retain the [B6 results](#b6-slice-checks). The PDF and CSV include all 15 jobs. These are trial estimates.

- **Lid only, profile D.** Outside down, long edge parallel to X, 0.20 mm first layer, 0.10 mm thereafter, four Arachne perimeters, 30% stars, six top and bottom layers and a 3 mm outer brim. Use Snug supports everywhere at 35°, 50% XY separation, 2 mm closing radius, three top interface layers and a 0.20 mm top contact gap. The opening and both pockets stayed clear. The two hooks and opposite tongue still need support removal. Grid at 35° and automatic detection both put some hook support over the pocket edges. Snug reduced estimated support from 0.30 to 0.10 g. The lid job totals 8.88 g and 1 h 43 min 53 s.
- **Fit after slicing.** Print the button on its broad side with profile F. At three sections per step, the nominal toolpath edges put each stop at X = 30.55 mm and the centered button edge at X = 30.80 mm in assembly coordinates. The 0.25 mm gap held across all ten pocket layers. The 2.20 mm lid has 1.20 mm of material under the pockets in the slice, leaving 1.00 mm depth and 0.20 mm clearance above each step. Inspect the edges for strings, seam bumps and first-layer flare before fitting.
- **Before printer handoff.** Use a dummy pack to test both ends, measure free travel, then press, slide, release and lift. Reverse the sequence and check that the pad returns without help. Repeat after cycling and warm storage. Confirm hardware, printer, sheet and filament, then prepare and reopen the target 3MF projects and repeat the [print verification checklist](../../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist). Physical fit and production settings remain unverified.

## Layout B6 recessed battery attachment

**Design review only.** [Populated receiver](SignalSnagger-B6-202mm-Recessed-Pins.FCStd) · [Exploded attachment](SignalSnagger-B6-Battery-Attachment-Exploded.FCStd) · [Illustration](SignalSnagger-B6-Battery-Attachment.png) · [Slice specifications](SignalSnagger-B6-Slice-Specifications.pdf) · [Job results](SignalSnagger-B6-Slice-Results.csv)

The **B6 battery box and B6 antenna housing go together**. Four of Robert's V2 split pins and four locking strips replace the battery dowels and adhesive patches. The new mounting pads nest inside the battery box, leaving the outside free of side tabs. The [stepped release](#layout-b5-stepped-battery-release), lid, button and stainless spring carry over. The separate [grip and antenna lid pins](#pin-retention) still require retention.

![Exploded attachment with a section through an outer split pin](SignalSnagger-B6-Battery-Attachment.png)

### FreeCAD inspection

- **Full assembly.** Use **00 Inspection** to change **Rod Length** or **Explode**. The 202 mm housing accepts the [three trial rods](#layout-b2-common-housing). Set **Explode** to 0 before measuring or exporting parts. The full assembly separates groups for inspection. Follow the attachment drawing for insertion direction.
- **Attachment drawing.** It opens exploded at 100. Select **00 Inspection** and set **Explode** to 0. Enable **Section** to see both rows of catches. **Internals** shows the cell, leads, liner, copper, winding and ferrite at 0. Section solids are for inspection only.
- **Verification.** Both files reopened. The ten complete attachment parts match the receiver. The assembly contains 275 components and 1,377 solids. The other 265 components retained their geometry and expressions. No new interference appeared at the joint with 101.60, 152.40 or 190.50 mm rods. The B5 button press, lid slide, spring return and lift checks passed again.

### Seats and assembly

All dimensions are in mm. X and Y refer to the assembled receiver.

| Location | Construction |
| --- | --- |
| Outer pair, X ±21.10 and Y 72.30 | Both pins move inboard to clear the B5 latch partition. Two Ø9.10 pads extend 2.20 into Ø9.70 pockets. The local back wall is 4.183 thick with 1.80 to the shoulder, including a 0.25 entry chamfer. The two outer ends extend 1.50 farther back to print flat with the pads. The assembled envelope and rod depth stay unchanged. |
| Mast pair, X −5.35 and +5.25 at Y 94.70 | Enclosed catch pockets with tapered roofs flank the sense wire. |
| All four joints | Ø5.10 split shank, Ø5.20 hole, Ø6.30 across catches and Ø6.90 catch pocket. The 4.50 seat spacing leaves 0.20 nominal axial play. Heads sit 0.25 below the seat rims when fully inserted. |

The outer tips sit 0.433 below the antenna floor, 0.533 from the PET liner and 0.724 from the copper shield. Check for liner sag over the pockets. The box clears the pack by 1.30, the sense lead by 0.338 and the power leads by 0.545. The pin and strip clearances to the pack and sense wire are 1.55 and 2.57.

1. Test an outer joint and a mast joint first. Clear both sides of the holes and check each split, strip and barb. Do not force a tight pin. Test pullout on a spare set.
2. Bring the empty housings together. Seat all four pins from the battery side. Confirm flat contact, both catches, wire access and clear liner seating before inserting any strip.
3. Push each strip solid end first through the pin head with a narrow tool. The strips prevent the two halves from folding inward. Treat this as permanent. Install the liner, shield and rod after locking. Check routing with a dummy pack before fitting the battery.

### B6 slice checks

Use the [B6 job table and profiles](SignalSnagger-B6-Slice-Specifications.pdf) and [per-job measurements](SignalSnagger-B6-Slice-Results.csv). The earlier 2W estimates predate the internal pins. PrusaSlicer 2.9.8, MK3S, PETG, 0.40 mm nozzle, four perimeters and 0.20 mm first layer. The 15 selected job previews fit the 250 × 210 mm bed including adhesion and support paths. These are trial settings. No printer-specific 3MF package or production run has been qualified.

- **Box and housing.** Use 0.10 layers, opening up, with the two antenna pads and both ends on the bed. Grid supports at 35° gave about 1.29 g for the box and 5.58 g for the housing. The raised pads alone had required about 8.56 g for the housing. Automatic supports gave 1.26 g and 5.28 g for B6. Both settings placed support in the outer holes. Check for remnants before testing. The button guides and spring bore stayed free of generated support.
- **Pin fit.** Use separate 0.12 layer jobs with 40% cubic infill, no brim and no supports. Use Classic for the pins and Arachne for the strips. Arachne flagged loose pin extrusions in the unsupported trial. Check the short bridge above each head slot even with Classic. The sampled toolpaths gave 5.16 to 5.19 across the bores and 5.09 to 5.10 across the pin shanks. Each strip had two 0.60 prong paths at the sample line on all 14 layers. Print variation can consume the clearance.
- **PCB seats.** The 1.625 CAD gap is unchanged. With both shells at 0.10 the sampled gap was 1.600. Use a 0.08 grip and a 0.10 front panel. Relative to the mating lips, the four gaps each measured (8.12 − 7.08) + (17.50 − 16.90) = 1.640 across the toolpaths, leaving 0.035 over the modeled board. Inspect the grip's tapered shoulder tips, which end about 0.30 short in this slice, and measure the four printed pairs.
- **Wheel.** Classic avoided the wall-direction errors seen with Arachne. Check both splash rings, rotation and push travel with the installed encoder.

Verify insertion force, joint play, lock retention, alignment, support cleanup, splash entry and antenna performance on physical parts. Repeat the [print verification checklist](../../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) for the target printer.

## Layout B5 stepped battery release

**Design review only.** [Populated receiver](SignalSnagger-B5-202mm-Stepped-Release.FCStd) · [Exploded latch](SignalSnagger-B5-Latch-Exploded.FCStd) · [Illustrated guide](SignalSnagger-B5-Latch-Guide.png)

The **6.20 × 3.60 mm pad** gives the finger a broad surface to press. Two smaller steps beside the pad lock the lid against sliding. They engage by 0.80 mm. Pressing the pad 1.20 mm brings it flush with the closed lid and clears the steps by 0.40 mm. The flared window lets the lid move past the pad. The lid hooks, opposite tongue, grease groove and battery partition retain their B4 geometry.

Use the **B5 box, B5 lid and B5 button together**. The [B4 stainless spring](#hardware-and-clearance-checks) carries over. Install the 3 × 10 mm coil in the central blind well, press both snap feet straight into their guides and confirm that both engage. The pitched feet meet 45° shoulders across the guides. The slopes run across the width of each foot, perpendicular to the direction the arms flex. The spring returns the button. The two arms only need to flex during installation.

### Inspect the B5 latch in FreeCAD

In the exploded drawing select **00 Inspection - Stage and Cutaway** and change **Stage** in the Data tab. Clear **Cutaway** and press **V, F** to see the entire box and lid. The three coil shapes represent one spring. Use the populated model at **Explode = 0** for measurements and part exports.

| Stage | Action | Spring length | Nominal force |
| --- | --- | ---: | ---: |
| 4 · Exploded | Inspect the flared opening, locking steps, snap feet and blind well. | 10.00 mm | 0 N |
| 0 · Latched | The pad stands 1.20 mm above the lid. The steps block sliding. | 9.50 mm | 0.25 N |
| 1 · Pressed | Press until the pad is flush. The rim around the spring bore stops travel. | 8.30 mm | 0.85 N |
| 2 · Slid | Hold down and slide 1.80 mm toward the button end. The ramps let the lid rise 0.20 mm. | 8.30 mm | 0.85 N |
| 3 · Lifted | Release the pad, then lift the lid clear. Both snap feet keep the button captive. | 9.50 mm | 0.25 N |

To close, lower the lid with the 1.80 mm offset. Press the pad and slide the lid home. Release it and confirm both ends are secure. Forces use the nominal 0.50 N/mm rate before friction. Coil count and end turns are illustrative.

### B5 geometry checks

- **Access.** B4 required a fingertip to reach about 2.20 mm into a 4.44 mm throat to clear the lid. The B5 window is 6.95 × 7.20 mm across its center with a 1.15 mm deep flare and extra slots for the locking steps. At the end of the slide the pad is 0.20 mm below the raised lid. Centered rigid spheres of 8, 13.2 and 18.7 mm radius touching the fully pressed pad cleared the lid at all 37 slide positions. Minimum gaps were 0.431, 0.188 and 0.075 mm respectively. The last gap is small relative to print variation. This checks reach only. Try actual fingers, including off-center presses and gloves.
- **Operation.** The button and spring envelope cleared 25 press positions. The lid cleared all 37 slide positions at both 1.00 and 1.20 mm press, 13 positions as the button rose to the shifted lid and 33 lift positions as the button returned. The model blocked premature sliding, outward pull and overtravel. The two feet overlap their shoulders by 0.55 mm each. A simplified bending estimate for installation gave about 0.59 mm inward movement per arm at the peak and 0.25 mm minimum clearance to the post. Actual snap force, arm durability and ease of removal remain untested.
- **Assembly.** Both documents reopened. All five stages worked in both views. The full receiver has 275 components and 1,377 solids. Only the box, button and lid changed from B4. The other 272 components and the three supported rod settings passed comparison checks. Box clearance remains 1.30 mm to the battery, 0.338 mm to the sense lead and 0.545 mm to the power leads. The separate [case pin issue](#pin-retention) remains open.

### B5 preliminary slice checks

PrusaSlicer 2.9.8, Original Prusa i3 MK3S, 0.40 mm nozzle, PETG, Arachne, four perimeters, 0.20 mm first layer and **0.10 mm subsequent layers** for the first fit trial. Slice the full solids individually. The checks used grid supports everywhere, no support blockers and both 35° and automatic overhang detection. Additional automatic tests used 0.15 and 0.20 mm subsequent layers.

| Part | Bed face | Toolpath inspection |
| --- | --- | --- |
| Box | Battery opening up | B4 had 17 support layers beneath each flat shoulder in the 35° test. With the B5 pitched shoulders, no support or bridge paths appeared inside the snap wells or spring bore. Both sides of each roof build inward. |
| Button | Broad flat side down, arms parallel to the bed | No generated supports. Inspect the 1.10 mm arms, roots and tapered feet. Clear any brim carefully. |
| Lid | Exterior down | No generated support inside the flared access window. Check the locking edges and clean up the separate hook and tongue areas. |

The box and lid still use support elsewhere. Check for stray strings, seam bumps, corner sag and first-layer flare on the actual printer. Other slicers and printer profiles need their own review. These are temporary study slices. No B5 3MF or production job has been qualified.

Print the three parts first and use a dummy battery. Check finger access, accidental release against the raised pad, return after cycling, both lid ends, grease imprint and drainage from the release area. Compare antenna tuning, nulls and compass readings with and without the steel spring. Follow the [print verification checklist](../../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) before a printer handoff.

## Layout B4 snap-in battery release

**Design review only.** [Open the populated receiver](SignalSnagger-B4-202mm-Snap-Button.FCStd) · [Inspect the exploded latch](SignalSnagger-B4-Latch-Exploded.FCStd) · [View the illustrated guide](SignalSnagger-B4-Latch-Guide.png)

B4 replaces the B3 leaf with a **separate PETG button and one 304 stainless compression spring**. The button snaps into the battery box without a bonded guide, screw or return pad. It stays captive when the lid comes off. B4 keeps the B3 lid, the wall inside the grease groove and the two hooks and opposite tongue that hold the lid down. The button blocks sliding. The [case pin retention issue](#pin-retention) is separate.

### Inspect the mechanism

In the exploded file, select **00 Inspection - Stage and Cutaway** and change **Stage** in the Data tab. Clear **Cutaway** and press **V, F** to see both ends. The three coil shapes show one spring at different lengths. The exploded spacing separates the parts for inspection. Use the full receiver at **Explode = 0** to measure assembled parts. The button and spring are grouped under **10 Snap-in battery release** and follow the box when the receiver is exploded.

| Stage | Action | Spring length | Nominal spring force |
| --- | --- | ---: | ---: |
| 4 · Exploded | Place the coil in the blind well. Press the two ramped feet straight into the guides until both catch. Check return before installing the lid. | 10.00 mm free | 0 N |
| 0 · Latched | The button sits 0.75 mm below the outside lid face and projects 1.45 mm into the opening. | 9.50 mm | 0.25 N |
| 1 · Pressed | Press 1.90 mm to the stop around the well. The nose clears the lid underside by 0.45 mm. | 7.60 mm | 1.20 N |
| 2 · Slid | Hold the button down and slide 1.80 mm toward the button end. The ramps release 0.20 mm of draw-down. | 7.60 mm | 1.20 N |
| 3 · Lifted | Lift the lid clear, then release the button. To close, press again, lower the offset lid and slide it back. Check engagement at both ends. | 9.50 mm | 0.25 N |

### Hardware and clearance checks

- **Spring.** [Uxcell a20110600ux0247](https://www.harfington.com/products/p-1052581) or equivalent, Ø3.00 mm outside, Ø0.30 mm wire, 10.00 mm free length, 0.50 N/mm. Confirm cost at or below $1 per spring and check actual dimensions and rate before a batch order. Coil count and end turns are illustrative. Forces assume the listed linear rate and exclude friction. The Ø3.80 mm blind well is 7.60 mm deep. The seat is 0.70 mm higher than the B2 pad seat, giving 0.50 mm preload.
- **Button.** The 3.60 mm wide body slides in a 4.04 mm guide. Each 1.10 mm arm has a 0.90 mm root radius and 0.55 mm nominal engagement under a shoulder. An approximate cantilever calculation allows 0.59 mm inward deflection at each shoulder during installation with about 0.32 mm clearance to the center post. The arms straighten once seated. The coil supplies the return force. Treat the snap as a one-time installation until removal has been tested.
- **Motion.** The button and Ø3.00 mm spring envelope cleared 39 press positions. The depressed latch cleared 37 slide positions, nine lift heights and 20 return positions with the lid raised. A 0.55 mm slide with the button up, a 0.10 mm outward pull with the lid off and a 0.10 mm overtravel trial all produced the intended interference. These are nominal geometry checks.
- **Receiver.** The populated model has 275 components and 1,377 solids. The box, button, lid and spring each meshed as one closed component. The new parts cleared the rest of the assembly. Minimum box clearances remain 1.30 mm to the battery, 0.338 mm to the sense lead and 0.545 mm to the power leads. The seated spring is about 15.0 mm from the ferrite. The [common housing](#layout-b2-common-housing) still adjusts for the three rod lengths. The Rev 0.4 PCB, bare programming pads, Ø46.8 mm wheel and deployed compass carry over.

### First print and bench review

Print the B4 box opening up, the button on a flat side with both arms in the bed plane, and the matching lid exterior down. Use the full solids from the populated file. The cutaway is for inspection only. Check the sliced 1.10 mm arms and fillets, the small retaining lips across the 4.04 mm guide, the free bore and both slots. Look for sag, trapped support and first-layer flare. No B4 printer profile or slice has been validated. Follow the [print verification checklist](../../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist).

Try a dummy pack first. Verify fingertip access at full travel, positive snap engagement, return after holding, repeated operation, resistance to impact and closure at both ends. Inspect the grease imprint and check for water trapped in the blind pockets after a splash test. Compare antenna tuning, nulls and compass headings with and without the spring before bonding the box to the antenna housing.

## Layout B3 integral PETG battery release

**Design review only.** Open the [complete B3 receiver](SignalSnagger-B3-202mm-Integral-Spring.FCStd) or the [exploded battery latch](SignalSnagger-B3-Latch-Exploded.FCStd). The receiver retains B2's 202 mm common housing, adjustable rod length, populated PCB, leads, Ø46.8 mm wheel and deployed compass. The battery box and its matching lid replace the B2 pair. The other 271 components are unchanged. The [case pin retention issue](#pin-retention) remains open.

### Inspect the latch

In the exploded drawing select **00 Inspection - Stage and Cutaway**. Change **Stage** in the Data tab. Clear **Cutaway** and press **V, F** to fit the complete box and lid. The drawing switches between relaxed and deflected versions of the same box. Use the relaxed box and matching lid in the full receiver as the part geometry.

| Stage | What to inspect |
| --- | --- |
| 4 · Exploded | The orange leaf and oval button, purple stop and green ledges are part of the box. The blue hooks are part of the lid. The colors identify features of the two prints. |
| 0 · Latched | Two 7 mm hooks overlap the ledges by 1.30 mm. A 29 mm tongue holds the opposite end down. The button prevents the lid from sliding. The spring is relaxed. |
| 1 · Pressed | The leaf bends inward until it touches the rounded stop at 1.90 mm of nominal travel. The hooks still hold the lid down. |
| 2 · Slid | Hold the button in and slide the lid 1.80 mm toward the button end. The ramps release 0.20 mm of draw-down and the hooks clear by 0.50 mm. |
| 3 · Lifted | Lift the lid clear before releasing the button. To close, depress the button, lower the offset lid and slide it back until the button rises into the opening. Check both ends for retention. |

### Geometry and checks

- The 19 × 4.2 × 1.2 mm leaf blends into its anchor with 1.2 mm radii. Its 3.70 × 2.40 mm oval tip sits 0.25 mm toward the anchor from the Ø4.44 mm lid opening center. This allows the tip to tilt through the opening. The tip sits 0.80 mm below the outer lid face at rest. The latch needs no separate plunger, return pad, guide ring or adhesive.
- A 1.80 mm wall separates the release pocket from the battery. The lid's 0.90 mm wide, 0.30 mm deep grease groove turns across that wall. The full groove footprint bears on solid material when seated. Check for a continuous grease imprint and water migration on a printed sample.
- B3 reopened with 273 visible components and 1,375 solids. Both revised parts passed FreeCAD shape checks and meshed individually as closed solids. Minimum modeled distances to the box were 1.30 mm for the battery, 0.338 mm for the sense lead and 0.545 mm for the power leads. The spring itself stays 6.70 mm from the battery.
- The deflected view approximates a cantilever with a rotating tip. At 39 sampled press positions the tip cleared the lid by at least 0.30 mm. The depressed latch cleared the slide at 37 positions and the lift at nine heights. Trying to slide 0.40 mm without depressing the button produced interference as intended. The stop contacted at 1.90 mm and blocked a 2.05 mm trial. These checks establish modeled motion only.

### Print and bench checks still needed

Start with the box opening up and the lid exterior down. At 0.20 mm first layer and 0.10 mm subsequent layers the straight leaf spans 12 sampled layer centers in CAD. Check the actual toolpaths for continuous strands along the leaf, full root radii, and removable support below the free end. The narrow space above the stop is especially sensitive to fused support. Do not use an earlier 3MF for B3. No B3 slicer project has been validated.

Print the box and matching lid before a complete receiver. With a dummy pack, check finger access, return after a long press, full hook engagement, accidental opening, warm storage, repeated cycling, drop resistance and splash entry. A broken spring would require replacing the box, so test durability before bonding it to the antenna housing. Follow the [handoff checklist](../../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist).

## Layout B2 common housing

Open the **[populated B2 receiver](SignalSnagger-B2-202mm-Common-Housing.FCStd)** in FreeCAD. The 202 mm antenna housing and lid stay the same for 4-, 6- and 7½-inch rods. The grip, panel, battery box, Ø46.8 mm wheel and joints carry over from B1. The liner and open copper shield span the common housing. The trial winding stays centered.

Select **00 Inspection - Rod Length and Explode** in the tree. In the Data tab change **Rod Length** in millimeters. The two end caps and intermediate saddles move with the rod, and the two foam spacers resize. Set **Explode** to 60 to inspect the assembly and back to 0 before measuring. The length setting has no automatic limit. Use the tested values below for comparison.

| Rod | Rod Length | Nominal spacer at each end |
| --- | ---: | ---: |
| [R61-050-400](https://www.amidoncorp.com/r61-050-400/) | 101.60 mm | 47.80 mm |
| [R61-050-600](https://www.amidoncorp.com/r61-050-600/) | 152.40 mm | 22.40 mm |
| [R61-050-750](https://www.amidoncorp.com/r61-050-750/) · default | 190.50 mm | 3.35 mm |

**Why 202 mm?** The chosen 7½-inch maximum keeps the receiver 114 mm narrower than the 12-inch trial. The 199 mm interior allows 4.25 mm at each end of the default rod, including a 0.90 mm cap wall. Measure the rod and trim the spacers before assembly. The Ø12.8 mm cap bore gives just 0.05 mm radial clearance at nominal Ø12.7 mm. Check cap compliance and saddle contact against the actual diameter.

**Verification.** The file reopened with 277 visible components and 1,379 solids. The changed parts showed no interference at the three lengths above or at 101, 127 and 140 mm. A 193.5 mm trial also cleared with 1.85 mm spacers. At 80 mm both intermediate saddles overlap the winding. Do not use that earlier study length with this support arrangement. The lid cleared the housing and front panel through 30° at 35 sampled angles. Check flex, pin loads, balance, winding clearance, tuning and directional response with hardware.

**Bed fit.** Each shell meshed as one closed component. The flat housing projects to 202 × 80.26 mm and the lid to 202 × 25.66 mm. Either fits straight across a 250 × 210 mm or 256 × 256 mm bed. Check excluded areas, brim, support, warping and toolpaths in the target slicer before printing. Earlier slice estimates exclude B2.

### Pin retention

**B6 and B7** use locked split pins for the battery joint. The four exposed grip and antenna lid pins retain the separate B2 through B5 design and its limitations below.

In B2 through B5 the two grip pins and two antenna lid pins can all slide out if left unbonded. Their Ø2.00 mm shanks have 0.16 mm radial clearance in Ø2.32 mm holes. The heads stop inward motion only. A sweep along each withdrawal axis found no physical obstruction. The modeled adhesive surrounds 1.75 mm of each grip pin and 1.95 mm of each lid pin in the outer wall. Pull-out strength is untested. Evaluate a captive keeper for the serviceable lid and positive retention for the grip before field use. The four battery box dowels are enclosed in blind sockets once the joint is bonded. The main front panel still uses four screws.

## Layout B1 populated assemblies

Open the **[101 mm receiver](SignalSnagger-B1-101mm-Populated.FCStd)** or the **[140 mm receiver](SignalSnagger-B1-140mm-Populated.FCStd)** in FreeCAD. Select **00 Exploded view** and change **Explode** to 60 for an inspection view. Return to 0 before measuring. The displacement separates groups for viewing. It does not simulate assembly order. The components are individual solid models with the populated Rev 0.4 PCB, wiring and deployed 50 mm compass. The programming header remains unpopulated.

**Design review only.** B1 adds the following joints to the earlier Layout B study. Both rod lengths use the same grip, battery box, panel, measuring-tape mount and pin locations. Choose the rod length before bonding the module. Changing an assembled receiver would require releasing the bonds.

| Connection | Assembly and retention |
| --- | --- |
| Battery box to antenna housing | Four Ø2.20 × 4.50 mm nonmagnetic dowels in blind Ø2.54 mm sockets locate the box. Four recessed 0.20 mm bond areas keep adhesive away from the lead openings. No pins enter the rod cavity. |
| Housing to grip | Slide the two tongues 6.50 mm into the grip shoulders until seated. The grip supports the housing directly. Insert a Ø2 mm nonmagnetic cross pin from each side. Bond only at the outer cheeks. Route the leads through the open center after seating. |
| Front panel and wheel | The four existing case screws hold the panel. Both splash rings are integral. The lower outlet stays open. Install the stepped Ø46.8 mm wheel after securing the panel. The underside recess runs from radius 18.10 to 21.40 mm and reaches 2.60 mm depth. Each rim edge is 2 mm farther inboard than on the study wheel. |
| Antenna lid | Engage the long upper hook and swing the free edge down over the panel. A lug enters each pair of external ears. Insert the two Ø2 mm side pins and retain them at the outer cheeks. A removable bond here would allow later lid service. |
| Battery door | A 29 mm tongue and two 7 mm hooks hold both ends down. A recessed captive plunger blocks reverse travel. To open, press the release, slide 1.80 mm toward the button end, then lift. A shoulder limits button travel to 1.90 mm. The guide bonds into the blind pocket. The return pad is a trial compressible insert. The grease track loops around the release. |

**Longer rods.** With a Ø12.8 mm rod, extending each end by 19.5 mm increases the housing width from 107 to 146 mm. The longer assembly includes a longer lid, PET liner, open shield and liner bonds. The soft caps and end bonds move outward. The same trial winding stays centered. Verify electrical tuning, directional response, bending loads and balance before adopting a length.

### B1 checks and remaining tests

- Both native documents reopened with 274 named components and 1,377 solids each. The exploded view returned to its original placements. The revised housing, covers, door, thumbwheel, button and guide each meshed as a single closed component.
- The populated clearance check found only the four existing screw threads engaging the front pilot holes. Closest modeled clearances were 0.338 mm at the sense lead, 0.445 mm at the power leads and 1.30 mm at the battery. The longer rod retained 0.50 mm from winding to foil and 0.06 mm from cap to liner.
- Both lids cleared the housing and panel at sampled angles through 30°. The grip slide cleared at 27 positions, the door at 37 slide positions and nine lift heights with the release depressed. The extended button blocked reverse sliding. The wheel cleared the integral guards at 0.80 mm push, with 0.35 mm minimum side clearance at the hub.
- Print and exercise the joints first. Check pin fit and pull-out, adhesive compatibility, twist at the rod ends, door release force and wear, grease contact, encoder return, rim reach and splash paths. Verify the return pad material, preload and recovery. The earlier support estimates exclude these joints and the integral rings. B1 has no validated slicer project.

## Original split study

The original study compared layout A with the battery box on the grip and layout B with three separate parts. [B8](#layout-b8-integrated-rear-chassis) combines the rear grip and antenna chamber, keeping the battery box separate. Keep the [integrated 2W reference](../README.md) for comparison.

- [Study drawings and matched comparison](SignalSnagger-2W-Modular-Antenna-Comparison.pdf) cover the grip, battery box, cover, antenna lid and encoder splash collar.
- [PrusaSlicer estimates](SignalSnagger-2W-Slice-Estimates.csv) include the individual jobs and the 80, 101 and 140 mm rod trials. For the 101 mm trial, support estimates fell from 62.94 g for integrated 2W to 2.00 g for B before adding joints. The estimates exclude unchanged accessories.

The comparison covers the original split studies before adding B1's joints. Use the assemblies above for the revised geometry.

## Review Robert's printed parts

Download the [three-page inspection checklist](SignalSnagger-2W-Robert-Parts-Review.pdf) to print or fill in locally. Save a copy for each set. Robert's V1 is the original integrated 2W print. His V2 separates the battery box but keeps the rod housing on the grip. It can show how the separate box prints and fits. The proposed joint between the rod housing and grip still needs its own test.

**Charles's review of the prints.** The V2 surface finish was much improved. The pinned joints felt rugged, the assembled case felt solid and chassis warping appeared minor. The extra parts and pins added a manageable amount of work. These observations favor trying B. Assembly time, distortion and joint strength have yet to be measured. Both battery doors need work. Charles liked the stepped grip and questioned the loss of its outer water channel and the height of the rim.

The checklist below covers the full inspection. Record measurements and bench results separately from these observations.

- [ ] **With Robert, page 1.** Compare finish, warping, closure and battery lid draw-down. Record trimming, reprints and hands-on time per usable set. Photograph defects with a scale before cleanup.
- [ ] **Empty V2 shells, page 2.** Inspect the locked pins and measure the cavity at both ends. Use a soft dummy and stop at first contact. Leave the ferrite and shield out and never use screw pressure to close a gap.
- [ ] **At the bench, page 3.** Check the board seats, switch closure and return, wheel, battery leads, sense wire, jack and drains with matching hardware. Mark missing checks as untested. Record the results and layout choice in the [enclosure roadmap](../../../../Docs/enclosure-study/ROADMAP.md).

## V2 antenna clearance

**The parts review confirmed that V2 lost antenna depth.** [B8](#b8-inspection-and-fit) keeps the full-depth interior. Moving the pins alone leaves too little room at both ends of V2. The dimensions below come from CAD. Record actual measurements separately.

The comparison aligns Robert's V2 STEP assembly with the [populated 2W model](../SignalSnagger-2W-Dual-Lock.FCStd) using the unchanged battery lid and tape clamp. The section follows the 101 mm rod axis at Y = 80.204 mm in 2W coordinates. The letters match the inspection map on page 2.

| Area | CAD finding | What to check |
| --- | --- | --- |
| A · Cap pins nearest the tape | The floor-to-head gap is 13.72 mm for a 14.00 mm trial winding, a 0.28 mm shortfall. | Check both heads and the highest point of the insulated winding. |
| B · Outer battery box pins | Both pins and their raised mounts intrude into the space for the rod, PET liner and open copper shield. | Inspect both pads and pin tips for contact along the shield path. |
| C · Both rod ends | At X = ±46 mm the floor rises from Z = −8.567 to −6.500 mm. The ceiling stays at Z = 10.319 mm. This 2.07 mm rise leaves 16.82 mm for a 17.60 mm uncompressed cap. | Measure both ends. The nominal shortfall is **0.78 mm before the liner and foil**. Check the actual cap height and folded material thickness. |

For either layout, verify the full rod assembly with the liner, open shield and end supports in place in CAD before printing a revised housing. Keep the joint and its fasteners clear of that space. Do not assume the soft caps will absorb the shortfall.

## Encoder travel and water paths

The concern from the parts review is that the bridge joining the two splash rings might stop the knob before the push switch closes. The V2 collar also adds a seam and three holes through the cover. Switch operation and water entry still need bench checks.

![Pressed V2 wheel above the pinned collar and the original integral rings, showing the gap and the open pin slot](encoder-clearance.svg)

The [Bourns PEC12R data sheet](https://www.bourns.com/docs/Product-Datasheets/PEC12R.pdf) gives a switch travel of 0.5 ± 0.3 mm. The CAD check used 0.80 mm of straight travel, aligned the D flats and seated the V2 wheel against the end of the 25 mm shaft modeled for SW203. This puts the wheel 1.20 mm higher than the assumed position in the V2 STEP assembly, which omits the encoder.

| Wheel position and cover | Gap under the moving skirt at rest | Gap after 0.80 mm push |
| --- | ---: | ---: |
| V2 assembly position, pinned collar | 1.01 mm | 0.21 mm |
| Modeled 25 mm shaft, pinned collar | 2.21 mm | 1.41 mm |
| Modeled 25 mm shaft, original integral 2W rings | 2.20 mm | 1.40 mm |

On the modeled shaft, the closest sideways gaps are 0.35 mm between hub and inner ring and 0.47 mm between skirt and pin head. Tilt, print distortion or a different shaft or bushing could cause rubbing. Check actual hardware before changing the knob height.

The CAD section shows an open path from between the rings, around the locking strip and through the cover at each of the three pins. The path exists even with the strip installed. The amount of water that could enter is unknown.

1. **Try the stepped wheel on the original 2W cover first.** This combination clears in CAD and eliminates the three pin paths and collar seam. If the integral rings require too much support, test a separate guard seated in shallow recesses with solid cover material beneath them.
2. **Compare the two covers on the same unpowered board.** Check continuity at the bare switch, then with the knob installed. Press at the center and rim at several wheel angles. Verify closure, immediate release and free rotation. Check for witness marks on the bridge, pins and rings.
3. **Test splash entry separately.** On the empty case, place dry paper under the pin locations and around the shaft opening. Shield the shaft opening for the first trial to isolate the extra paths. Repeat with it exposed. Keep the drains clear.

## Stepped thumbwheel and outer channel

The comparison below uses the earlier Ø50.8 mm wheel. B1 and B2 use the Ø46.8 mm wheel described above.

**Keep the stepped grip and try restoring a recess underneath it.** The top of the rim stands higher, but its underside sits closer to the cover. Lowering the whole wheel would sacrifice push clearance.

![Radial sections of the original wheel, flat-bottomed V2 and a stepped wheel with a trial recess](thumbwheel-sections.svg)

These are CAD heights above the flat 2W cover at rest, with each wheel seated on the same modeled 25 mm shaft. The section runs toward the antenna through a solid part of the rim. Radius is measured from the shaft axis. The V2 STEP placement alone cannot establish ride height because the encoder is absent.

| Surface | Original 2W | Stepped V2 | Stepped with trial recess |
| --- | ---: | ---: | ---: |
| Highest point | 14.80 mm | 14.80 mm | 14.80 mm |
| Top of rim at 24.5 mm radius | 5.93 mm | 7.40 mm | 7.40 mm |
| Underside at 24.5 mm radius | 2.55 mm | 2.20 mm | 2.20 mm |
| Underside at 21 mm radius | 4.96 mm | 2.20 mm | 4.50 mm |
| Bottom of moving skirt at 17.5 mm radius | 2.20 mm | 2.20 mm | 2.20 mm |

V2 fills the recess between the rim and moving skirt. Water following the underside now has a continuous flat surface to the skirt. The smaller entrance might also admit less direct spray. The inner passages remain, and both fixed outer guards have a 3.2 mm outlet toward the jack. Geometry alone cannot decide which wheel sheds water better.

An in-memory FreeCAD trial cut a circular V-shaped channel from radius 18.10 to 23.30 mm into the V2 underside. Opposing 45° slopes meet at 20.70 mm radius, 2.60 mm deep, leaving 2.60 mm of material above the apex. The resulting single valid solid retains the hub, skirt and outer grip. With a straight 0.80 mm push it clears the integral 2W cover, with 0.35 mm minimum side clearance at the hub. The reference parts are unchanged.

**Compare the three wheels on one cover.** Inspect the sliced channel, grip edges and skirt for missing walls, overhangs and trapped support. Use the same shaft stop and an empty case. Repeat the same splash upright and tilted, both at rest and while turning and pressing. Start dry each time. Check for retained water, drainage at the lower outlet and wetting of paper behind the shaft opening. Test the pinned collar separately so a leak through a pin cannot be mistaken for a difference between wheels.

## Screwless battery door

This earlier trial shows how the hooks engage. The [B3 latch](#layout-b3-integral-petg-battery-release) supersedes the preliminary release and grease track below.

**Use rigid hooks to hold both ends down and a recessed catch to block reverse sliding.** Keep the 29 mm tapered tongue at one end. Put two short hooks near the corners at the current screw end. All three engage in the same direction. To open, press the guarded catch, slide the lid 1.80 mm toward the former screw end and lift it off. This leaves no loose fastener.

![Proposed door with a long tongue, two hooks and a release outside the grease track, with sections of the sliding engagement](battery-door-trial.svg)

The FreeCAD trial copied two 7 mm sections of the existing tongue and mating ledge, shifted them 64.2 mm along X and centered them at Y = 77.5 and 101.0 mm in 2W coordinates. The ramps draw the lid in 0.20 mm over the last 1.30 mm of travel. The three pairs showed no solid overlap at 37 positions spaced 0.05 mm apart or at nine insertion heights. The new supports stayed 2.40 mm from the modeled battery, and the hook paths cleared the modeled leads and grease track.

The original trial modeled only hook engagement. B1 adds the button, guide, shoulder stop and return pad. Test a full-width box and lid with a dummy cell and leads. Check that the ramps seat together without binding, the grease leaves a continuous imprint and neither end lifts. Try wet or gloved operation, repeated changes, jostling and drops to check for wear and accidental release. Inspect the sliced hooks and ledges before printing.
