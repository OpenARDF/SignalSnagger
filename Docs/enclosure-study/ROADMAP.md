# SignalSnagger enclosure roadmap

## Next tests · Layout B on Robert’s X1 Carbon

**Design review only.** The [R1 package](../../FreeCAD/rod-antenna/X1C-R1/README.md) uses the 7½-inch rod, a 203 mm wide housing and a threaded encoder with wheel T. Start with the [paired track plate](../../FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1/00-First-plate/START-Track-pair.3mf). Review the results before requesting the complete shells. Record physical evidence separately from the predictions.

- [x] **Finish the drawings.** The flat rear, separate hooked lid, deeper outer battery seats, closed skirt joint and structural front cup are in the [six populated variants](../../FreeCAD/rod-antenna/studies/Layout-B/README.md). Each chamber gained 1 mm inside. Retain 18.886 mm depth. The alternative cup on the guard is archived.
- [x] **Prepare [Robert’s ZIP](../../FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1.zip).** The [requirements and decisions](../../FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1/AI-Handoff.md) support independent review. All 39 projects reopened and sliced with their own settings in Studio 2.9.2.65. See [print register](../../FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1/Print-register.csv) and [verification findings](../../FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1/Verification.md).
- [ ] **Get the first print result.** Confirm 0.4 mm nozzle, PETG Basic and sheet. Inspect both ramps before cleanup. Check ten slide cycles, peeling and binding. Request the actual 3MF, any changes, close-ups and a copy of the [results sheet](../../FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1/Bench-results.csv) or equivalent notes.
- [ ] **Dry-fit the encoder.** Check removable support in A03, washer seating, nut access and the actual shoulder height against the 6.72 mm sliced estimate. Verify free rotation, electrical closure and return under rim pressure with A05–A07. Qualify the A04 web separately before substituting C04.
- [ ] **Test the fasteners, corners and buttons.** Follow the [illustrated order](../../FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1/START-HERE.html). Test both pin depths and the antenna tip. Confirm the measured board fits the 1.600 mm sliced gaps without bowing. Confirm each switch closes before the PCB stop and releases reliably despite the deeper sliced recess. Try the tape clamp with a real bowed blade.
- [ ] **Test B01–B03 as a module after the track passes.** Confirm 0.25 mm nominal free movement, the 1.20 mm press and 1.80 mm slide. Check both pockets, spring dimensions, rate and cost (target ≤ $1), retention with the lid removed, warm storage, accidental opening, grease imprint, pack and leads. Use the R1 battery box.
- [ ] **Review before committing material to C01–C03.** Resolve any slicer substitutions or repair requests. Measure lift, joint noise, all four seats, chamber depth and shield clearance on a dry assembly. Exercise the controls. Compare time, support and finish to 2W on the same printer. Check the [physical trial criteria](#checks-for-each-physical-trial).
- [ ] **Validate splash and field performance.** Use an empty enclosure to check all four drains under tilt with the plug fitted. Check the LCD, jack, shaft and guard separately. Verify antenna tuning, nulls and sensitivity with the spring, tape and wiring fitted. Keep the compass on hold for a separate evaluation of support removal, locks, wheel clearance, magnetic error and breakaway force.
- [x] **Correct the [STEP diagnostics on 18 parts](https://github.com/OpenARDF/SignalSnagger/issues/87).** Use [STEP revision 2](../../FreeCAD/rod-antenna/STEP-R2/README.md) for CAD edits. All 38 sources and reimports passed. The separate backup front also passed. Robert’s R1 files remain intact.
- [ ] **Before production**, recheck on the target hardware and repeat the [enclosure handoff checklist](../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist). Preserve the R1 snapshot when creating a successor print package.

## On hold · Encoder funnel and tapered ring

Keep the integral cup in R1. **No funnel test is requested from Robert.** The [backup study and six populated FreeCAD assemblies](../../FreeCAD/rod-antenna/studies/Layout-B/Funnel-backup/README.md) are separate from his ZIP. A continuous taper eliminated automatic supports in the full front slice. It adds a separate washer seat for T and requires a shorter guard locator for both encoders.

Revisit only if the R1 cup has persistent problems with support removal, surface damage or washer seating. Check the actual encoder shoulder first. Both designs use the same shoulder height. If the backup is selected later, qualify the small sample, ring and matching locator before considering a full front or a new print package.

## Earlier work · B1 through B8 and Robert’s V2

B8 introduced the one-piece rear grip, antenna housing and mast. Its 202 mm common housing, battery box and MK3S estimates belong to that revision. R1 supersedes those print instructions. The following checklist records design history and optional comparison work.

- [x] **Build and inspect the [populated B8 assembly](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#layout-b8-integrated-rear-chassis).** Both grip joints and their pins are gone. All three rod lengths clear the integrated rear. See the [slice guide](../../FreeCAD/rod-antenna/2W/modular-antenna/SignalSnagger-B8-Slice-Specifications.pdf) and [two MK3S review projects](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#b8-slice-checks). The rear needs 13.55 g of support in the trial, up from 6.32 g across the separate B7 prints.

The B8 MK3S seat estimate was 1.640 mm. Use the R1 values above for the X1 Carbon.

[Download the printable, fillable parts checklist](../../FreeCAD/rod-antenna/2W/modular-antenna/SignalSnagger-2W-Robert-Parts-Review.pdf) · [V2 antenna clearance](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#v2-antenna-clearance) · [Encoder travel and water paths](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#encoder-travel-and-water-paths)

- **Original B through B7 · Separate battery box and antenna housing.** Print the grip on its back and the standard battery box with its opening up. Join the box to the selected antenna housing, then mount the pair to the grip. This gives both parts broad printing surfaces but adds a joint to assemble and seal.
- **A · Separate antenna housing only.** Keep the battery box integral with the grip. This saves a joint but leaves the back of the grip 22.4 mm above the bed with the battery rim down.

B2 through B8 used the same 202 mm antenna housing and lid for 4-, 6- and 7½-inch rods. The 7½-inch limit keeps the receiver compact.

- [x] **Model the [populated B2 receiver](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#layout-b2-common-housing).** The sliding grip joint, pinned antenna lid, blind battery box dowels, screwless door and Ø46.8 mm stepped wheel carry over from the length-specific B1 trials. The housing and lid fit flat on a 250 × 210 mm bed by footprint. Verify the slice before printing.
- [x] **Replace the [early lid pins](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#pin-retention).** The R1 lid hooks at the upper wall and the screwed front traps its central tongue. Verify physical retention in the upper joint and full-width tests.
- **Historical length constraint.** The 80 mm trial would require a different saddle arrangement. Measure the actual rod and trim the end spacers for each supported length.

- [x] **Compare preliminary slices.** For the 101 mm rod, estimated support for both shells and their replacement parts was 62.94 g for integrated 2W, 45.90 g for A flat, 13.45 g for A tilted 25° and 2.00 g for B. Both modular layouts used a separate antenna lid and encoder splash collar. These are matched PrusaSlicer 2.9.8 estimates for MK3S PETG before adding joint features. Robert's V2 is a different prototype.
- [x] **Check the original length-specific housings in FreeCAD.** The 80 mm, [101 mm](rod-receiver-2V.md#rod-and-shield-without-a-partition) and 140 mm trials fit the same central mounting area. Each used its own housing, lid, open copper shield and liner. The soft end caps touch the foil and have only 0.06 mm clearance to the liner. Verify the folds and winding on physical samples.
- [x] **Check Robert's V2 against the populated 2W model.** Two cap pin heads overlap the trial winding by 0.28 mm. Two battery box pins and their mounts interfere with the rod and shield. The V2 floor sits 2.07 mm higher at both rod ends. Each uncompressed soft cap is **0.78 mm taller than the cavity** even before adding the liner and foil.
- [x] **Record the first hands-on review.** Charles found a much better surface finish, rugged-feeling pinned joints and little apparent chassis warping. Assembly took more parts and effort but seemed manageable. Both battery doors need improvement. The stepped grip was appealing, with questions about water shedding and wheel height.
- **Earlier encoder comparison.** The V2 pinned collar added through holes. R1 uses a separate guard over a continuous front with the cup printed into it. Revisit the earlier profiles if the R1 splash trial shows pooling or leakage.
- **Optional comparison of [three thumbwheel profiles](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#stepped-thumbwheel-and-outer-channel).** Keep the same shaft and integral cover. Compare the original wheel, V2 and a stepped wheel with a 2.60 mm deep underside channel. Inspect the slice and check for retained water and shaft leakage while tilting, turning and pressing.
- [x] **Model the [B3 integral PETG spring](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#layout-b3-integral-petg-battery-release).** The battery box includes the release button, spring and travel stop. The matching lid carries the grease groove over a continuous wall inside the release pocket. The exploded drawing shows the five inspection positions.
- [x] **Model the [B4 snap-in release](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#layout-b4-snap-in-battery-release).** A 3 × 10 mm stainless compression spring returns the button. Two snap arms retain it in the box. The B3 lid and inboard grease groove carry over. The [guide](../../FreeCAD/rod-antenna/2W/modular-antenna/SignalSnagger-B4-Latch-Guide.png) shows the exploded parts and both working positions.
- [x] **Model the [B5 stepped release](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#layout-b5-stepped-battery-release).** The matching lid lets the raised pad move to flush while two lower steps disengage. Pitched shoulders eliminated generated support inside the wells in the [test slices](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#b5-preliminary-slice-checks). See the [exploded guide](../../FreeCAD/rod-antenna/2W/modular-antenna/SignalSnagger-B5-Latch-Guide.png).
- [x] **Model the [B6 internal battery attachment](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#layout-b6-recessed-battery-attachment).** Four V2 split pins and lock strips replace the adhesive and dowels. Recessed pockets preserve the rod depth. See the [exploded view](../../FreeCAD/rod-antenna/2W/modular-antenna/SignalSnagger-B6-Battery-Attachment.png) and [slice specifications](../../FreeCAD/rod-antenna/2W/modular-antenna/SignalSnagger-B6-Slice-Specifications.pdf).
- [x] **Model and slice the [B7 battery lid](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#layout-b7-concealed-battery-lid-stops).** Concealed stops behind the rectangular opening give 0.25 mm nominal travel before the stepped button catches. Profile D kept the pockets clear in the [MK3S trial](../../FreeCAD/rod-antenna/2W/modular-antenna/SignalSnagger-B7-Slice-Specifications.pdf).
- [x] **Prepare the [battery box, lid and pushbutton STEP files](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#b8-battery-step-files).** Exported the unchanged B7 parts from the populated B8 assembly with **Explode = 0**. Reopened each part, checked its geometry and repeated the latch motion test.
- [x] **Review the revised box, lid and release on the X1 Carbon.** The matching R1 projects reproduce 0.25 mm nominal slide at six sliced probes. Physical latch checks remain open above.

## 80m rod receiver · MK3 print projects for Jerry

**Design review only.** All six 2V projects sliced on the MK3 preset with a 0.4 mm nozzle. Jerry's [2S screenshots](rod-receiver-2V.md#lessons-from-the-2s-handoff) show that preset, while earlier G-code specified MK3S and 0.4 mm. Confirm the installed hardware before selecting either set for a print.

[Preliminary results and preview](../../FreeCAD/rod-antenna/studies/2V-MK3-review/README.md) · [Review package](../../FreeCAD/rod-antenna/studies/2V-MK3-review/SignalSnagger-2V-MK3-0.4-REVIEW.zip) · [Per-job measurements](../../FreeCAD/rod-antenna/studies/2V-MK3-review/MK3-slice-results.csv)

- [x] Prepare separate MK3 projects for the rear, front, door, wheel, button (two copies) and clamp. Retain the [MK3S reference](../../FreeCAD/rod-antenna/2V/Print/) and keep the support experiments separate.
- [x] Reopen all six projects from the ZIP in PrusaSlicer 2.9.8. The rear fits with its battery rim down and long axis along X. All four PCB seat gaps match the 1.640 mm reference. Two blockers per shell kept support out of all four drains.
- [x] Verify the review ZIP contents and checksums. Include the assembly, drawings, reference PDFs, MK3 settings, preview, results and checklist with outstanding items flagged.
- [ ] Confirm Jerry's printer model, nozzle, usable travel, build sheet, PETG and slicer version. Compare his saved rear project if available. Check the board layout, sense switches, encoder bushing and shaft against the [2V design](rod-receiver-2V.md#lessons-from-the-2s-handoff).
- [ ] Select the matching printer and hardware configuration. Resolve discrepancies, re-slice the final package and complete the [handoff checklist](../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) before recommending a print.
- [ ] Record actual material, time, support removal, fit and drainage separately from the estimates. Use the [physical trial checks](#checks-for-each-physical-trial) below.

## 80m rod receiver · Reduce rear chassis support material

**Status — Slicer comparison complete. Physical trials pending.** Keep the [matched 2V print set](../../FreeCAD/rod-antenna/README.md) as the reference. The goal is to reduce PETG and cleanup time per usable rear while preserving fit, surface quality and reliable printing.

[Findings and toolpath illustration](../../FreeCAD/rod-antenna/studies/2V-rear-support/README.md) · [All 64 setups](../../FreeCAD/rod-antenna/studies/2V-rear-support/Rear-2V-Slice-Comparison.csv) · [Industrial design record](rod-receiver-2V.md)

### Trial order

- [x] Compare orientations and support settings in PrusaSlicer. Save the three alternative projects, check the two rear drain blockers and compare chassis toolpaths.
- [ ] **Establish a reference with run 1.** Use the [specified flat rear](../../FreeCAD/rod-antenna/2V/Print/01-Integrated-rear.3mf) and [2V front](../../FreeCAD/rod-antenna/2V/Print/02-Combined-front.3mf). Record actual material, time, cleanup, underside finish and fit. Use a documented reference print if one is available.
- [ ] **Try [run 2, flat Snug at 5 mm](../../FreeCAD/rod-antenna/studies/2V-rear-support/Rear-2V-Flat-Snug-5mm.3mf) first.** Check whether the estimated 13.41 g and 47 minutes saved per rear survive cleanup and inspection. If the underside sags, try 4 mm Snug spacing (run 11) with the sheath and interface unchanged.
- [ ] **Evaluate [run 4, jack raised 25° with three towers](../../FreeCAD/rod-antenna/studies/2V-rear-support/Rear-2V-Tilt25-Three-Supports-Preview.3mf).** Confirm the 10 mm brim, all three towers and clear drains in Preview. Watch for lifting, tower movement and rocking during a monitored trial. Inspect the boss faces, seam and visible surfaces for layer steps. Estimated saving is 24.14 g of total PETG per rear, with about 17 minutes added.
- [ ] **Review the lighter tilted options if run 4 is stable.** Compare [run 3, original Grid supports](../../FreeCAD/rod-antenna/studies/2V-rear-support/Rear-2V-Tilt25-Grid-Preview.3mf) and the smaller support layouts in runs 22–23. Check the long unsupported span before printing. Skip the automatic Snug layouts that leave the raised grip unsupported. Record any reason to stop here.
- [ ] **Select or retain a profile.** Repeat the preferred setup to check consistency. Compare material and labor per acceptable part, including failed prints. Record the decision below. If a trial replaces the reference, update the rear 3MF, slice specifications, job totals, print sequence, design record and checksums together. Otherwise retain the current 2V files and record why.

### Checks for each physical trial

Use the same printer, nozzle, PETG, front shell and measured test board where practical. Record deviations. Open each 3MF as a project. Photograph the first layer, supports before removal and cleaned underside.

1. Weigh the cleaned rear and removed material separately. Record actual print time, cleanup time, failed attempts, sag, scarring and warping.
2. Check the mating seam, top hook and four screws with the original front. Measure the four PCB seat pairs individually. Verify that the measured board seats without bowing or rattling and the sense buttons return freely. Use the flat slice's nominal 0.035 mm play only as a reference.
3. Inspect the battery fit, lid travel, wire routes and jack clearance. Check both rear Ø2 mm bores after removing the supports. Verify all four corner outlets with the front installed and keep the jack unsealed. Run the [empty-case rain test](rod-receiver-2V.md#rain-test-before-powered-use) before powered use.

### Physical trial log

Add one row per attempt. Link measurement notes or photographs for the four seat gaps, board thickness, drain and fit observations. Include failed attempts when comparing resource use.

| Date and run | Clean rear / waste (g) | Print / cleanup time | Finish, fit and drain checks | Outcome and evidence |
| --- | --- | --- | --- | --- |
| Pending | — | — | — | No physical results recorded |

**Decision pending.** The flat 5 mm Snug project is the first alternative to test. The [2V slice specifications](../../FreeCAD/rod-antenna/2V/SignalSnagger-2V-Slice-Specifications.pdf) remain in effect.
