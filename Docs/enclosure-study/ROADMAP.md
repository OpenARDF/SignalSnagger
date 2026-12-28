# SignalSnagger enclosure roadmap

## Next investigation · Modular antenna compartment for the 80m receiver

**Layout B is the leading candidate. We will choose the layout after reviewing Robert's printed parts.** Keep the integrated 2W design as the reference during the review.

[Download the printable, fillable parts checklist](../../FreeCAD/rod-antenna/2W/modular-antenna/SignalSnagger-2W-Robert-Parts-Review.pdf) · [V2 clearance findings](../../FreeCAD/rod-antenna/2W/modular-antenna/README.md#v2-antenna-clearance)

- **B · Separate battery box and antenna housing.** Print the grip on its back and the standard battery box with its opening up. Join the box to the selected antenna housing, then mount the pair to the grip. This gives both parts broad printing surfaces but adds a joint to assemble and seal.
- **A · Separate antenna housing only.** Keep the battery box integral with the grip. This saves a joint but leaves the back of the grip 22.4 mm above the bed with the battery rim down.

Choose the antenna module during kit assembly. It may be permanently attached. Keep the PCB, controls, battery box, central mounting dimensions and measuring-tape support common across rod lengths.

- [x] **Compare preliminary slices.** For the 101 mm rod, estimated support for both shells and their replacement parts was 62.94 g for integrated 2W, 45.90 g for A flat, 13.45 g for A tilted 25° and 2.00 g for B. Both modular layouts used a separate antenna lid and encoder splash collar. These are matched PrusaSlicer 2.9.8 estimates for MK3S PETG before adding joint features. Robert's V2 is a different prototype.
- [x] **Check rod lengths in FreeCAD.** The 80 mm, [101 mm](rod-receiver-2V.md#rod-and-shield-without-a-partition) and 140 mm trials fit the same central mounting area. Size the housing, lid, open copper shield and liner for each length. The soft end caps touch the foil and have only 0.06 mm clearance to the liner. Verify the folds and winding on physical samples.
- [x] **Check Robert's V2 against the populated 2W model.** Two cap pin heads overlap the trial winding by 0.28 mm. Two battery box pins and their mounts interfere with the rod and shield. The V2 floor sits 2.07 mm higher at both rod ends. Each uncompressed soft cap is **0.78 mm taller than the cavity** even before adding the liner and foil.
- [ ] **Review Robert's parts and choose the layout.** Use the checklist to compare finish, warping, joint stiffness, latch fit and cleanup time. Measure both ends of the V2 cavity and check the pin locations. Record the findings, any untested items and the reasons for choosing A, B or a further trial here.
- [ ] **Verify antenna clearance for the chosen layout.** Check the floor and lid against the complete wound rod, soft caps, PET liner and open copper shield. Confirm clearance at both ends and around each fastener before printing a full housing.
- [ ] **Test the joint first.** Print a short, full-width section of a sliding interlock with positive retention at the sidewalls. Check for lifting and rocking. Leave access to route the battery and sense leads without pinching them. Keep fasteners clear of the antenna cavity and avoid adding magnetic hardware.
- [ ] **Validate the chosen layout before changing the reference print set.** Compare support weight, print and assembly time, cleanup, warping and finish against integrated 2W on the same printer. Verify populated fit, latch action, splash protection, drainage, antenna tuning and directional response. Follow the [print verification checklist](../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist).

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
