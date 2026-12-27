# SignalSnagger enclosure roadmap

## Next investigation · Modular antenna compartment for the 80m receiver

**Proposed study.** Can one receiver chassis accept several ferrite rod lengths while reducing support material and cleanup? Keep the PCB, controls, battery box and central mounting dimensions common. Choose the antenna module during kit assembly. It may be permanently attached.

Robert's December 2026 print trials showed that removing long supports scarred both 2W shells. His split V2 prototype held together, but the populated CAD comparison revealed two conflicts. Two cap pin heads overlap the trial winding by about 0.28 mm. Two battery box pins and their mounts interfere with the rod and shield. Inspect the samples alongside the model before choosing a joint.

- [ ] **Compare two layouts.** Try the antenna compartment alone as the add-on, then try joining it to a separately printed standard battery box before mounting both to the grip. Compare flat printing faces for the rear chassis, front cover, battery box and antenna housing with its own lid. Separating the antenna alone leaves the battery box and raised encoder collar as obstacles to printing the shells flat. Evaluate a separate splash collar.
- [ ] **Vary the rod length in FreeCAD.** Start with the [101 mm rod and its supports](rod-receiver-2V.md#rod-and-shield-without-a-partition), then try a shorter and a longer rod. Keep the joint and measuring-tape support centered. Check the end caps, winding, open copper shield, liner and accessible wire routes for each length.
- [ ] **Test the joint first.** Print a short section of a wide sliding interlock with positive retention. Check for lifting, rocking and wire pinching. Keep fasteners clear of the antenna cavity and avoid adding magnetic hardware.
- [ ] **Decide whether to adopt it.** Compare support weight, print and assembly time, cleanup, warping and finish against the integrated 2W design on the same printer. Verify populated fit, latch action, splash protection, drainage, antenna tuning and directional response. Record the tradeoffs and follow the [print verification checklist](../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) before changing the reference print set.

## 80m rod receiver · MK3 print projects for Jerry

**Design review only.** All six 2V projects sliced on the MK3 preset with a 0.4 mm nozzle. Jerry's [2S screenshots](rod-receiver-2V.md#lessons-from-the-2s-handoff) show that preset, while earlier G-code specified MK3S and 0.4 mm. Confirm the installed hardware before selecting either set for a print.

[Preliminary results and preview](../../output/rod-receiver/studies/2V-MK3-review/README.md) · [Review package](../../output/rod-receiver/studies/2V-MK3-review/SignalSnagger-2V-MK3-0.4-REVIEW.zip) · [Per-job measurements](../../output/rod-receiver/studies/2V-MK3-review/MK3-slice-results.csv)

- [x] Prepare separate MK3 projects for the rear, front, door, wheel, button (two copies) and clamp. Retain the [MK3S reference](../../output/rod-receiver/2V/Print/) and keep the support experiments separate.
- [x] Reopen all six projects from the ZIP in PrusaSlicer 2.9.8. The rear fits with its battery rim down and long axis along X. All four PCB seat gaps match the 1.640 mm reference. Two blockers per shell kept support out of all four drains.
- [x] Verify the review ZIP contents and checksums. Include the assembly, drawings, reference PDFs, MK3 settings, preview, results and checklist with outstanding items flagged.
- [ ] Confirm Jerry's printer model, nozzle, usable travel, build sheet, PETG and slicer version. Compare his saved rear project if available. Check the board layout, sense switches, encoder bushing and shaft against the [2V design](rod-receiver-2V.md#lessons-from-the-2s-handoff).
- [ ] Select the matching printer and hardware configuration. Resolve discrepancies, re-slice the final package and complete the [handoff checklist](../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) before recommending a print.
- [ ] Record actual material, time, support removal, fit and drainage separately from the estimates. Use the [physical trial checks](#checks-for-each-physical-trial) below.

## 80m rod receiver · Reduce rear chassis support material

**Status — Slicer comparison complete. Physical trials pending.** Keep the [matched 2V print set](../../output/rod-receiver/README.md) as the reference. The goal is to reduce PETG and cleanup time per usable rear while preserving fit, surface quality and reliable printing.

[Findings and toolpath illustration](../../output/rod-receiver/studies/2V-rear-support/README.md) · [All 64 setups](../../output/rod-receiver/studies/2V-rear-support/Rear-2V-Slice-Comparison.csv) · [Industrial design record](rod-receiver-2V.md)

### Trial order

- [x] Compare orientations and support settings in PrusaSlicer. Save the three alternative projects, check the two rear drain blockers and compare chassis toolpaths.
- [ ] **Establish a reference with run 1.** Use the [specified flat rear](../../output/rod-receiver/2V/Print/01-Integrated-rear.3mf) and [2V front](../../output/rod-receiver/2V/Print/02-Combined-front.3mf). Record actual material, time, cleanup, underside finish and fit. Use a documented reference print if one is available.
- [ ] **Try [run 2, flat Snug at 5 mm](../../output/rod-receiver/studies/2V-rear-support/Rear-2V-Flat-Snug-5mm.3mf) first.** Check whether the estimated 13.41 g and 47 minutes saved per rear survive cleanup and inspection. If the underside sags, try 4 mm Snug spacing (run 11) with the sheath and interface unchanged.
- [ ] **Evaluate [run 4, jack raised 25° with three towers](../../output/rod-receiver/studies/2V-rear-support/Rear-2V-Tilt25-Three-Supports-Preview.3mf).** Confirm the 10 mm brim, all three towers and clear drains in Preview. Watch for lifting, tower movement and rocking during a monitored trial. Inspect the boss faces, seam and visible surfaces for layer steps. Estimated saving is 24.14 g of total PETG per rear, with about 17 minutes added.
- [ ] **Review the lighter tilted options if run 4 is stable.** Compare [run 3, original Grid supports](../../output/rod-receiver/studies/2V-rear-support/Rear-2V-Tilt25-Grid-Preview.3mf) and the smaller support layouts in runs 22–23. Check the long unsupported span before printing. Skip the automatic Snug layouts that leave the raised grip unsupported. Record any reason to stop here.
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

**Decision pending.** The flat 5 mm Snug project is the first alternative to test. The [2V slice specifications](../../output/rod-receiver/2V/SignalSnagger-2V-Slice-Specifications.pdf) remain in effect.
