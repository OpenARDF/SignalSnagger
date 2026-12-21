# SignalSnagger enclosure roadmap

## 80m rod receiver · MK3 print projects for Jerry

**Pending printer and hardware confirmation.** The [2S review](rod-receiver-2V.md#lessons-from-the-2s-handoff) showed the Original Prusa i3 MK3 preset. The [matched 2V projects](../../output/rod-receiver/2V/Print/) target the MK3S. Keep that reference set intact.

- [ ] Confirm Jerry's actual printer model, nozzle, sheet, PETG and PrusaSlicer version. Identify his PCB layout, sense switch locations, encoder bushing and shaft length. Resolve or flag any mismatch with the 2V hardware before a fit trial.
- [ ] Prepare a separate **2V MK3** set of configured 3MFs for the rear, front, battery door, matching thumbwheel, blade clamp and recessed button. Specify two button prints. Start with the flat rear on its battery rim, long axis along X. Preserve the part-specific layer heights, brims and supports, including two drain blockers per shell. Keep experimental support layouts separate.
- [ ] Reopen and slice all six projects using the confirmed MK3 profile. Record each job's footprint, height, mass and time. Compare all four PCB seat gaps with the 1.640 mm MK3S reference and check that all four drains remain clear. Investigate differences before recommending a print.
- [ ] Complete the [enclosure print verification checklist](../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) on the actual package. Include the matched FreeCAD assembly, drawings, MK3 slice notes and projects. Link the verified package and results here. Record physical fit and print observations separately.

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
