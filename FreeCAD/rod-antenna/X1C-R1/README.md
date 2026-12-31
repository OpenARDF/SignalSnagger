# SignalSnagger 80m receiver · Robert’s X1 Carbon fit trials

**Design review only · 30 December 2026.** [Download Robert’s R1 ZIP](SignalSnagger-X1C-R1.zip) and extract it before opening [START-HERE.html](SignalSnagger-X1C-R1/START-HERE.html). The initial request is **one small plate**. No physical R1 print has been qualified. The complete shells and optional compass are on hold.

In Bambu Studio 2.9.2.65, open [START-Track-pair.3mf](SignalSnagger-X1C-R1/00-First-plate/START-Track-pair.3mf) **as a project**. It already contains A01 and A02. Confirm X1 Carbon, 0.4 mm nozzle, PETG Basic and textured PEI. Keep the saved placement and process. Preview the two shallow ramps before printing. The estimate is **4.26 g and 72 minutes**.

Photograph both faces before cleanup. Lower the hook with a 1.80 mm offset and slide it home. Try ten cycles. Look for draw-down, peeling or binding. Return the actual project and record observations in a copy of [Bench-results.csv](SignalSnagger-X1C-R1/Bench-results.csv). Preserve the blank sheet with this snapshot.

## Drawings and evidence

| Need | File |
| --- | --- |
| Review requirements, changes from Robert’s V2, rationale and open questions with Claude or another reviewer | [AI-Handoff.md](SignalSnagger-X1C-R1/AI-Handoff.md) |
| Inspect the populated receiver in FreeCAD 26.3 | [7½-inch threaded T](SignalSnagger-X1C-R1/10-Reference-only/SignalSnagger-7p5in-Threaded-Cup.FCStd) · [smooth S](SignalSnagger-X1C-R1/10-Reference-only/SignalSnagger-7p5in-Smooth-Cup.FCStd) · [cup, guard and locator](SignalSnagger-X1C-R1/10-Reference-only/SignalSnagger-Cup-Fit-Sample.FCStd) |
| Inspect the assembled parts in a STEP viewer | [19 installed PETG parts](SignalSnagger-X1C-R1/10-Reference-only/Installed-PETG-T.step) · [full populated T assembly, compressed](SignalSnagger-7p5in-Threaded-Populated.step.zip) |
| Find an individual STEP or its matching Studio project | [Print register with paths, profiles, quantities and estimates](SignalSnagger-X1C-R1/Print-register.csv) · [orientation and bed contact gallery](SignalSnagger-X1C-R1/Plates.html) |
| Check fits and qualify changes | [Verification checklist, slice specifications and limitations](SignalSnagger-X1C-R1/Verification.md) · [next tests](../../../Docs/enclosure-study/ROADMAP.md) |
| Compare earlier designs and other lengths | [B1–B8](../2W/modular-antenna/README.md) · [4-, 6- and 7½-inch models and alternative joints](../studies/Layout-B/README.md) |

In **00 Inspection**, set **Explode** to **0** before measuring or exporting. Use **100** to identify parts. The individual print files are centered on their bed faces. The reference assemblies preserve installed positions. The full populated STEP is a separate repository download to keep the email attachment small. FreeCAD reimport found 1,372 valid solids with the same overall bounds as the threaded model.

## What changed after B8

- The rear grip, antenna chamber and tape mast share a flat back. The battery box moved 2.20 mm aft and its outer pin seats changed depth. **Use the matching R1 box**, even though the B7 door and stepped release carry over. Install the four split pins and keys before the liner and cell.
- The 7½-inch shell is now **203 mm outside and 200 mm inside**. The extra millimetre is shared between the two ends. Keep 18.886 mm depth on the rod axis. Hook the antenna lid and swing it shut first. Lower the separate front over the concealed 41 mm tongue. The four case screws retain both. The grip has longer mating lands and the skirt closes around the jack while leaving four drains open.
- The encoder cup stays in the front. A separate double splash guard aligns with a removable locator and drains toward the jack. Wheel T fits the modeled 22.5 mm threaded shaft. Wheel S fits the smooth 25 mm version without a nut or washer. Both are 46.8 mm across. Verify shoulder height and switch return before any bonding.

## Decisions before a full print

| Trial | What to check |
| --- | --- |
| [02 · Encoder](SignalSnagger-X1C-R1/02-Encoder/) | A03 needs removable support inside the cup. The sliced seat is about 6.72 mm above the PCB and the assumed shoulder is 6.75 mm. Never draw down a gap with the nut. Only try C04 after the [A04 web alternative](SignalSnagger-X1C-R1/08-Alternates/) cleans up flat. |
| [03 · Pins](SignalSnagger-X1C-R1/03-Pins/) and [04 · Corners](SignalSnagger-X1C-R1/04-Corners/) | Verify both recess depths, strip retention and rod clearance. Check screws and board flatness. All four 1.625 mm CAD gaps slice to 1.600 mm against the 1.605 mm Rev 0.4 board model. |
| [05 · Sense buttons](SignalSnagger-X1C-R1/05-Sense/) | The 0.15 mm actuator recess occupies a 0.20 mm layer. Check closure before the board-edge stop, free return and response to grip pressure on both sides. |
| [06 · Battery](SignalSnagger-X1C-R1/06-Battery/) | Proceed after the track trial passes. Check the stepped release with the real spring, both ends retained, nominal 0.25 mm opening play and repeatable release. |
| [07 · Shells](SignalSnagger-X1C-R1/07-Shells-HOLD/) and [09 · Compass](SignalSnagger-X1C-R1/09-Compass-HOLD/) | Review results before C01–C03. C05 is a separate tape-clamp trial. Keep the compass study separate while checking support removal, locks, magnetic error and breakaway force. |

The Rev 0.4 fit model has bare programming pads. Verify the actual board, components and wires before applying these results to a later PCB. Standard CAD and mesh checks passed. The [engineering record](SignalSnagger-X1C-R1/Verification.md) distinguishes STEP surface diagnostics and isolated slicer preset messages from print results. Stop on an unexpected repair prompt, changed settings or a new slicer warning. No production or water-resistance claim follows from these checks.

## Reproduce the handoff

The [expanded directory](SignalSnagger-X1C-R1/) matches the ZIP so the drawings, notes and individual projects can be reviewed directly. The archive contains 38 single-part STEP files, one installed-parts STEP, 39 unsliced Studio projects, three FreeCAD files and eight supporting files. It contains no G-code. Keep later measurements and revised jobs outside this snapshot.

Run these checks from this directory on macOS. On Linux use `sha256sum` in place of `shasum -a 256`.

```sh
shasum -a 256 SignalSnagger-X1C-R1.zip
unzip -tq SignalSnagger-X1C-R1.zip
(cd SignalSnagger-X1C-R1 && shasum -a 256 -c SHA256SUMS.txt)
```

The 17,478,593-byte attachment has SHA-256 `cff68f8d8159db00269c0e097452aa9ab80ef1fb733041a2e6b75c72a6dbcf54`. The [rod enclosure manifest](../SHA256SUMS) also covers the supplemental STEP archive.
