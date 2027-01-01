# SignalSnagger 80m rod antenna and receiver

**Current fit study · [Layout B, X1 Carbon R1](X1C-R1/README.md).** Open the [populated 7½-inch threaded receiver](X1C-R1/SignalSnagger-X1C-R1/10-Reference-only/SignalSnagger-7p5in-Threaded-Cup.FCStd) or [download Robert’s complete test package](X1C-R1/SignalSnagger-X1C-R1.zip). The 203 mm antenna housing and rear grip share a flat back. The separate front captures the antenna lid and includes the encoder cup.

**Design review only.** Start with the [battery hook and track](X1C-R1/SignalSnagger-X1C-R1/00-First-plate/START-Track-pair.3mf). Follow the [illustrated guide](X1C-R1/SignalSnagger-X1C-R1/START-HERE.html) locally. Review the [slice checks](X1C-R1/SignalSnagger-X1C-R1/Verification.md) before printing more parts. The B8 battery box has different seats. Keep the older MK3S projects with their matching shells.

| Design question | Files | Status |
| --- | --- | --- |
| Which files should I edit in CAD? | [STEP revision 2](STEP-R2/README.md) · [Installed printed parts](STEP-R2/Installed-T.FCStd) | All 38 individual parts passed the extended geometry check. Keep the R1 projects for Robert’s trials. |
| Which rod and encoder fit? | [Six populated drawings and interactive sections](studies/Layout-B/README.md) · [R1 design rationale](X1C-R1/SignalSnagger-X1C-R1/AI-Handoff.md) | Choose matching rear and lid widths and the correct wheel. The R1 package uses 7½ inches. |
| What if the encoder cup proves hard to print? | [Funnel and tapered ring](studies/Layout-B/Funnel-backup/README.md) · [Threaded section](studies/Layout-B/Funnel-backup/Threaded-section.svg) | Backup only. The R1 cup and Robert’s test sequence remain current. |
| What led to the flat rear? | [B1–B8 joints and slices](2W/modular-antenna/README.md) · [B8 rear](2W/modular-antenna/SignalSnagger-B8-Rear-Chassis.FCStd) · [B7 latch](2W/modular-antenna/SignalSnagger-B7-Latch-Exploded.FCStd) | Earlier studies used a 202 mm common shell. The new grip, antenna chamber and mast share a bed face. |
| How does the compass fold? | [2W reference](2W/README.md) · [Folding motion](2W/Compass-swing.mp4) | Recheck travel and magnetic effects with the current receiver before field use. |
| How do the shield and leads fit around the ferrite rod? | [2V shield study](studies/2V-shield/) · [FreeCAD fit model](studies/2V-shield/SignalSnagger-2V-shield-fit.FCStd) | Separate trial with an insulated copper overlap. |
| Which Prusa projects go together? | [2V assembly and print set](2V/) · [2V print trials](../../Docs/enclosure-study/ROADMAP.md) | Use the two matching 2V halves. Earlier 2W compass trials have different shells. |

**Board for fit checks.** Use the [recovered 0.4.1 KiCad files](https://github.com/OpenARDF/SignalSnagger/tree/a3d8c9b412b963943fb6abe67bdb6cda401c2533/KiCad/SignalSnagger) and [schematic](https://github.com/OpenARDF/SignalSnagger/blob/a3d8c9b412b963943fb6abe67bdb6cda401c2533/Schematic.pdf). The PCB matches the [Rev 0.4 model source](../../Docs/enclosure-study/rod-receiver-2V.md#board-and-copper) except for its revision field. Review [current hardware changes](../../KiCad/SignalSnagger/README.md) on `Development1` before substituting a board.

## 2V prototype

**Revision 2V is a prototype for fit and rain trials.** Open the [populated FreeCAD assembly](2V/SignalSnagger-2V-Populated.FCStd) for the complete receiver, or watch the [51-second print sequence](2V/SignalSnagger-2V-Print-Sequence.mp4) to see how the two shells grow from the bed. Download the HTML and CAD files before opening them locally. The HTML previews embed the model data and may load icons and tooltips from unpkg.com. The MP4 and PDFs work offline.

## Start with the matched 2V set

| Task | Files and checks |
| --- | --- |
| Inspect the assembly | [FreeCAD view controls](2V/Read-me.txt) and [six individual parts](2V/Parts/). Under **08 · Receiver views**, choose **Complete receiver**, **PCB only** or **Wire routing**. Return **Explode** to zero before measuring. |
| Review the design | [Industrial design record](../../Docs/enclosure-study/rod-receiver-2V.md) and [illustrated PDF](2V/SignalSnagger-2V-Design-Record.pdf). The Markdown record includes the board fingerprint and links to the current files. |
| Review the fit | [Component clearances](2V/SignalSnagger-2V-Clearances.csv) and [drainage comparison](2V/Tilt-check.csv). Filter for **Fitted** before assessing clearances. Optional hardware may interfere. |
| Slice a prototype | [Slice specifications](2V/SignalSnagger-2V-Slice-Specifications.pdf), [PrusaSlicer projects and STL meshes](2V/Print/), [per-job estimates](2V/Print/Slice-results.csv). Use both 2V halves. |
| Inspect the print order | [Interactive playback](2V/print-sequence.html) and [MP4](2V/SignalSnagger-2V-Print-Sequence.mp4). The slider follows the deposition sequence. The last view shows the parts after manual cleanup. |
| Prepare a handoff | The [2V reference projects](2V/Print/) target the MK3S. The separate [MK3 review package and results](studies/2V-MK3-review/README.md) await hardware confirmation. Follow the [handoff checklist](../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist). |

The assembly contains the recovered Rev 0.4 PCB with 187 fitted references, the battery, leads, antenna and controls. P201 has six bare programming pads. Recheck the mechanical interfaces if the PCB changes.

## What the printer does

PrusaSlicer 2.9.8 generated these two separate jobs for an MK3S with a 0.4 mm nozzle and PETG. The previews align similar stages and accelerate the intervening layers. They show the extrusion paths after priming, with separate colors for the shell, support and skirt or brim. All three use the same filament. The layer counts below exclude passes that deposit only support.

| Job | First contact of the part | First / following layers | Part layers | Final height | Estimated time |
| --- | --- | --- | ---: | ---: | ---: |
| [01 Rear](2V/Print/01-Integrated-rear.3mf) | Battery rim | 0.20 / 0.10 mm | 463 | 46.40 mm | 15 h 47 min |
| [02 Front](2V/Print/02-Combined-front.3mf) | Antenna cover and encoder guard rings | 0.24 / 0.16 mm | 109 | 17.52 mm | 5 h 15 min |

After the skirt and brim, the printer lays down the support bases. The battery compartment places the back of the grip well above the bed, so the rear needs a tall support lattice. The broad section of the grip begins at about 22.5 mm. The front spans its supports at about 5.04 mm. The rear finishes along the antenna wall and the front finishes at the seam.

The [rear support study](studies/2V-rear-support/README.md) compares flat and tilted prints and includes three experimental 3MF projects. See the [enclosure roadmap](../../Docs/enclosure-study/ROADMAP.md) for the trial order and physical checks. The estimates here use the original 2V settings.

Print the [battery door](2V/Print/03-Battery-door.3mf), [thumbwheel](2V/Print/04-Thumbwheel.3mf) and [blade clamp](2V/Print/06-Blade-clamp.3mf) once each. Print the [recessed button](2V/Print/Recessed-button.3mf) twice. The seven printed pieces total about **187 g and 25 h 45 min**. Those estimates exclude setup and cleanup.

## Before installing electronics

1. Open each 3MF as a project, retain its orientation and check the layer preview. Both shells have two local support blockers. STL imports need the blockers restored using page 4 of the print guide.
2. Remove temporary material. Inspect the roofs of all four Ø2 mm drains at the jack end for sag. Clear them to size by hand if needed while the shells are empty. Keep the headphone jack unsealed and the separate 3.20 mm wheel outlet open.
3. Measure all four pairs of PCB seats. The nominal separation is 1.625 mm in CAD and 1.640 mm in the specified slices for a 1.605 mm board. Keep coating off the bearing surfaces. Check the lead bends, switch return, wheel movement and lid travel.
4. Run the [empty-case rain trial](../../Docs/enclosure-study/rod-receiver-2V.md#rain-test-before-powered-use) before powered testing. The tilt study checks geometry. Surface tension, print defects and the actual angle of the case affect water flow. No physical print or water test has been completed for 2V.

## File integrity and revisions

The 2V FreeCAD assembly is self-contained. Its six standalone models, meshes and slicer projects are separate snapshots. Changing a parameter in the assembly leaves the other files unchanged. After a change, update the affected parts, export fresh meshes and re-slice before using the estimates or playback. The repository's `just enclosure-study` recipe rebuilds the [square-loop concepts](../../Docs/enclosure-study/README.md#square-loop-options) only.

From this directory, run `shasum -a 256 -c SHA256SUMS` to check the [saved files](SHA256SUMS) on macOS or `sha256sum -c SHA256SUMS` on Linux. This verifies the files against the recorded snapshot. It cannot establish fit or water resistance.

## Earlier 2W compass studies

The [folding platform](studies/2W-folding-platform/) includes the preliminary assembly, parts, meshes, 3MF projects and estimates. The next [flat platform](studies/2W-flat-platform/) changed the skirts and holder. Both precede the breakaway backplate. Their print files are historical and incompatible with the 2W Dual Lock set.

## Earlier studies

These files document the choices that led to 2V. Use the matching 2V print projects above to reproduce that prototype.

| Question | Study |
| --- | --- |
| Bond an extension or print the enclosure in one piece? | [Concepts](studies/rod-enclosures.pdf), [interactive comparison](studies/rod-viewer.html), [Polycase STEP](studies/rod-polycase.step), [integrated STEP](studies/rod-integral.step) |
| How can the winding and shield sit without a partition? | [2B rod support](studies/SignalSnagger-2B-Rod-Support-Study.pdf) and [FreeCAD study](studies/SignalSnagger-2B-Rod-Support-Study.FCStd) |
| How are the buttons retained and protected? | [Flat paddle](studies/Flat-paddle-study.pdf), [retainer](studies/Captive-buttons.pdf), [actuator recess](studies/Recessed-buttons.pdf), [wall reinforcement](studies/Button-wall-supports.pdf), [tape and seam](studies/Tape-and-seam.pdf) |
| Can three hand sizes hold both switches? | [2S grip](studies/SignalSnagger-2S-Grip.pdf), [FreeCAD](studies/SignalSnagger-2S-Grip.FCStd), [interactive study](studies/grip-study.html) |
| Can the thumb reach the wheel without shifting grip? | [2S wheel reach](studies/SignalSnagger-2S-Thumbwheel.pdf), [FreeCAD](studies/SignalSnagger-2S-Thumbwheel.FCStd), [interactive study](studies/thumbwheel-stroke.html) |
| What changed after the board was populated? | [2S fit review](studies/SignalSnagger-2S-Fit-Review.pdf). Later revisions corrected the copper model, jack clearance and battery lead routing. |
| Why leave the jack open and use four drains? | [2T seal proposal](studies/SignalSnagger-2T-Jack-Seal.pdf), [2U diagonal drains](../../Docs/enclosure-study/rod-receiver-2U.md) and [2V corner comparison](2V/Tilt-check.csv) |
