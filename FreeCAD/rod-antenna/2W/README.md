# 2W integrated rod receiver

For the later flat rear, integral encoder cup and battery fit trials use [Layout B and Robert’s R1 package](../X1C-R1/README.md). The files below belong to the integrated 2W comparison model.

**Design review only.** Open the [populated FreeCAD assembly](SignalSnagger-2W-Dual-Lock.FCStd) for the installed positions. The [illustrated guide](SignalSnagger-2W-Dual-Lock.pdf) shows the removable backplate, spring and platform. Watch the [folding motion](Compass-swing.mp4) or download the [interactive view](compass-swing.html). The backplate stays attached as the compass folds.

## Which files go together?

| Purpose | Files | How to use them |
| --- | --- | --- |
| Check the four interfaces | [Fit guide](STEP/SignalSnagger-2W-Fit-Guide.pdf) · [Nine test pieces](STEP/1-Fit-checks/) | Check the hook, battery latch, PCB bosses and sense button before printing complete shells. |
| Examine the receiver | [Six part designs](STEP/2-Receiver/) | Use the matching rear and front. A complete receiver needs two sense buttons. |
| Review the breakaway option | [Three compass parts](STEP/3-Optional-compass/) | Check the spring, axle, release force and compass reading on the actual hardware. |
| Compare split housings | [Modular study and review sheet](modular-antenna/) | Use 2W as the baseline for the later split-housing studies. |

The STEP files are individually oriented and centered for inspection. Import each separately in millimeters at 100%. They overlap if imported at a common origin. The [parts table](STEP/Parts.csv) records quantities, dimensions and checksums. The [handoff notes](STEP/Read-me.txt) include the printer settings and verification checklist.

No validated slicer project accompanies these STEP files. The [earlier folding platform](../studies/2W-folding-platform/) uses different parts. Do not combine those 3MF projects with the Dual Lock assembly. Physical fit, support removal, splash protection, antenna tuning and compass release remain open. See the [print verification checklist](../../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist).
