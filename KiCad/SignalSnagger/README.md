# SignalSnagger hardware 0.4.1

**Engineering review only.** Open [the project](SignalSnagger.kicad_pro) in KiCad 9.0.4. Use the [schematic](SignalSnagger.kicad_sch) as the source of truth, the [board](SignalSnagger.kicad_pcb) for layout, and the [four-sheet PDF](../../Schematic.pdf) for a quick review.

The previous published layout dated from June 2024. The 0.4 design in commit `16ff2ec` replaced PWM bias control with an MCP4726 DAC and a bias amplifier. The recovered layout also includes the AC-coupled I-channel ADC input (C227, R217 and R218), the REF4132B25 reference, routed test pins, local footprint definitions and label cleanup. T101 and T901 are alternative transformer footprints. Keep both options and the nine locked component positions.

## Match the rod enclosure

The recovered PCB used to model the rod receiver has SHA-256 `917fed24e2890b2d0eb447ca1b56ba0804786704a0d6086ef326e53f60fbb96a`. Adding the 0.4.1 title-block revision changes that digest to `ecd9b1c3eafa6c33f057a4a382e3d8b480d7350b2db7e56b5bf7d9132398b86b`. The board files match byte for byte with that line removed. Copper, pads, holes and component positions are unchanged from the fit model's source.

## High priority warning cleanup

Run `just kicad-check` from the repository root with KiCad 9.0.4 and standalone
ngspice. Inspect `build/kicad/erc.json` and `build/kicad/drc.json` for locations.
The initial recovery had zero errors, disconnected items or parity findings.
Only the following warning types and [specific item IDs](../../scripts/kicad-warnings.json)
are temporarily accepted for development. A new ID, duplicate or error fails
the check. Remove fixed IDs and link the matching issue in each fix PR.

| Check | At recovery | High priority work |
| --- | ---: | --- |
| ERC | 4 | [#64 Review local and global I²C label scope](https://github.com/OpenARDF/SignalSnagger/issues/64) |
| ERC | 35 | [#65 Restore missing library definitions](https://github.com/OpenARDF/SignalSnagger/issues/65) |
| ERC | 198 | [#66 Reconcile symbol differences](https://github.com/OpenARDF/SignalSnagger/issues/66) |
| DRC | 48 | [#67 Verify footprint differences](https://github.com/OpenARDF/SignalSnagger/issues/67) |
| DRC | 12 | [#68 Clear silkscreen overlaps](https://github.com/OpenARDF/SignalSnagger/issues/68) |
| DRC | 43 | [#69 Correct silkscreen text heights](https://github.com/OpenARDF/SignalSnagger/issues/69) |

`just kicad-release-check` requires zero warnings for promotion to `main`.

## Review before fabrication

- The [Gerber and drill files](Gerber/) and [HTML parts list](SignalSnagger.html) are historical 0.4 exports. **Do not order from them.** The board also carries an older silkscreen date. Resolve the remaining findings, review the markings and regenerate all manufacturing files from the approved design.
- Run `just kicad-check` and `just receiver-sim` from the repository root. The [simulation notes](../../Docs/receiver-simulation-roadmap.md#rev-041-rf-to-headphone-case) describe the model and its limitations. Bench measurements and physical enclosure fit are still pending.
