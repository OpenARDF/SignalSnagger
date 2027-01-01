# SignalSnagger

**Contributors** · Start from [Development1](https://github.com/OpenARDF/SignalSnagger/tree/Development1)
for the latest software, [rod antenna](FreeCAD/rod-antenna/),
[square loop](FreeCAD/square-loop/) and [PCB](KiCad/SignalSnagger/).
Open a short-lived topic PR back to `Development1`. Reserve `main` for fully
passing releases. See [the handoff checklist](CODEX_WORKFLOW.md) and
[high priority issues](https://github.com/OpenARDF/SignalSnagger/issues?q=is%3Aissue%20is%3Aopen%20label%3A%22priority%3A%20high%22).

<b>Project Status</b>

SignalSnagger is still in development. Product design and BOM contents are preliminary and incomplete.

<b>Concept</b>

SignalSnagger is an 80m band radio orienteering (ARDF) direction-finding receiver designed to operate in the Amateur Radio Service 3.5 MHz to 3.7 MHz frequency range. The receiver is designed to perform well in all common radio orienteering event formats: classic, sprint, and foxoring. SignalSnagger's frequency is stable and accurate using a precision temperature-compensated signal generator. A tuned loop with a "sense antenna," based on Dale Hunt's WB6BYU proven design, provides reliable signal-direction readings over a wide range of signal levels. This is an affordable, modern, competition-grade receiver design.

![Docs/SignalSnagger1.png](Docs/SignalSnagger1.png)

<b>Mechanical Design</b>

Start the **80m rod receiver** review with [Layout B and Robert’s X1 Carbon fit trials](FreeCAD/rod-antenna/X1C-R1/README.md). [Download the R1 ZIP](FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1.zip) for the 7½-inch design. Print the paired battery track sample first. The [rod design archive](FreeCAD/rod-antenna/) includes the other lengths, 2W compass and 2V prototypes. The populated fit model uses the Rev 0.4 board. Check the [0.4.10 PCB](KiCad/SignalSnagger/) and actual hardware before relying on the clearances. Physical fit, drainage and RF checks remain open.

The [square-loop designs](Docs/enclosure-study/README.md) use a symmetrical grip for either hand, recessed controls and a separately accessible battery. The bottom-facing jack and recessed switches reduce direct splash exposure. Water resistance still needs testing. The schematic and BOM support troubleshooting and repair.

The custom Polycase KT-70 cover requires a continuous 45° exterior bevel around the visible LCD opening and a 0.60 mm-deep lens recess on the inside. The lens bonds to the flat seat on a continuous 4 mm adhesive border. Carry both features into subsequent chassis drawings, CAD models and RFQs. [LCD window requirements](Docs/enclosure-study/README.md#required-lcd-window-for-the-custom-polycase-kt-70) · [Dimensioned machining drawing, sheet 2](output/pdf/signalsnagger-rev04-kt70-wide-window-rfq.pdf) · [Machined chassis STEP](output/models/signalsnagger-rev04-kt70-wide-window-rfq.step)

<b>Electronics Design</b>

[Review the 0.4.11 KiCad project and fabrication checklist](KiCad/SignalSnagger/README.md) · [Audio assembly variants](Docs/production-audio.md) · [Schematic PDF](Schematic.pdf). The archived Gerber files and HTML parts list predate this layout.

The electronics design is optimized to avoid part obsolescence and to provide high performance. SignalSnagger uses a Software Defined Radio design, utilizing a quadrature sampling detector to provide high dynamic range and to maximize software-upgradable features. A 25-MHz processor capable of sampling the baseband signal can filter and process the audio to achieve reliable signal strength indication and signal detection and supports DSP algorithms to achieve unparalleled SNR performance to detect weak signals deep in the noise.

<b>Free and Open Design</b>

The SignalSnagger project is 100% Open Source. All software and hardware design documents can be downloaded from this GitHub repository.

BOM: https://docs.google.com/spreadsheets/d/1Z3T1SeX6hfT8fjVtJgXu2S2YWHPFD_kywdSzAihOS8g/edit?usp=sharing

Also, check out SignalSnagger's sibling transmitter project: <a href="https://github.com/OpenARDF/SignalSlinger">SignalSlinger</a>.

## KiCad development

Use **KiCad 9.0.4** to edit and save the SignalSnagger schematic and PCB.
On macOS, run this from the repository root to launch the KiCad 9 app explicitly
when KiCad 10 is also installed.

```sh
open -n -a "/Applications/KiCad/KiCad.app" "$PWD/KiCad/SignalSnagger/SignalSnagger.kicad_pro"
```

Verify that this app is version 9.0.4 with
`/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli version`.

### Evaluate KiCad 10 on a disposable copy

Use KiCad 10 for a second ERC/DRC review, JSON board statistics
(`pcb export stats --format json`), SPICE netlist export and plotting, or
prototyping a layout for a future revision. Use the full project directory so
KiCad can load the project settings, child sheets, and local SPICE models.

From the root of your Development1 topic checkout on macOS, copy the project and
run DRC with freshly refilled copper zones and a schematic comparison.

```sh
kicad10="/Applications/KiCad 10/KiCad.app/Contents/MacOS/kicad-cli"
trial_dir=$(mktemp -d /tmp/signalsnagger-kicad10.XXXXXX) &&
  ditto "$PWD/KiCad/SignalSnagger" "$trial_dir/SignalSnagger" &&
  "$kicad10" pcb drc --refill-zones --schematic-parity --severity-all --format json \
    -o "$trial_dir/drc-refilled.json" "$trial_dir/SignalSnagger/SignalSnagger.kicad_pcb"
```

`--refill-zones` refills copper in memory. The command writes the JSON report
and leaves the copied board file intact. To compare with the stored fills,
repeat the command without `--refill-zones` and use a different report filename.
In the 10.0.8 trial, the ground-zone clearance finding appeared with the
stored fills and disappeared after refilling.

Saving the trial schematic and PCB in the 10.0.8 format made both unreadable
in 9.0.4. Both versions passed the receiver SPICE model check on the
original-format copy, but upgrading child sheets individually introduced an
annotation warning. Before migrating, keep a KiCad 9 copy and verify the saved
hierarchy, ERC, DRC, and `just spice-check` on a migration copy from
`Development1`.

## Firmware development

Firmware source lives in
[`Software/AVR128DA48/SignalSnagger`](Software/AVR128DA48/SignalSnagger).
Development and release work follows the same core OpenARDF policy used by
SignalSlinger, adapted for SignalSnagger's single AVR128DA48 target:

- [Codex workflow](CODEX_WORKFLOW.md)
- [Build environment](BUILD_ENVIRONMENT.md)
- [Lean and full firmware selection](Docs/production-audio.md#selecting-the-firmware)
- [Firmware safety invariants](FIRMWARE_SAFETY.md)
- [Feature roadmap](Docs/feature-roadmap.md)
- [Release workflow](RELEASE_WORKFLOW.md)

Start repository work with `just --list`. Use `just check` for the complete
local change gate and `just release-preflight` for deterministic
release-candidate and package verification. `just release-package` creates the
single-target GitHub deliverables: a standalone AVR128DA48 firmware HEX and a
matching release ZIP with metadata, checksums, and programming guidance. The
Si5351 quadrature strategy is experimentally established and must not be
changed without focused regression tests and representative hardware
measurements.

Run `just branch-route-check` before starting a topic. Use `just integration-status`
at handoff to find work that has yet to reach GitHub or `Development1`.

Every GitHub release follows the mandatory ordered process in
[RELEASE_WORKFLOW.md](RELEASE_WORKFLOW.md), including a reviewed release commit,
clean deterministic packaging, an immutable annotated tag, exact two-asset
publication, fresh-download verification, and checked post-tag evidence.

## Receiver simulation

The KiCad receiver-path simulation uses repository-local ngspice models and a
staged validation plan. See the [receiver simulation roadmap](Docs/receiver-simulation-roadmap.md)
for the current Stage 1 scope and the hardware-correlation, antenna, and DSP
work explicitly scheduled for Stage 2. Independent reviewers can follow the
[Stage 1 receiver SPICE review guide](Docs/receiver-spice-review-guide.md) to
check out the correct branch, reproduce validation, and report model findings.
The [LM386 audio study](Docs/lm386-audio.md) covers gain, frequency response,
clipping and the 32 Ω per-channel headphone load.
