# SignalSnagger hardware 0.4.11

See the [0.4.11 audio assembly guide](../../Docs/production-audio.md) for the two populations and verification results. Earlier revision notes below describe the removed JP301 and superseded parts.

**Engineering review only.** Open [the project](SignalSnagger.kicad_pro) in KiCad 9.0.4. Use the [schematic](SignalSnagger.kicad_sch) as the source of truth, the [board](SignalSnagger.kicad_pcb) for layout, and the [four-sheet PDF](../../Schematic.pdf) for a quick review.

The previous published layout dated from June 2024. The 0.4 design in commit `16ff2ec` replaced PWM bias control with an MCP4726 DAC and a bias amplifier. The recovered layout also includes the AC-coupled I-channel ADC input (C227, R217 and R218), the REF4132B25 reference, routed test pins, local footprint definitions and label cleanup. T101 and T901 are alternative transformer footprints. Keep both options and the nine locked component positions.

## Project libraries

Install the standard KiCad 9.0.4 symbol and footprint libraries and use the
default global library tables. Open the project from a clean checkout.
The [project table](sym-lib-table) loads [29 symbols](SignalSnagger.kicad_sym)
through `${KIPRJMOD}`. Keep it beside the [footprint table](fp-lib-table).
No custom global entries are needed. Run `just kicad-check` and confirm that
`build/kicad/erc.json` has no missing or mismatched symbols
([#65](https://github.com/OpenARDF/SignalSnagger/issues/65) and
[#66](https://github.com/OpenARDF/SignalSnagger/issues/66)).

Since 0.4.4 the design uses the eight standard KiCad 9.0.4 power symbols at 174
locations. Supply names and pin types are unchanged. Keep GND separate from
GNDD and +3V3 separate from +3.3VP. The 20-pin AE102 antenna is now local
because the [upstream libraries](https://gitlab.com/kicad/libraries/kicad-symbols/-/tree/9.0.4)
lack the custom Device entry used on the development machine.

The following defaults reflect the existing circuit.

| References | Library details |
| --- | --- |
| AE102 | Off-board 80m DF antenna. Keep its 20 pin positions and ribbon cable numbering. |
| J101, J103 and the ten single socket contacts | Off the board, with no footprint. Keep 1A–8A on the left plug and 1B–8B on the right. |
| JP101, JP102, JP104–JP106, JP202 | Bridged circular through-hole jumper. All nine jumper descriptions are hidden on the sheets. |
| U101, U302, U901 | MIC6211 in SOT-23-5 and dual TS912IDT in SO-8. Each TS912 spans two sheets. |
| U103 and Vref | REF4132B25 in SOT-23-5 drives the 2.5 V reference net. |
| U106, U201, U202 | MCP4726 in SOT-23-6, AVR128DA48 in TQFP-48 and Si5351A-B-GT in MSOP-10. |
| T101, J301 | Use the local Coilcraft PWB-4-CLC and Switchcraft 35RASMT2BHSNTRX footprints. The stereo jack uses pads 1, 4 and 5. |
| X202 | Use Taitien TXETCLSANF-25.000000, the 25 MHz TCXO specified in the schematic and BOM. Pin 1 is unused. |
| X901 | Use ECS-327TXO-33-TR for the 32.768 kHz RTC input. Pin 1 enables the output. |

**To do before production** — [Confirm X202 on a working SignalSnagger](https://github.com/OpenARDF/SignalSnagger/issues/75).
Keep Taitien TXETCLSANF-25.000000 as the provisional choice. Verify its marking,
supply, startup and output at the Si5351A input, then check quadrature and 80m
reception. The generic TCXO symbol and legacy 3D model do not identify the
installed part.

## X901 supply and footprint

Use **[ECS-327TXO-33-TR](https://ecsxtal.com/products/oscillators/surface-mount-oscillators/ecs-327txo-33-tr/)**
([DigiKey XC3158CT-ND](https://www.digikey.com/en/products/detail/ecs-inc/ECS-327TXO-33-TR/10239165))
from 0.4.5 onward. The [ECS datasheet](https://ecsxtal.com/store/pdf/ECS-327TXO.pdf)
specifies 3.0 V ±5% for the old -30 option. Its 3.15 V maximum is below
the nominal +3V3 rail. The -33 option accepts 3.135–3.465 V. Even the
legacy standard-grade [LP2985](https://www.ti.com/lit/ds/symlink/lp2985.pdf)
at ±4% gives 3.168–3.432 V under the load and temperature conditions in §5.5.

Both options use the same 3.28 × 2.50 mm package and pad assignments.
Keep the [existing footprint](SignalSnagger_Legacy.pretty/Oscillator_SMD_ECS_327TXO.kicad_mod).
U204 feeds pins 1 (OE) and 4 (VDD), pin 2 returns to GNDD and pin 3 drives
U201 PF0/XTAL32K1. C221 provides the 100 nF bypass.
[Verify the fitted part, supply transients and RTC startup on hardware](https://github.com/OpenARDF/SignalSnagger/issues/78)
before signing off.

## Symbol review in 0.4.5

The last 24 placements in [#66](https://github.com/OpenARDF/SignalSnagger/issues/66)
retain their pin numbers, connection points, electrical types and footprints.

| References | Reason for the library choice |
| --- | --- |
| D203, D204, SW203, JP301 | Standard LED, switched encoder and open jumper symbols fit. Keep the placed jumper's BOM setting and hidden description. |
| R202, R203, R205 | Standard R_US matches the 7.62 mm pin spacing. The current small symbol would leave open wires. |
| BT201 | The project battery has negative on pad 1 and positive on pad 2. The stock symbol reverses them. |
| U102, U104, U105, U301 | The local 3253 and DG9422E symbols preserve the switch connections and supply pin positions. |
| Q101–Q103, Q201, Q202 | Use the B-E-C SOT-23 and G-S-D SOT-323 definitions for the ordered transistors. |
| D201, D202, D205, D206, D301 | Keep the filled SOD-523 switching diode and the MSS1P4 MicroSMP rectifier with cathode on pad 1. |
| Knob401, X901 | Keep the knob in the BOM and off the board. The ECS symbol identifies the enable input on pin 1. |

[Confirm two purchasing discrepancies before ordering](https://github.com/OpenARDF/SignalSnagger/issues/79).
U102 shows QS3253QG8 while the order code is PI5C3253QEX. Check its QSOP
package against the placed SSOP footprint. D201, D202, D205 and D206 show
1N914WT while the order code is 1N4148WT-7.

## Mounting, connections and jumpers in 0.4.6

During [#67](https://github.com/OpenARDF/SignalSnagger/issues/67), the
[KiCad 9.0.4 footprint release](https://gitlab.com/kicad/libraries/kicad-footprints/-/tree/9.0.4)
revealed that two global jumper definitions existed only on the development
machine. Keep all eight through-hole jumpers in the
[project library](SignalSnagger_Legacy.pretty/). The open jumpers must keep
their pads electrically separate. Only the bridged versions need a net tie.

| References | Details to preserve when updating footprints |
| --- | --- |
| H901–H904 | Plated 3.175 mm drill and 5 mm copper pad. The stock M3 hole is unplated. |
| JP101, JP102, JP104–JP106 | 1.30 mm pitch with a single copper bridge on the placement side. |
| JP202 | 2 mm pitch with bridges on **both** faces between GND and GNDD. Cutting one face leaves the connection intact. |
| JP103, JP107, JP301 | JP103 and JP107 are open through-hole jumpers with different outline layers. JP301 has separate mask openings on its surface pads. |
| J203, J204, TP201 | Standard sockets. Five circular 1 mm pads previously used equal-width, equal-height ovals. |
| J218, J219 | 0.6 mm drills. Only J218 has 0.1 mm mask and clearance overrides. |
| RV102, TP301, TP901, J208, J209 | Keep the 1.27 mm header outlines and courtyards specific to these locations. RV102 and J208 have no courtyard. |
| BT201 | Strain relief holes and a 1 mm thermal spoke width on negative pad 1. |
| U205 | The locked display uses square pads 12, 14, 18 and 19 and a round pad 1. Keep the 4.39 mm model offset. |

## Surface-mount footprints in 0.4.7

The remaining 29 placements in [#67](https://github.com/OpenARDF/SignalSnagger/issues/67)
use 21 patterns in [SignalSnagger_Legacy.pretty](SignalSnagger_Legacy.pretty/).
Keep the footprint assigned to each placement when updating symbols. Parts
with the same package can have different land patterns, assembly marks or
mask openings. Dimensions below are in mm.

| References | Details to preserve |
| --- | --- |
| C210, C907 | Different 1210 outlines. Only C210 has 0.10 mask expansion and clearance. C211 and C320 remain standard. |
| D201, D202, D205, D206 | Rectangular SOD-523 pads with three different polarity mark positions. D205 and D206 share one pattern. |
| D203, D204 | Locked 0805 LEDs with extended polarity marks on the back. |
| Q101–Q104 | Three-pin SOT-23 with a rectangular courtyard and a line marking pin 1. The pin functions differ between the NPN and JFET. |
| Q201, Q202 | The rectangular SC-70 pads measure 0.70 × 0.90 on 1.90 row centers and 0.45 × 0.70 on 2.00 row centers, respectively. Keep the 0.30 thermal gaps. |
| U101, U103, U203, U204, U206 | SOT-23-5 mask and clearance settings vary. U101 uses 0.06 with 0.07 on pad 3. U103 inherits board settings. U203 and U206 use 0.10, U204 uses 0.07. U206 pad 2 has 0.20 thermal spokes and a 0.30 gap. |
| U102, U106, U201 | Keep the 0.07 mask and clearance settings and the existing pin 1 markings. U102 still needs the package check in #79. |
| U104, U105 | Both have a line marking pin 1. U301 uses the stock TSOP-6 pattern. |
| U202 | Rectangular 1.40 × 0.30 MSOP pads on 4.40 row centers with 0.07 mask expansion and clearance. |
| U302, U901, U304, U902 | The TS912 uses 1.55 × 0.60 pads on 5.40 row centers. The LM386 uses 1.75 × 0.60 pads on 5.15 row centers. |

## Sense amplifier options in 0.4.8

**Fit exactly one transistor.** Fit Q101 (SMMBT2222ALT1G) for the BJT
build or Q104 (SMMBFJ310LT3G) for the JFET build. Keep both footprints.
The unfiltered BOM and placement exports include both positions. Select
the same build in both files before assembly. No default has been set.

Q104 uses the onsemi **SMMBFJ310LT3G** in SOT-23, case 318 style 10.
See the [ordering table and pin diagram](https://www.onsemi.com/download/data-sheet/pdf/mmbfj309lt1-d.pdf)
and [DigiKey cut tape SMMBFJ310LT3GOSCT-ND](https://www.digikey.com/en/products/detail/onsemi/SMMBFJ310LT3G/3062748).
The old BF545B symbol reversed the drain and source names. The standard
KiCad 9 symbol `Device:Q_NJFET_DSG` matches the existing routing.

| Q104 pad | Terminal | Connection |
| --- | --- | --- |
| 1 | Drain | JP105 pad 2 and U104/U105 common terminals |
| 2 | Source | R114 and C109 to ground |
| 3 | Gate | Sense input through C101 and bias through R101 |

Run [the two sense simulations](../../Docs/receiver-simulation-roadmap.md#compare-the-sense-amplifiers)
before selecting a default. [Verify the assembly and bias on hardware](https://github.com/OpenARDF/SignalSnagger/issues/82),
including winding polarity, jumper settings and the actual fitted parts.
Never bridge a winding return to both +VSW and ground.

## I²C labels in 0.4.2

On the processor sheet, the four I²C signals use their AVR port names
on both sides of `PROC_BUS`. The global labels still connect the same signals across
sheets. This resolved the four local/global label warnings in
[#64](https://github.com/OpenARDF/SignalSnagger/issues/64). The exported
netlist matches 0.4.1 across all 179 nets and 663 pin connections.

| Bus | Clock | Data |
| --- | --- | --- |
| 0 | SCL0 · PC3 · U201 pin 13 | SDA0 · PC2 · U201 pin 12 |
| 1 | SCL1 · PB3 · U201 pin 7 | SDA1 · PB2 · U201 pin 6 |

## Silkscreen clearances in 0.4.9

Keep these markings when updating footprints. The 12 overlaps in
[#68](https://github.com/OpenARDF/SignalSnagger/issues/68) came from seven
placements. Front and back plots show the revised ink clear of the mask
openings with mask subtraction disabled.

| References | Overlaps fixed | What to preserve |
| --- | ---: | --- |
| C113, C115, C918 | 6 | Use the [local 0603 footprint](SignalSnagger_Legacy.pretty/C_0603_1608Metric_Pad1Mask0.2mm.kicad_mod) only for these three. Both strokes sit toward pad 2 because pad 1 has 0.20 mm mask expansion and clearance. |
| R201 | 1 | The reference fits between adjacent openings at 0.80 mm high with a 0.12 mm stroke. |
| Q201 | 2 | The two outline ends stop short of pad 3. Keep the pin 1 mark. |
| JP202 | 2 | Both printed bridge marks fit between the unequal openings. Keep both copper bridges. |
| T901 | 1 | The back outline stops short of T101 pad 4. Keep both transformer positions and winding labels. |

## Silkscreen text in 0.4.10

All 30 references and 12 transformer winding labels from
[#69](https://github.com/OpenARDF/SignalSnagger/issues/69) are visible at
the board minimum height of 0.80 mm. Keep these details when updating the board.

- U103 reads vertically in the gap between its two upper pads. Keep the
  pin 1 mark and the orientation of the part unchanged.
- C909, C910 and C906 form a narrow column in component order. The 0.10 mm
  strokes leave space between the three rows and the R909 and R907 marks.
- Preserve the winding labels, primes and center taps in the two local
  Coilcraft footprints. Check them from the back of the board after placement.

## Match the rod enclosure

The recovered PCB used to model the rod receiver has SHA-256 `917fed24e2890b2d0eb447ca1b56ba0804786704a0d6086ef326e53f60fbb96a`. Adding the 0.4.1 title-block revision changes that digest to `ecd9b1c3eafa6c33f057a4a382e3d8b480d7350b2db7e56b5bf7d9132398b86b`. The 0.4.2 board has SHA-256 `d97393cb3b84b6fd3107fddfdace74584e8b3a53cdf55060fe41c7a6c0a8c4d5`. All three board files match byte for byte with the revision line removed. Copper, pads, holes and component positions are unchanged from the fit model's source.

The 0.4.3 board has SHA-256 `9984ef8397210c1a457506818e83257970bf4594472952c50c18383764ad85f3`.
Only the revision, descriptions, tags and datasheet links changed from 0.4.2.

The 0.4.4 board has SHA-256 `9a47493430bd426796e71fc41228f8127784074bdd57a528d721a8982702183a`.
Only its revision field changed from 0.4.3.

The 0.4.5 board has SHA-256 `b33b7000fc599699fb22521841deb100375e20618a6d94ec93f8fa723b13dbc2`.
The revision, component metadata and X901 pin 1 name changed. The geometry and routing match 0.4.4.

The 0.4.6 board has SHA-256 `6aa865c7719e7a8ee4e4f01d6f7c88a26834a5f1f92d95861944173f8da9a489`.
The four copper layers, mask, paste, silk, outline and drills match the 0.4.5
geometry. All nine locks and both transformer positions are unchanged.

The 0.4.7 board has SHA-256 `b09aafb83b9cefaba5b5baac480a2087b68a478bc8098fa99cc370a68c9f3a09`.
Its surface-mount footprint references and metadata changed. The fabrication
geometry and component positions still match 0.4.5.

The 0.4.8 board has SHA-256 `930d2152dc0333ca2bc9f585c6585006228066998ae16fa6796f60ef8edda71f`.
Q104 metadata, pin functions and the generated source net name changed.
All 179 nets retain the same 663 pin connections. The copper, drills,
footprint locations and component orientations match 0.4.7.

The 0.4.9 board has SHA-256 `6368aa492f706c1d2d82cff6777d21090366006dc04713f35add46012f0bdf09`.
Only the silkscreen changed in the fabrication plots. All four copper layers,
both mask and paste layers, board outline and drills match 0.4.8. All nine
locks, component positions and 663 pin connections are unchanged.

The 0.4.10 board has SHA-256 `36f6f6e642b4635c2571f8658ce87e05ee837626f560b9929d85ca89398fcf82`.
Only the revision and the 42 silkscreen text placements, sizes and strokes
changed in the PCB file. The copper, masks, paste, drills, outline and all
179 nets match 0.4.9.

## High priority warning cleanup

Run `just kicad-check` from the repository root with KiCad 9.0.4 and standalone
ngspice. Inspect `build/kicad/erc.json` and `build/kicad/drc.json` for locations.
0.4.11 passes `just kicad-release-check` with zero ERC and DRC warnings,
errors, disconnected items or schematic parity findings. The
[development exception list](../../scripts/kicad-warnings.json) is empty.
Any new warning fails the check. Track it as a high-priority issue under
the [warning policy](../../CODEX_WORKFLOW.md#warning-policy).

## Review before fabrication

- The [Gerber and drill files](Gerber/) and [HTML parts list](SignalSnagger.html) are historical 0.4 exports. **Do not order from them.** The board also carries an older silkscreen date. Check the markings and the fabricator's print limits, then regenerate all manufacturing files from the approved design.
- Run `just kicad-check` and `just receiver-sim` from the repository root. The [simulation notes](../../Docs/receiver-simulation-roadmap.md#rev-048-rf-to-headphone-case) describe the model and its limitations. Bench measurements and physical enclosure fit are still pending.
