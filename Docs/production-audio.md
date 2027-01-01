# SignalSnagger 0.4.11 audio assembly and qualification

Use the [four sheets](../Schematic.pdf) and [KiCad project](../KiCad/SignalSnagger/README.md).
The checked-in design is the **full** build. Both assemblies use the same bare board.
Run `just kicad-release-check` with KiCad 9.0.4. It generates
`build/kicad/audio-{full,lean}.csv` with explicit FIT and DNP rows for the
controlled parts, plus a lean project in `build/kicad/lean`. The CSV files
are audio assembly instructions only. Use the corresponding project for
the complete BOM and placement export. Edit the full source and regenerate
the derived lean project whenever the board changes.

| Mode | PB5 | PB0 | J301.4 | J301.1 |
| --- | --- | --- | --- | --- |
| DAC mono | low | low | DAC | DAC |
| Analog mono | high | low | I + DAC cues | I + DAC cues |
| Analog I/Q, full only | high | high | I + DAC cues | Q + DAC cues |

J301.5 is the shared return. Use **32 Ω per ear** for the nominal test.
The two transducers have separate feeds. Reserve PB0 at J202 for IQ_SEL.
Leave the two selector pull-downs fitted. U301 parks the analog inputs at
AUD_MID in DAC mode. The buffered PD6 output goes to both mixers at all
times. Each source has its own 1 µF and 22 kΩ series path. Both 50 kΩ
pots reference the bypassed 2.5 V midpoint. AC coupling after the wipers
isolates it from the LM386 inputs. The I ADC path stays active for signal
strength and DSP. Direct I/Q uses the two analog filters, independent of
ADC timing. The PD3 coupling and bias match PD2 on the full build.

## Assembly inspection

| Function | Lean | Full |
| --- | --- | --- |
| Detector | Keep C114, fit R323 to Vref, omit R112 and U302 path | Keep C114, fit R112 and U302 path, omit R323 |
| Unused analog input | Fit R324 to park it | Omit R324 |
| Primary output and plug detect | U304, C325 and R315 | Same |
| Second ear | C326 from U304 | C912 from U902, fit U903 and Q chain |
| Controlled parts fitted | 60 | 91 |

**Never fit C326 and C912 together.** The separate 1206 lands permit
either assembly. Installing both couples the amplifier outputs. Verify
the exclusive fit optically and electrically before power. JP301 is gone.
Omit the extra taps and ASSI_NEAR network in both builds. C214 remains
open. The lean board omits 34 full-only parts and adds three. Retain U901
in both. Verify C325, C326, C912 and C328 for effective 47 µF at working
bias, tolerance, temperature and available height before ordering. The
nominal simulation uses ideal capacitors. Purchasing part numbers for these
capacitors remain open.

## Device and bus references

- [TMUX1133PW](https://www.ti.com/lit/ds/symlink/tmux1133.pdf) U301 has its enable tied low. [TLV9001DBV](https://www.ti.com/lit/ds/symlink/tlv9001.pdf) U305 buffers the DAC after R209.
- [MCP4531-503E/MS](https://ww1.microchip.com/downloads/aemDocuments/documents/OTH/ProductDocuments/DataSheets/22096b.pdf) U303 uses A0 high (0x2F), U903 low (0x2E). [MCP4726A2](https://ww1.microchip.com/downloads/aemDocuments/documents/OTH/ProductDocuments/DataSheets/22272C.pdf) U106 is 0x62. All are 7-bit addresses.
- [PCA9306DCTR](https://www.ti.com/lit/ds/symlink/pca9306.pdf) U306 translates I²C0 for the pots and U106. The project footprint follows TI's DCT0008A land pattern to preserve the 0.20 mm board clearance. Keep U202 on the low side and the display on I²C1.

## Selecting the firmware

Run `just avr-audio-builds`. Select the image by the assembly record
and confirm it on **Sounds → Route**. A missing I²C response cannot
identify the assembly.

| Build | Compiler setting | Local image | Route sequence |
| --- | --- | --- | --- |
| Lean | `SIGNALSNAGGER_AUDIO_BUILD=1` | `build/avr-lean/SignalSnagger.hex` | DAC mono → analog I |
| Full | `SIGNALSNAGGER_AUDIO_BUILD=2` | `build/avr-full/SignalSnagger.hex` | DAC mono → analog I → analog I/Q |

The existing `just avr-build` and single-image packaging path target
the prototype (setting 0). The two 0.4.11 builds are test images.
Use **Sounds → Route** and press the encoder to advance. The row identifies
LEAN or FULL. Hold left sense and turn the encoder for volume. The existing
encoder-held right-sense double press mutes program audio while leaving
cues available. Route changes restore program audio. A cold boot starts
in DAC mono at volume 4 (wiper 16 of 128). Routes and volume remain in
RAM. Per-ear calibration starts at zero trim.

On power-up or wake the firmware drives both selects low, centers PD6,
checks the expected volatile wipers at zero and allows 1.2 s for bias
settling. Mode changes take the wipers to zero before switching. Each ramp
step changes at most four codes and checks readback. The AVR uses PC2/PC3
for I²C0 and PB2/PB3 for the display. Check display rise times with the
internal pulls and with any J208 fixture connected. A failed control or
selector check shows **FAULT**. Inspect the image, straps, bus and selector
pins, then restart. The software parks the source and attempts to zero
both wipers. Hardware power-up and failed-device transients still need
measurement.

The 48 ksps direct path and the 12 ksps DSP both reserve eight DAC codes
at each end. The signed cue peaks at 16 mV nominal. In bypass, the ADC
continues to feed signal analysis and PD6 idles at 512 between cues. An
encoder tick is a four-cycle burst. Cues do not change either selector.
The battery menu still borrows the ADC. Dual-channel ADC processing and
the RF bias transfer curve are outside this audio change. The existing
RF control drives PE2, which goes to J213 on this revision. U106's A2
address is recorded for integration. Verify the actual device, program
the RF bias for bench tests and characterize RF gain versus code before
relying on the RF control. The RF simulation fixes U106 at code 1024.

## Reproduce and qualify

1. Run `just audio-check` for the nominal amplifier tests and all five
   mode/build combinations at 6 V/16 Ω, 7.4 V/32 Ω and 8.4 V/32 Ω.
   The routing test separates the 800 Hz analog signal from DAC program
   and 250 Hz cue tones. It compares both ears before and during a 16 mV
   peak cue. At 7.4 V the modeled stereo phase difference is 89.99°.
   Five additional 7.4 V/32 Ω runs replay the shared firmware mixer
   through the circuit with a held 10-bit DAC output. The largest simulated
   program change during the cue is under 0.001 dB. This exercises the
   integer audio path with synthetic input, independent of AVR timing.
2. Run `just audio-sim` for the 24 individual channel sweeps. From a
   filter output at 1 kHz, 7.4 V, 32 Ω and code 64, U304 and U902 give
   5.469 and 5.470 V/V respectively. The nominal half-power range is
   approximately 190–1419 Hz. See the [LM386 model study](lm386-audio.md)
   for device validation and the earlier simulation fixtures.
3. Run `just receiver-sim` for both detector populations. At 3.6008 MHz,
   10 µV peak, the modeled I beat is 3.918 mV peak lean and 3.865 mV full
   (+0.117 dB). Full ADC phase separation is 90.12°. The direct DAC
   replay uses the full I path. The analog and cue sources in the routing
   fixture are ideal stimuli. These checks do not simulate bus timing.
4. Keep [#70](https://github.com/OpenARDF/SignalSnagger/issues/70) open
   for measurements. Start on dummy loads. Check midpoint, inrush, turn-on
   and shutdown transients, loss of each pot, rail sequencing, I²C thresholds,
   PA4 detection, selector transitions and mute before using headphones.
   At 6, 7.4 and 8.4 V measure both outputs into 16 and 32 Ω per ear,
   channel tracking, clipping, noise, crosstalk and cue headroom. Compare
   250 Hz and 480 Hz cues, gain, cutoff frequencies and phase against
   simulation. Check both RF offsets across 80m, enclosure fit and thermal
   margin. A quiet startup may require hardware muting if the bias transient
   is excessive. Keep fabrication and listening approval pending these checks.
