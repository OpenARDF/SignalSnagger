# SignalSnagger receiver SPICE models

This directory contains the Stage 1 nominal models assigned to the KiCad
schematic from the receiver RF input through the headphone amplifier.  The
models target KiCad 9's ngspice backend and use `${KIPRJMOD}`-relative paths so
the project remains portable.

## Model status

| Schematic parts | Model | Basis | Stage 1 limitation |
| --- | --- | --- | --- |
| Q101–Q103 | `SS_SMMBT2222ALT1G` | 2N2222A-class Gummel-Poon model and onsemi device limits | Not yet correlated to a measured SMMBT2222ALT1G lot at 3.5-3.7 MHz |
| Q104 | `SS_SMMBFJ310LT3G` | Square-law N-channel JFET constrained by the onsemi DC ratings | Estimated capacitances and channel modulation. Check against actual parts and windings. |
| U104, U105 | `SS_DG9422E` | Vishay published on-resistance and nominal capacitance | Charge injection and control feedthrough omitted |
| RV101 | `SS_POT_10K` | Schematic resistance | Linear, nominal midscale |
| U101 | `SS_MIC6211_BIAS` | MIC6211 nominal open-loop gain and 2.5 MHz GBP | DC bias servo with approximate output headroom |
| U106 | `SS_MCP4726_FIXED` | 12-bit DAC with VDD reference, fixed code 1024 | I²C, settling, and noise omitted |
| U301 | `SS_TMUX1133` | Three 2 Ω switches with 1 GΩ off resistance | No switching charge or capacitance |
| U305 | `SS_TLV9001` | Follower with 5 Ω source impedance | No dynamics or rail limits |
| U306 | `SS_PCA9306` | Bus placeholder | No translation or timing model |
| U303, U903 | `SS_MCP4531` | 50 kΩ, terminal B at AUD_MID, tap 64/128 | I²C and analog rail protection omitted |
| T101 | `SS_PWB_4_CLC` | Coilcraft published inductance, DCR, 1:4 impedance ratio, and bandwidth | Coupling and capacitance are nominal; S-parameter fit is Stage 2 |
| U102 | `SS_PI5C3253` | Diodes Incorporated truth table, on-resistance, and capacitance | Behavioral switches omit nonlinear distortion and charge injection |
| U103 | `SS_REF4132B25` | TI 2.5 V part selected by the BOM/MPN and the circuit's mid-supply bias requirement | Nominal DC behavior only; startup/noise/load regulation are simplified |
| U302, U901 | `SS_TS912_DUAL` | ST TS912 limits (1 MHz GBP, rail-to-rail output, 65 ohm macro-model output resistance) | Behavioral surrogate; slew rate, noise, and output-current limiting are not complete |
| U201 | `SS_AVR128DA48_PASS_44K1` | Requested Stage 1 processor placeholder | Samples I/PD2 at 44.1 kHz, quantizes to 10 bits, and drives DAC0/PD6; Q/DSP/decimation are deferred |
| U202 | `SS_SI5351_QSD` | Receiver quadrature-clock requirement | Ideal 3.6 MHz quadrature clocks; programmed frequency and clock impairments are parameters for later sweeps |
| U304, U902 | `SS_LM386_1` | TI LM386-1 typical gain, bandwidth and output curves | Gain-dependent bandwidth and nominal clipping. Gain-pin DC bias is omitted. See the [loaded audio checks and bench plan](../../../Docs/lm386-audio.md) for limitations. |
| D301 | `SS_MSS1P4_M3` | Vishay ratings and typical Schottky behavior | Nominal detector/limiter model pending measured curve fit |

These are analysis aids, not substitutes for hardware measurements.  The
behavioral models are deliberately prefixed `SS_` to prevent them from being
mistaken for vendor-supplied macro-models.

Use `just sense-sim` for the [separate Q101 and Q104 builds](../../../Docs/receiver-simulation-roadmap.md#compare-the-sense-amplifiers).
Q104 maps package pins 1, 2 and 3 to D, S and G. The subcircuit expects
D, G and S in SPICE order. The nominal assumptions are 36 mA IDSS at
10 V, −3.5 V cutoff, 0.003/V channel modulation, 4 pF CGS and 2 pF CGD
at zero bias. The regression checks IDSS and the DC slope near 10 mA
against the datasheet ranges. That slope approximates low-frequency
transconductance. The model has no measured RF fit.

Use `just sense-null` for the [coupled 80m antenna study](../../../Docs/sense-null-study.md).
It searches part values, RV101 and relative sense polarity for each build.
The antenna inputs are adjustable estimates pending measurements.

The conducted `just receiver-sim` fixture bypasses both sense paths.
It uses the host firmware helper for 48 ksample/s ADC and DAC processing.
U103 uses `REF4132B25DBVR` in the schematic and PCB. The manufacturer
part number selects the 2.5 V SPICE model.

Run `just spice-check` from the repository root to export the KiCad SPICE
netlist and verify that every Stage 1 receiver-path reference resolves to the
intended repository-local model. Exporter diagnostics fail the check.
Use `just kicad-check` for board, schematic and model checks. Bench
correlation of loaded audio levels remains open in [#70](https://github.com/OpenARDF/SignalSnagger/issues/70).

## Reference sources

- onsemi, *MMBT2222LT1, SMMBT2222ALT1 General Purpose Transistors*:
  <https://www.onsemi.com/pdf/datasheet/mmbt2222lt1-d.pdf>
- [onsemi MMBFJ309LT1/D, SMMBFJ310L ordering and electrical characteristics](https://www.onsemi.com/download/data-sheet/pdf/mmbfj309lt1-d.pdf)
- [Vishay DG9421E and DG9422E SPST switches](https://www.vishay.com/docs/75411/dg9421e.pdf)
- Coilcraft, *PWB-4-CLC Wideband RF Transformer*:
  <https://www.coilcraft.com/en-us/products/transformers/wideband-rf-transformers/smt/pwb/pwb-4-c/>
- Diodes Incorporated, *PI5C3253 Dual 4:1 Mux/Demux Bus Switch*:
  <https://www.diodes.com/datasheet/download/PI5C3253.pdf>
- Texas Instruments, *REF4132 12-ppm/C Low-Noise Low-Power Precision Voltage Reference*:
  <https://www.ti.com/product/REF4132>
- STMicroelectronics, *TS912 rail-to-rail CMOS dual operational amplifier*:
  <https://www.st.com/resource/en/datasheet/ts912b.pdf>
- Texas Instruments, *LM386 Low Voltage Audio Power Amplifier*:
  <https://www.ti.com/lit/ds/symlink/lm386.pdf>
- Silicon Labs, *Si5351-B I2C-Programmable Any-Frequency CMOS Clock Generator*:
  <https://www.silabs.com/documents/public/data-sheets/Si5351-B.pdf>
- Microchip, *MIC6211 Operational Amplifier*:
  <https://ww1.microchip.com/downloads/en/DeviceDoc/MIC6211-Operational-Amplifier-DS20006346A.pdf>
- Microchip, *MCP4706/MCP4716/MCP4726 Data Sheet*:
  <https://ww1.microchip.com/downloads/en/DeviceDoc/22272C.pdf>
- Microchip, *MCP4017/18/19 Data Sheet*:
  <https://www.microchip.com/en-us/product/MCP4531>
- Microchip, *AVR128DA28/32/48/64 Data Sheet*:
  <https://www.microchip.com/en-us/product/AVR128DA48>

ST and TI publish fuller PSpice models for the TS912 and REF4132.  They are not
vendored here because Stage 1 must remain redistributable and ngspice-portable;
Stage 2 includes compatibility and license review before replacing the
surrogates.
