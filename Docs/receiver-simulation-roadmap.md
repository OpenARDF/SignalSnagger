# Receiver simulation roadmap

The goal is a reproducible model of the SignalSnagger receiver from the RF
antenna port to the headphone output.  Simulation results must distinguish
published component behavior, engineering assumptions, and hardware-correlated
measurements.

## Stage 1 - nominal end-to-end path

- Assign ngspice-compatible models to the active RF, quadrature detector,
  baseband, processor-passthrough, and audio-output parts.
- Use a 44.1 kHz, 10-bit sampled I-channel passthrough from the AVR ADC input to
  its DAC output.  Leave I/Q combination, decimation, and DSP filtering out.
- Preserve published package pin mappings in every assigned model.
- Resolve the voltage-reference identity as REF4132B25 (2.5 V), matching the
  BOM/MPN and the circuit's mid-supply bias function.
- Keep antenna excitation and component/model uncertainty explicit rather than
  presenting nominal models as measured receiver performance.
- Verify that every selected receiver-path part resolves to a model in an
  exported KiCad netlist; unrelated connector/mechanical placeholders are
  counted but do not block Stage 1 model assignment.

## Stage 2 - correlation and receiver-performance model

- Replace the nominal antenna port with measured loop/sense-antenna impedance,
  coupling, loss, and orientation-dependent signal sources.
- Fit T101 to Coilcraft S-parameters across the receiver band and include PCB
  interconnect parasitics.
- Validate vendor TS912 and REF4132 PSpice macro-models for ngspice compatibility
  and redistribution terms; use them when they improve verified accuracy.
- Correlate gain, bandwidth, noise figure, compression, intermodulation, switch
  feedthrough, and audio clipping against representative hardware measurements.
- Model component tolerances and temperature with corner and Monte Carlo runs.
- Capture both analog I and Q. Model the current firmware's amplified-I ADC
  input, sample timing, quantization, DAC behavior, decimation, filtering and
  gain control. Treat dual-channel sampling and new demodulation as SDR
  architecture experiments.
- Establish automated reference simulations and acceptance tolerances for
  sensitivity, selectivity, dynamic range, and audio output.
- Add a receiver-only simulation harness (or simulation variants) that excludes
  unrelated digital, connector, and mechanical placeholders from runnable
  end-to-end analyses.

Stage 2 is complete only when simulation-to-hardware differences are recorded
for named test conditions; a converged simulator run alone is not validation.

## Rev 0.4.8 RF-to-headphone case

The recovered design uses the KiCad source files from commit
`16ff2ecedc4102a43dab44f5bf945d58782689b9`, tagged
`archive/development2-pre-cleanup-2026-10-19`. The local SPICE fields
annotate the recovered symbols for simulation. The [0.4.10 board and schematic](../KiCad/SignalSnagger/README.md) retain the
0.4.1 ADC bias network and all of its connections. The 0.4.9 and 0.4.10 silkscreen edits
leave the 0.4.8 simulation circuit unchanged. The Gerber files and HTML parts list predate that change.
Regenerate them from the reviewed design before fabrication.

Use KiCad **9.0.4**. On macOS the harness defaults to the KiCad 9 app in
`/Applications/KiCad`. For another install, set `KICAD_CLI` to the 9.0.4
executable. Run `just spice-check` to verify the assignments and
`just receiver-sim` for the default 10 µV peak tone. For a separate test
with a larger input, run `just receiver-sim 100`. The run also needs
standalone ngspice, Python 3.8+ and the C++ compiler used by `just test`.

The stimulus at J105 is 3.6008 MHz with a 50 Ω source and a 3.6000 MHz LO.
This conducted test bypasses the antenna and sense path. The RF deck
includes the recovered U106 DAC and U101 bias circuit. U106 is fixed at
code 1024 with a 5 V supply reference. Both decks use 7.4 V on `+VSW` by
default. U303 at tap 64 and U304 drive a 32 Ω load at J301.4 with U301 parked at AUD_MID. The [0.4.11 audio checks](production-audio.md) also exercise both detector populations and both jack contacts. Use `just receiver-sim 10 7.4 16`
for the same RF input with a 16 Ω earphone. The last two arguments accept
6–8.4 V and 4–32 Ω per channel.

The 12-bit ADC samples `I_ADC` at 48 ksample/s with a 2.048 V reference.
C227 (2.2 µF) couples the U901B output to that node. R217 (14.7 kΩ) and
R218 (10.2 kΩ) set the bias from the 2.5 V `Vref` to GNDD. They replace
the archived R918/R919 I-channel divider. The full Q channel uses a matched divider and C304. The host helper runs the existing firmware's neutral-gain,
filter-off direct path to the 10-bit DAC. Each run saves the schematic
netlist, decks, logs, ADC/DAC codes, I/Q samples, headphone waveform and
`summary.json` under `build/`.

The run starts from a settled DC operating point. It uses ideal ADC sampling
and fixed device control settings. Bench correlation is required for RF gain
versus U106 code, actual ADC noise and loaded audio output. See the
[LM386 study](lm386-audio.md) for the change from 4 V, checks of both
U304 and U902, and the bench procedure.

## Compare the sense amplifiers

Run `just sense-null` for the [coupled antenna study](sense-null-study.md).
It compares fixed adjustments across 3.50–3.70 MHz with the tuned loop,
both sense windings, the loaded pickup and the whip present. The
isolated winding test below remains useful for checking device behavior.

Start the bench comparison with **Q101**. It gave similar winding drive
at lower bias current and a wider adjustment range in the nominal model.
Keep **Q104** in the comparison for short sense antennas. Its higher input
impedance reduced sensitivity to antenna capacitance. The production
choice depends on front/back discrimination with the real antenna.

Run `just sense-sim` with KiCad 9.0.4 and standalone ngspice. Each
`build/sense-sim-*` directory contains the exported netlist, model library,
decks, logs, waveforms and `sense.csv`. Each deck uses exactly one
[transistor option](../KiCad/SignalSnagger/README.md#sense-amplifier-options-in-048).
The fixture selects U104 and leaves U105 off. It assumes closed JP104
and JP106 and the following return paths from the root sheet.

| Fixture | Transistor path | Winding returns |
| --- | --- | --- |
| Q101 | Emitter through R118 and JP105 | Ground via JP103 and JP107, isolated from +VSW |
| Q104 | Drain to switches, R114 and C109 at source, unused JP105 branch omitted | +VSW via JP101 and JP102, isolated from ground |

These are simulation assumptions. Check continuity and polarity on the
specific build before applying power. JP101 and JP102 have copper bridges
on the PCB. Closing a ground return while the corresponding supply bridge
is intact shorts +VSW to ground.

### 0.4.8 results

At 3.6 MHz, 7.4 V, 25 °C and 20% RV101 travel from ground, the 15 pF
antenna source drives C101 at J108. Each uncoupled winding is 1 µH in
series with 1 Ω. Positive current flows from U104 into the winding.
The transfer is RF winding current per volt of open-circuit signal.
Phase refers to that signal. The input impedance includes C101.

| Device | DC winding current | Input magnitude | RF transfer | Phase |
| --- | ---: | ---: | ---: | ---: |
| Q101 | +1.20 mA | 2.76 kΩ | 5.41 mA/V | −1.5° |
| Q104 | −3.83 mA | 16.53 kΩ | 5.29 mA/V | −165.1° |

The phase difference is about 164°. Check sense polarity on both switch
positions before interpreting a reversed indication. This model omits
mutual coupling, the tuned loop and pickup, and the operator's body.
It cannot predict null depth or select the correct sense direction.

The sweep samples RV101 every 5% at 3.5, 3.6 and 3.7 MHz. The CSV marks
points active when the absolute DC winding current exceeds 50 µA and
the bias margin is positive. The margin is collector minus base voltage
for Q101 and drain minus gate voltage minus the cutoff magnitude for Q104.
This is a screening criterion. It does not establish large-signal linearity.

- At 3.6 MHz the nominal active samples span 10–65% for Q101
  (1.47–7.82 mA/V) and 0–50% for Q104 (4.42–6.28 mA/V).
- At 20% RV101, changing antenna capacitance from 5 to 30 pF changed
  transfer from 2.65 to 7.28 mA/V for Q101 and 4.06 to 5.72 mA/V for Q104.
- The model varies the supply (6 and 8.4 V), antenna (5 and 30 pF),
  winding (0.5 and 2 µH) and BJT forward beta parameter (120 and 350).
  The JFET trials use 24 and 60 mA IDSS at nominal cutoff and paired
  trials of 24 mA at −2 V and 60 mA at −6 V. At 6 V supply the −6 V
  trial has no positive bias margin. These cases illustrate sensitivity
  and do not represent a measured population.
- In ngspice 47 the switch could bias on at DC and appear open in AC.
  The AC decks use fixed states with the same on/off resistances.
  The 3.6 MHz check compares complex transfer against a 100 µV peak
  transient using the original switch at 20% RV101, within 1%.

For [bench validation](https://github.com/OpenARDF/SignalSnagger/issues/82),
measure winding impedance, coupling and sense antenna capacitance. Record
bias, current, adjustment range and phase for both builds across the band
and battery range. Compare front/back ratio, null depth, direction and
overload behavior with the same loop and signal source before setting a default.

## Compare the I-channel bias networks

Run `just adc-bias-check` to repeat the small-signal study without running
the RF transient. The command exports the current KiCad netlist and saves
the decks, frequency sweeps and `baseband-summary.json` in a new
`build/adc-bias-*` directory. It needs KiCad 9.0.4 and standalone ngspice.

The fixture isolates U901B and its feedback network. It compares the
unloaded amplifier, the current C227/R217/R218 network, half the nominal
capacitance, the archived 62 kΩ / 43 kΩ divider from `16ff2ec`, and both
networks in series. The last case checks what would happen if the old
divider were accidentally retained. The reference is modeled as 2.5 V
with 0.2 Ω series resistance and 100 nF bypass capacitance.

At 800 Hz the nominal 0.4.1 model gives 7.754 dB more signal than the
archived divider and a source impedance of 89.81 Ω at the ADC pin. The
estimated R217/R218 thermal noise contribution at 300 K is 6.54 nV RMS
from 300 Hz to 3 kHz. This estimate includes the amplifier's loading of
the divider. It excludes amplifier noise, sampling effects and mixer noise.
The regression limits check the model only. Confirm receiver sensitivity
and source impedance on hardware.

## Refine and validate the model

1. Correlate the first tone against measurements at I/Q, the DAC and the
   loaded headphone output. Add a tone at the opposite LO offset to check
   quadrature phase and polarity. Record fixture, input power, gain, filter
   setting, supply, load, board revision and firmware revision. Reserve an
   independent set of bench captures for validation.
2. Measure the transformer and loop/sense network with a calibrated VNA.
   Use scikit-rf to remove fixture effects where needed and fit a passive
   SPICE model if a lumped equivalent cannot reproduce measured loss and
   phase. Add antenna orientation and coupling after the conducted-path case.
3. Use short switching-level ngspice runs for conversion, overload, and
   deterministic spurs. Use SciPy for spectral analysis and correlation of a
   faster complex-baseband model, calibrated against those runs and bench
   data. Extend the C++ harness to the firmware's 12 kHz filtered path and
   detector before using it for longer CW tests and ADC architecture sweeps.
4. Validate headphone noise and sensitivity separately with the input
   termination and output bandwidth recorded. Ordinary operating-point
   SPICE noise analysis is limited to linearized stages. Use measured
   receiver noise to account for noise folding in the clocked detector.
   Evaluate Xyce harmonic balance on a small two-tone detector deck if
   transient runtime or spur validation becomes limiting. Consider a
   periodic-noise solver if unexplained mixer noise limits the design.

## GNU Radio replay on macOS

Each `just receiver-sim` run saves two synchronized recordings. Run
`just receiver-capture-check <directory>` with the printed output directory
to verify both against the raw voltages in `rf.dat`.

| Recording | I channel | Q channel |
| --- | --- | --- |
| `iq.cf32` | I_ADC after C227 and the bias divider | Q_ADC after R301/R302 and C304 |
| `iq-amped.cf32` | U901B pin 7 before C227 | U302B pin 7 before the divider |

Compare the two to separate amplifier behavior from the ADC input networks.
Only the I_ADC samples drive the firmware audio path. Each recording contains
interleaved little-endian float32 I and Q samples at 48 ksample/s. The
matching `iq.json` or `iq-amped.json` records the sample rate, center
frequency, voltage units and DC offsets removed from that pair of nodes.

Install GNU Radio separately, then set up a Companion flowgraph using
a complex File Source with the chosen file and its recorded sample rate.
Use the stream for spectrum inspection or a candidate SDR DSP chain, and
compare its output with the same input vectors from the host firmware model.
For firmware parity, account for the recorded DC offset, reproduce ADC clipping
and quantization, and use the actual I-channel processing and sample timing.
GNU Radio supplies the streaming DSP portion. The ngspice decks supply the
analog receiver and loaded headphone response.

- [GNU Radio for Apple Silicon](https://formulae.brew.sh/formula/gnuradio)
- [GNU Radio File Source](https://wiki.gnuradio.org/index.php/File_Source)
