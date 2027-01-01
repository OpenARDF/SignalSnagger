# LM386 gain and headphone response

For the new board use the [0.4.11 assembly guide and bench checklist](production-audio.md). The source routing, gain results and assembly instructions below document the 0.4.10 baseline.

The 0.4.10 schematic drives one earphone from U304 and the other from U902.
Use **32 Ω per channel** as the nominal resistive load with JP301 open.
These are simulation results. [Issue #70](https://github.com/OpenARDF/SignalSnagger/issues/70)
remains open for measurements of both channels.

## Headphone connections

A stereo plug has separate left and right signals and a common return
([Shure PSM600, audio output](https://pubs.shure.com/view/guide/PSM600/en-US.pdf#page=18)).
32 Ω is a common portable headphone rating, with other impedances available.
For example, see the [beyerdynamic DT 770 PRO](https://global.beyerdynamic.com/p/dt-770-pro-32-ohm)
and the [Android headset specification](https://source.android.com/docs/core/interaction/accessories/headset/plug-headset-spec)
for impedance **per ear speaker**. Two 32 Ω drivers wired in series would
present 64 Ω. In parallel on a single source they would present 16 Ω.

| Channel | 50 Ω source and path | Gain control at pin 1 | Output load |
| --- | --- | --- | --- |
| U304 | DAC0 via R209, C301, R312 and U303, U301 Q feed off | C321, R321 | C325 to J301.4, return J301.5 |
| U902 | I_amped via C903 and U903 | C908, R910 | C912 to J301.1, return J301.5 |

The [J301 drawing](https://www.switchcraft.com/assets/1/24/35RASMT2BHSNTRX_CD.pdf)
and KiCad electrical netlist identify the contacts. R315 branches from
J301.4 to the detector net named `Headphone`. The old fixture put the
load and probe after this extra 10 Ω. The corrected fixture keeps R315 and
C204 on the detector branch and omits detector diodes D201 and D202.
KiCad exports J301 and JP301 as SPICE placeholders, so the scripts also
check the electrical netlist before attaching the loads.

## Reproduce the checks

Run from the repository root with KiCad 9.0.4 and standalone ngspice
(results below used ngspice 47).

```sh
just spice-regression
just audio-check
just audio-sim
just receiver-sim 10 7.4 32
```

Both KiCad gates include the component checks and the nominal two-channel
test. The full audio sweep saves the netlists, model, decks, logs, AC and
transient data and `summary.csv` under the printed `build/audio-sim-*`
directory. The [receiver fixture](receiver-simulation-roadmap.md) takes
RF peak µV, switched supply volts and load Ω per channel, in that order.
Run `just receiver-capture-check <directory>` on its separate output directory.

## Amplifier checks against TI

[TI LM386, SNAS545D](https://www.ti.com/lit/ds/symlink/lm386.pdf) section 6.5
and figures 6-1, 6-3, 6-4 and 6-6 give typical values and curves. The
following 6 V checks include points used to fit this behavioral model.
Graph readings are approximate. The 8 Ω test uses a 1000 µF coupling
capacitor to isolate the amplifier from the board's audio filtering.

| Test | TI typical or circuit expectation | Simulation |
| --- | --- | --- |
| Idle current and output bias | 4 mA, half supply | 4.00 mA, 3.00 V |
| 1 kHz, pins 1 and 8 open | 26 dB, about 20 V/V | 20.00 unloaded, 19.75 V/V into 8 Ω |
| 1 kHz, 10 µF across pins 1 and 8 | 46 dB, about 200 V/V | 199.04 V/V unloaded |
| 1 kHz, board 1 µF and 470 Ω to ground, pin 8 open | about 58.4 V/V from the gain network | 58.47 V/V unloaded |
| 300 kHz, gain pins open | −3 dB | 14.14 V/V |
| 100 kHz, 10 µF bypass | about 39 dB | 38.35 dB |
| 1 MHz, open and bypassed | curves converge near 12 dB | 11.05 and 11.90 dB |
| 1 kHz into 8 Ω, gain pins open, 72 mV peak input | 0.2% THD at 125 mW | 0.175% at 125.8 mW |
| Same, 135 mV peak input | 325 mW at 10% THD | 320.9 mW at 9.93% |

The previous 5 Ω series resistance reduced the 8 Ω gain to 12.31 V/V.
Its fixed 300 kHz pole left bypassed gain at 45.56 dB at 100 kHz. Its
limiter produced about 2.1% distortion at just 43 mW in the 72 mV test.

The new model uses an equivalent 512 µH in the gain network to move one
pole with closed-loop gain. A second pole near 466 kHz brings the open-pin
bandwidth to 300 kHz. The equivalent inductance represents feedback dynamics.
The model draws idle and positive output current from pin 6, filters the
midpoint through pin 7 and limits swing against the instantaneous rails.
The output stage uses 1.4 Ω with 1.3 Ω of small-signal compensation and a
soft knee with 0.6 V headroom. These fitted parameters cannot establish real
output impedance, gain-pin DC voltages, current limits, thermal behavior,
noise, stability or distortion away from the fitted conditions.

## Board results

The two channels are simulated separately at 25 °C with an ideal switched
battery supply, a 5 V pot supply, tap 64 of 127, a 10 µF bypass at pin 7
and a 22 µF output capacitor. Each 10 Hz to 1 MHz sweep uses 80 points per
decade. The passband is the pair of half-power crossings relative to that
channel's peak **from the open-circuit source to the jack**. The input
network and coupling capacitors explain why this is much narrower than
the bare LM386 bandwidth.

At 7.4 V and 32 Ω, both channels idle at 7.358 V on pin 6 and 3.679 V
on pin 5. Gains and phase below are at 1 kHz.

| Channel | Pin 5 / pin 3 | Jack / pin 3 | Jack / source | Phase from source | Passband |
| --- | ---: | ---: | ---: | ---: | ---: |
| U304 | 58.30 V/V | 56.84 V/V | 12.38 V/V | −21.2° | 252–1572 Hz |
| U902 | 58.30 V/V | 56.86 V/V | 13.99 V/V | −19.9° | 255–1610 Hz |

With a 16 Ω load per ear the passbands shift to 337–1834 Hz and
341–1873 Hz, respectively. Over all 24 cases (two channels, 6/7.4/8.4 V,
4/8/16/32 Ω), the small-signal response from 20 Hz to 20 kHz agreed within
0.07 dB with a separate calculation using the nominal passive network,
gain divider and 0.1 Ω small-signal output resistance, omitting the two
high-frequency poles. The 4 Ω and 8 Ω cases are stress tests.

The 1 kHz transient starts at 10 mV RMS, steps to 0.5 V peak from 20 to
30 ms, then returns to the initial level until 60 ms. Each reading uses the
last four cycles of its segment with 2 µs samples and harmonics 2–10 for THD.
At 7.4 V and 32 Ω the initial jack fundamentals were 123.85 and 139.92 mV
RMS. During overload they reached 2.32 and 2.34 V RMS with 26.4% and 28.9%
THD. All 24 simulations showed compression, kept pin 5 within the local
rails and recovered to within 1% of the initial amplitude in the final
window. This test does not determine the real recovery time.

## RF-to-headphone comparison

The receiver fixture now uses the nominal 7.4 V two-cell supply for both
the RF and audio stages. The previous 4 V setting left the LM386 below
4 V after the supply resistor. In the old 10 µV peak run the DAC also
stayed at code 512 throughout the final 5 ms. The 20.32 µV AC RMS residual
in that window was not a useful measure of audio gain.

Replaying the **same 7.4 V DAC samples** at 7.4 V and 32 Ω isolates the
changes from the RF operating point. The baseline is commit `d9d83fa`.

| U304 replay | Final 5 ms AC RMS |
| --- | ---: |
| Previous model, old detector load and probe | 18.26 mV |
| Previous model, load and probe at J301.4 | 22.94 mV |
| Revised model, load and probe at J301.4 | 26.23 mV |

The new 10 µV peak receiver run at 3.6008 MHz with a 3.6000 MHz LO
produced 481 ADC samples, codes 2035–2056, with zero rail hits. The
800 Hz component at J301.4 was 26.01 mV RMS. This receiver run exercises
U304 only. The two-channel test above drives U902 independently.

## Bench work still open

1. Record the assembly revision, LM386 marking, JP301 state, pot codes,
   actual supply at the board and pin 6, and pin 5 DC voltage. Start with
   7.4 V and a separate 32 Ω dummy load from each signal contact to J301.5.
2. With the normal source isolated, apply a calibrated 50 Ω source at each
   listed input in turn. Log open-circuit level, pin 3, pin 5 and jack
   amplitude and phase over the audio band. Compare at 800 Hz, 1 kHz and
   both half-power crossings. Record the actual load versus frequency
   before substituting a specific headset.
3. Use suitably rated dummy loads only for overload tests. Increase drive
   gradually, record THD versus output power, supply sag, clipping onset
   and recovery. Compare the waveforms using the same time windows.
4. Attach results and conditions to #70, address discrepancies and rerun
   both the audio and receiver tests at the measured supply and load.
