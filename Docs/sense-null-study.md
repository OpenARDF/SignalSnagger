# 80m sense amplifier and coupled antenna study

Run `just sense-null` at the repository root with KiCad 9.0.4, Python 3.8+
and standalone ngspice (tested with 47). This is a small-signal simulation
of the two alternative 0.4.8 assemblies. Keep the board, BOM and assembly
default unchanged until the [antenna tests](https://github.com/OpenARDF/SignalSnagger/issues/82)
establish how the real receiver behaves.

## What to try on the bench

At 7.4 V and 25 °C the following settings maximize the weakest front/back
ratio found across SignalSnagger's 3.50–3.70 MHz range. All columns use
the better of the two fixed polarities. RV101 travel starts at ground.

| Build | Stock parts, 20% | Stock parts, best trim | Best parts and trim | Worst frequency | DC winding current |
| --- | ---: | ---: | ---: | ---: | ---: |
| Q101 BJT | 26.49 dB | 40.71 dB at 18.1% | 48.57 dB at 17.6% | 3.500 MHz | 0.96 mA |
| Q104 JFET | 17.16 dB | 18.16 dB at 5.8% | 43.08 dB at 39.0% | 3.500 MHz | 2.98 mA |

- **Q101** uses C101 = 47 pF and R118 = 33 Ω with the reference winding sense.
- **Q104** uses C101 = 1 nF, R114 = 1.8 kΩ and C109 = 220 nF with the opposite
  winding sense. Both capacitors are at the upper ends of the search. At
  C109 = 100 nF the best ratio is 42.33 dB. Check actual capacitor impedance
  at 3.6 MHz before selecting a bypass part.

Populate only one amplifier. C101 is a shared location. The polarity signs
describe relative RF phase. Verify the actual indication in both switch
positions. Preserve the separate [DC return paths and jumper precautions](receiver-simulation-roadmap.md#compare-the-sense-amplifiers).

### How the battery changes the choice

At 6 V the nominal Q101 optimum falls to 15.95 dB. The nominal Q104
optimum leaves only 0.149 V of bias margin, below the 0.25 V screen.
The `battery` rows instead select the strongest minimum across 6, 7.4 and
8.4 V among the nominal finalists that pass bias screening at all three
voltages. Each keeps its nominal trim. The search does not re-optimize
the wiper for battery variation.

| Build | Parts | RV101 | 6 V | 7.4 V | 8.4 V |
| --- | --- | ---: | ---: | ---: | ---: |
| Q101 | C101 100 pF, R118 100 Ω | 35.9% | 27.63 dB | 34.96 dB | 32.32 dB |
| Q104 | C101 100 pF, R114 820 Ω, C109 220 nF | 0.1% | 40.36 dB | 40.53 dB | 40.08 dB |

**Test Q104 with R114 = 1 kΩ first if battery stability matters.** The
820 Ω result puts the wiper almost against its stop. Among finalists
with at least 5% travel left at both ends, Q104 with C101 = 1 nF,
R114 = 1 kΩ, C109 = 220 nF and RV101 at 5.6% holds at least 38.69 dB
across the three supplies and reaches a band minimum of 41.80 dB at 7.4 V.

The assumed antenna can change the ranking. For the nominal optima,
reducing J108 capacitance from 15 to 5 pF without readjustment drops
the band minimum to 9.18 dB for Q101 and 16.79 dB for Q104. Adding 0.02
to the direct coupling coefficient drops it to 39.19 and 37.82 dB.
Moving the wiper down half a percentage point gives 34.69 and 42.87 dB.
Measure the antenna before choosing a production configuration.

## What the number means

The objective is rejection exactly behind the receiver relative to its
forward response at J105. For an ideal cosine loop and an omnidirectional
sense element, the azimuth response is `H cos(θ) + s E`. Here H and E
are the complex pickup voltages for the magnetic and electric excitations
with both circuits connected. The sign s selects one winding polarity.
Score each adjustment by the minimum of
`20 log10(|H + s E| / |H − s E|)` in dB. A negative score indicates a
reversed sense. This metric avoids rewarding a narrow null displaced
from the rear. It does not describe the sense-off bearing null.

A 16° phase error at equal magnitudes gives 17.04 dB rejection. The
[isolated winding comparison](receiver-simulation-roadmap.md#compare-the-sense-amplifiers)
measures phase between amplifiers. Cancellation depends on each amplifier
relative to the loop. After optimization the modeled residual phase at
3.6 MHz is +0.024° for Q101 and +0.742° for Q104. Absolute sensitivity
also matters. For the normalized 1 V/m excitation, modeled forward pickup
at 3.50, 3.60 and 3.70 MHz is 16.0, 51.3 and 16.6 mV for Q101 and 16.5,
73.8 and 17.1 mV for Q104. These are linear transfer values. A deep
ratio at a band edge can coexist with substantial loss of forward signal.

## Antenna and receiver model

The exported KiCad netlist supplies the amplifier, C104 (51 pF) and
receiver input from J105 through C120, L102, C105, Q103, Q102 and T101,
including the bias servo. A 50 Ω differential termination approximates
the detector at T101. The clocked detector, noise, compression, conductor
routing and operator interaction are outside this model. U104 and U105
use the static AC switch approximation from `just sense-sim`.

The field model uses open-circuit voltage per unit field and a coupled
pickup as described in [DL7VDB's antenna analysis, equations 1–10](https://ardf.darc.de/contest/technik/fpe80e.htm).
The following values are **trial assumptions** for the rod assembly.

| Parameter | Nominal value |
| --- | --- |
| Tuned winding | 20 µH, unloaded Q of 80 at 3.6 MHz, fixed 5.65 Ω series loss |
| Stray capacitance across tank | 5 pF |
| Two switched sense windings | 1 µH and 1 Ω each, opposite dots |
| Pickup at J105 | 0.5 µH and 0.5 Ω |
| Coupling to tank | 0.20 each sense winding, 0.30 pickup |
| Other coupling magnitudes | 0.04 sense to sense, 0.06 each sense to pickup |
| Electric source at J108 | 0.10 m effective height through 15 pF in series with C101 |
| Magnetic source | 0.010 m equivalent open-circuit height at 3.6 MHz |

For a unit far-field wave the tank EMF scales as `j f / 3.6 MHz` times
its effective height. Each auxiliary winding sees the corresponding EMF
scaled by `k sqrt(Laux / Ltank)` with consistent dots. The six mutual
couplings use common tank flux by default. The `extra_k` parameter adds
independent sense-to-pickup coupling. The model rejects an invalid
inductance matrix. Under the common-flux assumption, tank loss and
detuning affect both pickup contributions almost identically. This
explains why halving Q or adding 2 pF across the tank changes pickup
level with very little change in the ratio. Real stray paths can break
that symmetry.

## Search and reproduction

1. Maximize the sense-off magnetic pickup at 3.6 MHz over C103's
   8.5–100 pF range, refining to 0.1 pF. Hold the resulting 41.5 pF
   across the band for both assemblies.
2. Search 40 BJT and 168 JFET part combinations in
   [the simulation script](../scripts/sense_null.py). At each combination
   search RV101 in 5 percentage point steps, then refine locally at 1 and
   0.1 points. Use 21 frequencies spaced 10 kHz apart. Require more than
   50 µA of DC winding current and more than 0.25 V of bias margin
   (Vcb for Q101, Vdg minus the cutoff magnitude for Q104).
3. Re-rank each combination's best trim on 201 frequencies spaced 1 kHz
   apart. Keep C103, RV101 and polarity fixed. Compare the battery
   endpoints without readjustment. The finite grid and ideal components
   limit the precision and scope of the optimum.
4. For reported settings check the sum against simultaneous excitation
   and verify that the other switch exchanges front and rear. Check
   electric leakage with both switches open for the stock assemblies.

Each `build/sense-null-*` directory contains the exported circuit, model
library, final decks, logs, waveforms and four reports.

- `summary.json` records antenna inputs, tuning and the selected settings.
- `candidates.csv` ranks nominal finalists. A blank supply score indicates
  failed bias screening. Ignore the other assembly's component columns.
- `band.csv` gives both contributions, residual phase, forward, rear,
  front/back ratio and stock sense-off pickup at each frequency.
- `sensitivity.csv` changes one condition at a time for each selected
  design, including paired JFET cutoff and IDSS cases. Treat rows with
  `active=False` as rejected trials.

Measure inductance, Q, mutual coupling and winding polarity on the
assembled antenna. Measure J108 capacitance and the relative electric
and magnetic responses with the case closed and in hand. Copy the
`antenna` object from `summary.json` into a separate JSON file and update
its values. Partial overrides such as `{"tank_uh": 19.8, "antenna_pf": 12}`
also work. Run `python3 scripts/sense_null.py --antenna measured.json`.
Compare both builds with one fixed adjustment at the band edges and center,
over the battery range, recording forward level, rejection, bearing and
overload behavior.
