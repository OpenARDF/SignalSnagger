"""Exercise every supported listen mode against the exported KiCad circuit."""

import cmath
from math import degrees, isclose, log10, sqrt, tau

from audio_spice import prepare_audio, routing
from receiver_spice import run_deck


def component(rows, column, hz):
    return sqrt(2) * sum(row[column] * cmath.exp(-1j * tau * hz * row[0])
                         for row in rows) / len(rows)


def test(build, mode, rail, load):
    lean = build == "lean"
    parts = routing(netlist, ["U304"] if lean else ["U304", "U902"], mode, rail, load, lean)
    # Distinct tones expose wrong switches even if the two channels have
    # identical gains. Both analog sources remain live during DAC listening.
    parts += ["Vi i_source 0 SIN(2.5 0.0141421356 800)", "Ri i_source I_amped 50",
              "Venv env 0 PWL(0 0 40m 0 44m 1)",
              "Bpd6 /Processor/DAC0 0 V=1.024+0.016*V(env)*sin(2*pi*250*time)"
              + ("+0.0141421356*sin(2*pi*1000*time)" if mode == "dac" else "")]
    if not lean:
        parts += ["Vq q_source 0 SIN(2.5 0.0141421356 800 0 0 90)",
                  "Rq q_source /Audio/Q_AUDIO 50"]
    probes = "v(hpu304) v(hpu902)"
    case = f"{build}-{mode}-{rail:g}V-{load}ohm"
    data = run_deck(output, ngspice, case, parts,
                    [".control", "tran 5u 80m 0 5u", f"linearize {probes}"], probes)
    # Whole cycles of 250, 800 and 1000 Hz in each 20 ms window.
    before, during = data[4000:8000], data[12000:16000]
    if len(during) != 4000:
        raise ValueError(f"Incomplete trace {case}")
    wanted = 1000 if mode == "dac" else 800
    levels = []
    for col in (1, 2):
        old = component(before, col, wanted)
        signal = component(during, col, wanted)
        cue = component(during, col, 250)
        if not (0.04 < abs(signal) < 0.07 and 0.04 < abs(cue) < 0.07 and
                abs(component(before, col, 250)) < 0.0002 and
                abs(20 * log10(abs(signal / old))) < 0.01 and
                abs(component(during, col, 1800 - wanted)) < 0.0002):
            raise ValueError(f"Incorrect program or cue in {case} ear {col}: {old} {signal} {cue}")
        levels.append(signal)
    phase = degrees(cmath.phase(levels[1] / levels[0]))
    if not (isclose(phase, 90 if mode == "stereo" else 0, abs_tol=0.2) and
            abs(20 * log10(abs(levels[1] / levels[0]))) < 0.05):
        raise ValueError(f"Check channel balance in {case}: {levels}")
    print(f"PASS {case}, program phase difference {phase:.3f} deg")


_, ngspice, output, netlist = prepare_audio("audio-routing-")
for assembly in ("lean", "full"):
    for listen in (("dac", "mono") if assembly == "lean" else ("dac", "mono", "stereo")):
        for voltage, impedance in ((7.4, 32), (6, 16), (8.4, 32)):
            test(assembly, listen, voltage, impedance)
