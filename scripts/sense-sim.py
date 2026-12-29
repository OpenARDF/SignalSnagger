"""Compare the two populated sense paths using the exported KiCad elements."""

import cmath
import csv
from math import degrees, isclose, tau
import subprocess
import sys

from receiver_spice import circuit_lines, prepare, run_deck

# The sense winding is off-board. Vary one input at a time except
# for the paired JFET trials. These are assumptions pending measurements.
COMMON = {
    "nominal": {}, "low-rail": {"rail": 6}, "high-rail": {"rail": 8.4},
    "small-antenna": {"pf": 5}, "large-antenna": {"pf": 30},
    "low-L": {"uh": 0.5}, "high-L": {"uh": 2},
}
BJT = {"low-bf": {"bf": 120}, "high-bf": {"bf": 350}}
JFET = {
    "low-idss": {"idss": 24}, "high-idss": {"idss": 60},
    # Pair cutoff and IDSS so the 10 mA slope stays in the specified range.
    "low-vp": {"vp": 2, "idss": 24}, "high-vp": {"vp": 6, "idss": 60},
    "high-vp-low-rail": {"vp": 6, "idss": 60, "rail": 6},
}


def transient_check(output, ngspice, device, circuit, ac):
    # Cross-check the selected winding with the original switched transient
    # model. At 3.6 MHz the last 5 us contain exactly 18 full cycles.
    deck = [line.replace("DC 0 AC 1", "SIN(0 100u 3.6Meg)") for line in circuit]
    deck.append(".options reltol=1e-6 abstol=1e-13 vntol=1e-9")
    probes = "i(Lfront) v(field)"
    data = run_deck(output, ngspice, f"{device}-transient", deck,
                    [".control", "set noaskquit", "tran 1n 10u 0 1n", f"linearize {probes}"],
                    probes)
    window = [row for row in data if 5e-6 - 1e-13 <= row[0] < 10e-6 - 1e-13]
    if len(window) != 5000:
        raise ValueError(f"Incomplete transient for {device}")

    def component(index):
        return sum(row[index] * cmath.exp(-1j * tau * 3.6e6 * row[0]) for row in window)

    if abs(component(2)) < 1e-6:
        raise ValueError(f"Missing stimulus for {device}")
    measured = component(1) / component(2)
    expected = cmath.rect(ac[-2], ac[-1])
    # Compare complex transfer so swapped winding polarity also fails.
    if abs(measured - expected) > 0.01 * abs(measured) or abs(measured) < 1e-4:
        raise ValueError(f"{device} winding response differs, AC {expected}, transient {measured}")
    print(f"PASS {device} AC and transient agree at 3.6 MHz and 20% RV101")


def sweep(output, ngspice, netlist, device, case, step, rail=7.4, pf=15, uh=1,
          idss=36, vp=3.5, bf=255.9):
    # Q101 drives a grounded winding through R118 and closed JP105.
    # Q104 sinks current from the +VSW winding with JP105 open.
    jfet = device == "Q104"
    winding_return = "+VSW" if jfet else "0"
    refs = ["C101", "R101", "XRV101", "XU104", "XU105"]
    refs += ["XQ104", "R114", "C109"] if jfet else ["XQ101", "R102", "C102", "R118"]
    parts = circuit_lines(netlist, refs)
    for i, line in enumerate(parts):
        if line.startswith("XRV101 "):
            parts[i] += f" W={step / 20}"
        if line.startswith("XQ101 "):
            parts[i] += f" BFORWARD={bf}"
        if line.startswith("XQ104 "):
            parts[i] += f" IDSS={idss}m VP={vp}"
    if not jfet:
        parts.append("Rjp105 Net-_JP105-A_ Net-_JP105-B_ 1m")

    # U104 selected. Keep U105 and its winding for off-state loading.
    # The 1 Tohm path gives the capacitively coupled antenna a DC reference.
    circuit = [
        *parts, ".temp 25", f"Vrail +VSW 0 {rail}",
        "Vfront Cardioid_Front 0 3.3", "Vback Cardioid_Back 0 0",
        "Vfield field 0 DC 0 AC 1", f"Ca field Net-_J108-Pin_1_ {pf}p",
        "Rleak Net-_J108-Pin_1_ 0 1T",
        f"Lfront Net-_JP104-A_ winding_f {uh}u", f"Rfront winding_f {winding_return} 1",
        f"Lback Net-_JP106-A_ winding_b {uh}u", f"Rback winding_b {winding_return} 1",
    ]
    # Positive current goes from U104 toward the winding in both decks.
    # Active-region boundary is Vcb = 0 for Q101 and Vdg = |Vp| for Q104.
    output_pin = "Net-_JP105-B_" if jfet else "Net-_Q101-C_"
    # Buffer hyphenated KiCad node names for the ngspice expression parser.
    circuit += [f"Ediff diff 0 {output_pin} Net-_Q101-B_ 1",
                "Einput port 0 Net-_J108-Pin_1_ 0 1"]
    analysis = [
        ".control", "set noaskquit", "op",
        f"let margin = v(diff) - {vp if jfet else 0}",
        "let bias = i(Lfront)", "ac lin 3 3.5meg 3.7meg",
        "let dc_ma = 1e3 * op1.bias + 0 * real(frequency)",
        "let headroom = op1.margin + 0 * real(frequency)",
        "let zin = mag(v(port) / i(Vfield))",
    ]
    name = f"{device}-{case}-{step:02d}"
    ac_circuit = [line + " STATIC=1" if line.endswith(" SS_DG9422E") else line
                  for line in circuit]
    data = run_deck(output, ngspice, name, ac_circuit, analysis,
                    "dc_ma headroom zin mag(i(Lfront)) ph(i(Lfront))")
    if len(data) != 3 or any(len(row) != 6 for row in data):
        raise ValueError(f"Incomplete frequency sweep in {name}")
    if case == "nominal" and step == 4:
        transient_check(output, ngspice, device, circuit, data[1])
    for index, (hz, dc, margin, zin, gain, phase) in enumerate(data):
        if not isclose(hz, 3.5e6 + index * 1e5) or zin <= 0 or gain <= 0:
            raise ValueError(f"Invalid AC response in {name}")
        yield dict(device=device, case=case, rail_v=rail, antenna_pf=pf, coil_uh=uh,
                   bf="" if jfet else bf, idss_ma=idss if jfet else "", vp_v=vp if jfet else "",
                   wiper_pct=step * 5, hz=hz, winding_ma=dc, margin_v=margin,
                   active=margin > 0 and abs(dc) > 0.05, input_ohm=zin,
                   winding_ma_per_v=gain * 1000, phase_deg=degrees(phase))


def study():
    _, ngspice, output, netlist = prepare("sense-sim-")
    print(f"Sense comparison in {output}", flush=True)
    rows = []
    for device in ("Q101", "Q104"):
        cases = {**COMMON, **(BJT if device == "Q101" else JFET)}
        for case, settings in cases.items():
            for step in range(21):
                rows.extend(sweep(output, ngspice, netlist, device, case, step, **settings))
    with (output / "sense.csv").open("w", newline="") as report:
        writer = csv.DictWriter(report, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for device in ("Q101", "Q104"):
        nominal = [r for r in rows if r["device"] == device and r["case"] == "nominal"
                   and r["hz"] == 3.6e6 and r["active"]]
        if not nominal or any((r["winding_ma"] > 0) != (device == "Q101") for r in nominal):
            raise ValueError(f"Review {device} bias and winding return")
        gains = [r["winding_ma_per_v"] for r in nominal]
        print(f"{device} nominal at 3.6 MHz, active samples from "
              f"{nominal[0]['wiper_pct']}% to {nominal[-1]['wiper_pct']}% of RV101, "
              f"{min(gains):.2f} to {max(gains):.2f} mA/V")
    print(f"PASS {len(rows)} modeled points. Verify winding response and nulls on hardware.")


if __name__ == "__main__":
    try:
        study()
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
