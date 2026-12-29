"""Common KiCad sense stage for winding and loaded antenna studies."""

from receiver_spice import circuit_lines


def amplifier(netlist, device, wiper, rail, pf, idss=36, vp=3.5, bf=255.9,
              switch="front", drive=1):
    if device not in ("Q101", "Q104") or switch not in ("front", "back", "off"):
        raise ValueError("Unknown sense configuration")
    # Q101 drives a grounded winding through R118 and closed JP105.
    # Q104 sinks current from the +VSW winding with JP105 open.
    jfet = device == "Q104"
    winding_return = "+VSW" if jfet else "0"
    refs = ["C101", "R101", "XRV101", "XU104", "XU105"]
    refs += ["XQ104", "R114", "C109"] if jfet else ["XQ101", "R102", "C102", "R118"]
    parts = circuit_lines(netlist, refs)
    for i, line in enumerate(parts):
        if line.startswith("XRV101 "):
            parts[i] += f" W={wiper}"
        if line.startswith("XQ101 "):
            parts[i] += f" BFORWARD={bf}"
        if line.startswith("XQ104 "):
            parts[i] += f" IDSS={idss}m VP={vp}"
    if not jfet:
        parts.append("Rjp105 Net-_JP105-A_ Net-_JP105-B_ 1m")

    # The 1 Tohm path gives the capacitively coupled antenna a DC reference.
    circuit = [
        *parts, ".temp 25", f"Vrail +VSW 0 {rail}",
        f"Vfront Cardioid_Front 0 {3.3 if switch == 'front' else 0}",
        f"Vback Cardioid_Back 0 {3.3 if switch == 'back' else 0}",
        f"Vfield field 0 DC 0 AC {drive}", f"Ca field Net-_J108-Pin_1_ {pf}p",
        "Rleak Net-_J108-Pin_1_ 0 1T",
    ]
    # Positive current goes from U104 toward the winding in both decks.
    # Active-region boundary is Vcb = 0 for Q101 and Vdg = |Vp| for Q104.
    output_pin = "Net-_JP105-B_" if jfet else "Net-_Q101-C_"
    # Buffer hyphenated KiCad node names for the ngspice expression parser.
    circuit += [f"Ediff diff 0 {output_pin} Net-_Q101-B_ 1",
                "Einput port 0 Net-_J108-Pin_1_ 0 1"]
    return circuit, winding_return


def static_switches(circuit):
    # The native switch can linearize as open even with a closed DC path.
    return [line + " STATIC=1" if line.endswith(" SS_DG9422E") else line
            for line in circuit]
