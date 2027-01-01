"""Shared SignalSnagger audio fixtures for the receiver and LM386 studies."""

import cmath
from math import sqrt, tau
import xml.etree.ElementTree as ET

from kicad_check import PROJECT, run_cli
from receiver_spice import circuit_lines, prepare


# JP301 open. U304 selects DAC audio with the U301 Q feed off. U902
# takes I_amped through C903. Both digital pots use their default tap 64.
CHANNELS = {
    "U304": ("Net-_JP301-A_", "/Processor/DAC0", """
        R209 C301 R312 XU303 C325 R320 C319 R303 C312 C322 C320 XU304
        R322 C324 R321 C321 R315 C204
    """),
    "U902": ("Net-_JP301-B_", "I_amped", """
        C903 XU903 C912 R909 C906 R907 C910 C909 C907 XU902 R911 C911
        R910 C908
    """),
}


def prepare_audio(prefix):
    version, ngspice, output, netlist = prepare(prefix)
    # The SPICE export leaves J301 and JP301 as pinless placeholders.
    # Check the electrical export before attaching independent loads.
    path = output / "connections.xml"
    run_cli("sch", "export", "netlist", "--format", "kicadxml", "-o", path,
            PROJECT / "SignalSnagger.kicad_sch")
    check_jack(ET.parse(path))
    return version, ngspice, output, netlist


def check_jack(tree):
    pins = {f"{n.get('ref')}.{n.get('pin')}": net.get("name")
            for net in tree.findall("nets/net") for n in net.findall("node")}
    expected = {
        "Net-(JP301-A)": ("C325.1", "JP301.1", "J301.4", "R315.1"),
        "Net-(JP301-B)": ("C912.1", "JP301.2", "J301.1"),
        "GND": ("J301.5",),
        "Headphone": ("R315.2", "C204.1"),
    }
    if (tree.findtext("components/comp[@ref='JP301']/value") != "SolderJumper_2_Open"
            or any(pins.get(pin) != net for net, group in expected.items() for pin in group)):
        raise ValueError("Review J301 contacts, JP301 and the headphone detector path")


def channel(netlist, device, rail, load):
    jack, source, refs = CHANNELS[device]
    parts = circuit_lines(netlist, refs.split())
    nodes = {line.split()[0].upper(): line.split()[1:] for line in parts}
    gain, negative, positive, ground, out, supply, bypass, other, model = nodes["X" + device]
    coupling, boost, resistor, decoupler = (
        ("C325", "C321", "R321", "C312") if device == "U304"
        else ("C912", "C908", "R910", "C910")
    )
    # Detect a stale fixture if either schematic changes the gain pins,
    # bypass capacitor or coupling path. Component values come from KiCad.
    if (model != "SS_LM386_1" or negative != "0" or ground != "0"
            or not other.startswith("unconnected-")
            or set(nodes[coupling][:2]) != {jack, out}
            or set(nodes[decoupler][:2]) != {"0", bypass}
            or gain != nodes[boost][0] or nodes[boost][1] in (gain, "0")
            or set(nodes[resistor][:2]) != {nodes[boost][1], "0"}):
        raise ValueError(f"Review {device} pin mapping and audio network")

    # The net named Headphone is the detector branch after R315. J301
    # contacts 4 and 1 are on the capacitor sides of JP301, returned to 5.
    return [
        *parts, ".temp 25", "V5 +5V 0 5", f"Vsw +VSW 0 {rail}",
        f"Rsource audio_in {source} 50", f"Rheadphone {jack} 0 {load}",
        # Buffer hyphenated net names for ngspice control expressions.
        f"Ejack jack 0 {jack} 0 1", f"Epin3 pin3 0 {positive} 0 1",
        f"Epin5 pin5 0 {out} 0 1", f"Epin6 pin6 0 {supply} 0 1",
    ]


def tone(samples, period=500):
    """Fundamental RMS and THD (harmonics 2–10) on whole uniform cycles."""
    if not samples or len(samples) % period:
        raise ValueError("Expected a whole number of tone cycles")
    rms = [sqrt(2) * abs(sum(v * cmath.exp(-1j * tau * h * i / period)
                             for i, v in enumerate(samples))) / len(samples)
           for h in range(1, 11)]
    if rms[0] <= 1e-12:
        raise ValueError("Missing fundamental")
    return rms[0], sqrt(sum(v*v for v in rms[1:])) / rms[0]
