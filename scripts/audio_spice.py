"""Shared SignalSnagger audio fixtures for the receiver and LM386 studies."""

import cmath
import os
import subprocess
from math import sqrt, tau
import xml.etree.ElementTree as ET

from kicad_check import PROJECT, ROOT, run_cli
from audio_variants import export
from receiver_spice import circuit_lines, prepare


# KiCad exports DNP parts too. Always choose the physical output branch
# explicitly, including its actual load and the common headphone detector.
SHARED = "R209 R329 XU305 C330 XU301 R325 R326 C302 R327 R328 C328 C329".split()
CHANNELS = {
    "U304": ("Net-_C325-Pad1_", """
        C301 R312 C309 R314 XU303 C327 C303 C325 R320 C319 R303 C312 C322 C320
        XU304 R322 C324 R321 C321 R315 C204
    """),
    "U902": ("Net-_C326-Pad1_", """
        C903 R912 C914 R913 XU903 C915 C913 C912 R909 C906 R907 C910 C909
        C907 XU902 R911 C911 R910 C908
    """),
}


def prepare_audio(prefix):
    version, ngspice, output, netlist = prepare(prefix)
    path = output / "connections.xml"
    run_cli("sch", "export", "netlist", "--format", "kicadxml", "-o", path,
            PROJECT / "SignalSnagger.kicad_sch")
    export(ET.parse(path), output)
    return version, ngspice, output, netlist


def routing(netlist, devices, mode, rail, load, lean=False):
    if mode not in ("dac", "mono", "stereo") or (lean and (mode == "stereo" or devices != ["U304"])):
        raise ValueError("Unsupported assembly or audio mode")
    refs = SHARED.copy()
    for device in devices:
        refs.extend(CHANNELS[device][1].split())
    if lean:
        refs.extend(("R324", "C326"))
    parts = circuit_lines(netlist, refs)
    # Model the nominal zero-ohm park link with a finite contact resistance.
    if lean:
        parts = [part.rsplit(" ", 1)[0] + " 1m" if part.startswith("R324 ") else part
                 for part in parts]
    # The controller drives both selects continuously, even during cues.
    parts.extend([".temp 25", "V5 +5V 0 5", f"Vsw +VSW 0 {rail}",
                  f"Vpb5 Analog_Audio_Out 0 {0 if mode == 'dac' else 3.3}",
                  f"Vpb0 IQ_SEL 0 {3.3 if mode == 'stereo' else 0}"])
    for device in (CHANNELS if lean else devices):
        jack = CHANNELS[device][0]
        parts += [f"Rload{device} {jack} 0 {load}", f"E{device} hp{device} 0 {jack} 0 1"]
    return parts


def channel(netlist, device, rail, load, digital=False):
    jack = CHANNELS[device][0]
    parts = routing(netlist, [device], "dac" if digital else "stereo", rail, load)
    # Independent transfer checks drive one raw filter output through 50 ohms.
    # The receiver replay drives PD6 instead and parks both analog throws.
    for target in ("I_amped", "/Audio/Q_AUDIO", "/Processor/DAC0"):
        active = target == ("/Processor/DAC0" if digital else
                            ("I_amped" if device == "U304" else "/Audio/Q_AUDIO"))
        parts.append(f"Rsrc{len(parts)} {'audio_in' if active else '0'} {target} 50")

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

    return [
        *parts,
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

FIRMWARE = ROOT / "Software/AVR128DA48/SignalSnagger"
DAC_REFERENCE = 2.048


def build_audio_dsp(output):
    program = output / "audio-dsp"
    subprocess.run(
        [os.environ.get("CXX", "c++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
         "-pedantic", "-I", FIRMWARE / "include", ROOT / "scripts/receiver-sim-audio.cpp",
         FIRMWARE / "src/audio_path.cpp", FIRMWARE / "src/receiver_frequency.cpp",
         "-o", program], check=True,
    )
    return program


def dac_samples(program, rows, enabled, node):
    """Apply the actual signed cue and direct-path mix before the DAC hold."""
    result = subprocess.run(
        [program], input="".join(f"{code} {cue} {int(enabled)}\n" for _, code, cue in rows), check=True,
        capture_output=True, text=True,
    )
    codes = list(map(int, result.stdout.split()))
    if len(codes) != len(rows) or any(code < 0 or code > 1023 for code in codes):
        raise RuntimeError("Firmware helper returned invalid DAC codes")
    # Preserve the sample-and-hold step. A 1 ns transition approximates an
    # ideal hold independently of the analog output impedance assumption.
    points = [f"0 {codes[0] * DAC_REFERENCE / 1024:.12g}"]
    for index, code in enumerate(codes[1:], start=1):
        previous = codes[index - 1]
        if code != previous:
            time = rows[index][0]
            points += [f"{time - 1e-9:.14g} {previous * DAC_REFERENCE / 1024:.12g}",
                       f"{time:.14g} {code * DAC_REFERENCE / 1024:.12g}"]
    points.append(f"{rows[-1][0] + 1 / 48000:.14g} {codes[-1] * DAC_REFERENCE / 1024:.12g}")
    return [f"Vdac {node} 0 PWL(", *[f"+ {point}" for point in points], "+ )"], codes
