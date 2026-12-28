#!/usr/bin/env python3
"""Run the first nominal SignalSnagger RF-to-headphone case in batch ngspice."""

import argparse
from array import array
import cmath
import json
from math import degrees, isfinite, sqrt, tau
import os
from pathlib import Path
import shutil
from statistics import mean, pstdev
import subprocess
import sys
from tempfile import mkdtemp

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "KiCad/SignalSnagger"
FIRMWARE = ROOT / "Software/AVR128DA48/SignalSnagger"
KI_CAD = "9.0.4"
SAMPLE_RATE = 48000
DURATION = 0.010
ADC_REFERENCE = 2.048
DAC_REFERENCE = 2.048
HEADPHONE_OHMS = 32
LO_HZ = 3600000
OFFSET_HZ = 800
RF_PEAK_VOLTS = 10e-6

# J105 bypasses the antenna and sense paths. U106 holds its configured
# gain code and U101 drives the recovered RF stage's bias network.
RF_REFS = """
C924 R113 C116 C919 R914 C122 XU302 XU103 C111 XT101 XU102 R109 R108
C114 C918 R112 R915 R117 C121 C920 R916 XU901 C106 R106 XQ102 XQ103 R105
C107 R103 R104 R122 R120 R121 R110 R111 XU101 XU106 C119 C126 L101
C120 C105 L102 L103 C110 R107 XU202 C311 R306 C901 R903 C902 R901 R902
R930 R931 R310 R311 C310 R304 R305 C227 R217 R218 R301 R302 C304
C313 R307 XD301 R308 R313 C314 R309
""".split()

# The separated DAC-to-U304 simulation selects the digital audio path.
# U303 is fixed at midscale and the U301 analog Q feed is off.
AUDIO_REFS = """
R209 C301 R312 XU303 C325 R320 C319 R303 C312 C322 C320 XU304 R322 C324
R321 C321 R315 C204
""".split()


def circuit_lines(exported_lines, references):
    required = set(references)
    selected = {}
    for line in exported_lines:
        parts = line.split()
        if parts and parts[0].upper() in required:
            reference = parts[0].upper()
            if reference in selected:
                raise ValueError(f"Duplicate SPICE element {reference}")
            selected[reference] = " ".join(
                "0" if token.upper() in {"GND", "GNDD"} else token for token in parts
            )
    if missing := required - selected.keys():
        raise ValueError(f"Missing SPICE elements: {', '.join(sorted(missing))}")
    return list(selected.values())


def simulate(output, ngspice, name, circuit, probes, max_step):
    # Linearize at ADC instants while retaining the separate integration
    # step limit, which resolves the LO edges on the switching-level run.
    deck = output / f"{name}.cir"
    data = output / f"{name}.dat"
    deck.write_text(
        "\n".join([
            f"SignalSnagger {name}",
            '.include "signalsnagger-stage1.lib"',
            *circuit,
            f".tran {1 / SAMPLE_RATE:.16g} {DURATION} 0 {max_step}",
            ".control", "set noaskquit", "run", f"linearize {probes}",
            "set wr_singlescale", "set wr_vecnames", "set numdgt=15",
            f"wrdata {data.name} {probes}", "quit", ".endc", ".end", "",
        ]),
        encoding="utf-8",
    )
    log_path = output / f"{name}.log"
    with log_path.open("wb") as log:
        subprocess.run([ngspice, "-n", "-b", deck.name], cwd=output,
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    # A failed analysis can still exit via the deck's quit command.
    diagnostic = log_path.read_text(errors="replace").lower()
    if not data.exists() or any(word in diagnostic for word in ("error:", "aborted", "warning:")):
        raise RuntimeError(f"ngspice failed or emitted a diagnostic, see {log_path}")
    rows = [tuple(map(float, line.split())) for line in data.read_text().splitlines()[1:]]
    if len(rows) < round(DURATION * SAMPLE_RATE) or not all(
        all(isfinite(value) for value in row) for row in rows
    ):
        raise RuntimeError(f"Incomplete or invalid waveform in {data}")
    return rows


def settled_window(rows):
    # The final 5 ms spans four complete cycles of the 800 Hz beat. Exclude
    # the endpoint so the first sample of the next cycle is counted once.
    return [row for row in rows if DURATION / 2 - 1e-12 <= row[0] < DURATION - 1e-12]


def adc_to_dac(program, rows):
    inputs = [min(4095, max(0, int(voltage * 4096 / ADC_REFERENCE)))
              for _, voltage in rows]
    result = subprocess.run(
        [program], input="".join(f"{code}\n" for code in inputs), check=True,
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
    points.append(f"{DURATION + 1 / SAMPLE_RATE:.14g} {codes[-1] * DAC_REFERENCE / 1024:.12g}")
    return ["Vdac dac_ideal 0 PWL(", *[f"+ {point}" for point in points], "+ )"], inputs, codes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rf-peak-uv", type=float, default=RF_PEAK_VOLTS * 1e6,
                        help="open-circuit amplitude at the 50-ohm source, in microvolts")
    args = parser.parse_args()
    if not isfinite(args.rf_peak_uv) or args.rf_peak_uv <= 0:
        parser.error("--rf-peak-uv must be positive and finite")
    rf_peak = args.rf_peak_uv * 1e-6
    cli = os.environ.get("KICAD_CLI") or (
        "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
        if sys.platform == "darwin" else "kicad-cli"
    )
    version = subprocess.check_output([cli, "version"], text=True).strip()
    if version != KI_CAD:
        raise ValueError(f"Expected KiCad {KI_CAD}, got {version}. Set KICAD_CLI explicitly.")
    if not (ngspice := shutil.which("ngspice")):
        raise ValueError("Install standalone ngspice and make it available on PATH.")

    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    output = Path(mkdtemp(prefix="receiver-sim-", dir=build))
    print(f"Receiver simulation output: {output}", flush=True)
    # Keep native exporter diagnostics visible as evidence while applying the
    # same narrow Fontconfig waiver as the repository's spice-check.
    export = output / "reference.cir"
    result = subprocess.run(
        [cli, "sch", "export", "netlist", "--format", "spice", "-o", export,
         PROJECT / "SignalSnagger.kicad_sch"],
        capture_output=True, text=True, check=True,
    )
    (output / "export.log").write_text(result.stderr, encoding="utf-8")
    if any(line and not line.startswith("Fontconfig warning:")
           for line in result.stderr.splitlines()):
        raise RuntimeError(f"KiCad export emitted a diagnostic, see {output / 'export.log'}")
    exported_lines = export.read_text(encoding="utf-8").splitlines()
    shutil.copyfile(PROJECT / "spice/signalsnagger-stage1.lib", output / "signalsnagger-stage1.lib")

    program = output / "audio-dsp"
    subprocess.run(
        [os.environ.get("CXX", "c++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
         "-pedantic", "-I", FIRMWARE / "include", ROOT / "scripts/receiver-sim-audio.cpp",
         FIRMWARE / "src/audio_path.cpp", FIRMWARE / "src/receiver_frequency.cpp",
         "-o", program], check=True,
    )

    rf = [
        "V5 +5V 0 5", "V3 +3V3 0 3.3", "Vsw +VSW 0 4",
        "Ecommand rf_gain_dac 0 Net-_U106-VOUT_ 0 1",
        "Ebias rf_bias 0 Net-_J909-Pin_1_ 0 1",
        f"Vrf source 0 SIN(0 {rf_peak} {LO_HZ + OFFSET_HZ})",
        "Rsource source Net-_J105-Pin_1_ 50",
        *circuit_lines(exported_lines, RF_REFS),
    ]
    rf_waveform = simulate(
        output, ngspice, "rf", rf,
        "v(i_amped) v(q_amped) v(i_adc) v(rf_gain_dac) v(rf_bias)", "20n",
    )
    # Save complex voltages at the actual I and Q ADC inputs. Only I
    # feeds the current firmware audio path. Q retains its DC divider.
    iq = [(time, i_adc, q) for time, _, q, i_adc, _, _ in rf_waveform]
    adc_waveform = [(time, i_adc) for time, i_adc, _ in iq]
    settled = settled_window(iq)
    i_bias = mean(i for _, i, _ in settled)
    q_bias = mean(q for _, _, q in settled)
    # The final 5 ms spans exactly four 800 Hz cycles, so this projection
    # extracts the desired beat from the residual switching waveform.
    phases = [cmath.exp(-1j * tau * OFFSET_HZ * time) for time, _, _ in settled]
    i_tone = 2 * sum((i - i_bias) * phase for (_, i, _), phase in zip(settled, phases)) / len(settled)
    q_tone = 2 * sum((q - q_bias) * phase for (_, _, q), phase in zip(settled, phases)) / len(settled)
    if min(abs(i_tone), abs(q_tone)) < 1e-6:
        raise RuntimeError("The expected beat is missing from I or Q")
    # GNU Radio's complex File Source expects adjacent float32 I and Q.
    samples = array("f", (value for _, i, q in iq for value in (i - i_bias, q - q_bias)))
    if sys.byteorder != "little":
        samples.byteswap()
    (output / "iq.cf32").write_bytes(samples.tobytes())
    (output / "iq.json").write_text(json.dumps({
        "sample_rate_hz": SAMPLE_RATE, "center_frequency_hz": LO_HZ,
        "format": "cf32_le", "units": "V", "samples": len(iq),
        "i_dc_removed_v": i_bias, "q_dc_removed_v": q_bias,
    }, indent=2) + "\n")

    dac_source, inputs, codes = adc_to_dac(program, adc_waveform)
    (output / "as-wired-codes.tsv").write_text(
        "time_s\tadc_code\tdac_code\n" + "".join(
            f"{time:.14g}\t{adc}\t{dac}\n"
            for (time, _), adc, dac in zip(adc_waveform, inputs, codes)
        )
    )
    audio = [
        *dac_source, "Rdac dac_ideal /Processor/DAC0 50", "Vsw +VSW 0 4",
        f"Rheadphone Headphone 0 {HEADPHONE_OHMS}",
        *circuit_lines(exported_lines, AUDIO_REFS),
    ]
    headphone = simulate(output, ngspice, "as-wired", audio, "v(headphone)", "2u")
    headphone_settled = settled_window(headphone)
    ac_rms = pstdev(voltage for _, voltage in headphone_settled)
    headphone_tone = sqrt(2) * abs(sum(
        voltage * cmath.exp(-1j * tau * OFFSET_HZ * time)
        for time, voltage in headphone_settled
    )) / len(headphone_settled)
    as_wired = {
        "adc_input_dc_v": i_bias,
        "adc_samples": len(inputs),
        "adc_rail_samples": sum(code in (0, 4095) for code in inputs),
        "adc_min_code": min(inputs), "adc_max_code": max(inputs),
        "headphone_ac_rms_v": ac_rms,
        "headphone_beat_rms_v": headphone_tone,
        "headphone_ac_power_w": ac_rms ** 2 / HEADPHONE_OHMS,
    }

    summary = {
        "kicad": version,
        "schematic_revision": "0.4.1",
        "gain_dac_output_v": mean(row[4] for row in rf_waveform),
        "rf_bias_output_v": mean(row[5] for row in rf_waveform),
        "ngspice": next(line.strip() for line in subprocess.check_output(
            [ngspice, "--version"], text=True).splitlines() if "ngspice-" in line),
        "rf_hz": LO_HZ + OFFSET_HZ, "rf_open_circuit_peak_v": rf_peak,
        "rf_source_ohms": 50, "headphone_load_ohms": HEADPHONE_OHMS,
        "adc_reference_v": ADC_REFERENCE, "i_adc_dc_v": i_bias, "q_adc_dc_v": q_bias,
        "i_amped_dc_v": mean(row[1] for row in rf_waveform),
        "i_beat_peak_v": abs(i_tone), "q_beat_peak_v": abs(q_tone),
        "q_phase_relative_to_i_deg": degrees(cmath.phase(q_tone / i_tone)),
        "cases": {"as-wired": as_wired},
    }
    report = json.dumps(summary, indent=2) + "\n"
    (output / "summary.json").write_text(report, encoding="utf-8")
    print(report)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
