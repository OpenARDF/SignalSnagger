#!/usr/bin/env python3
"""Run the first nominal SignalSnagger RF-to-headphone case in batch ngspice."""

import argparse
from array import array
import cmath
import json
from math import degrees, log10, isfinite, sqrt, tau
import os
from statistics import mean, pstdev
import subprocess
import sys

from audio_variants import FULL_ONLY
from audio_spice import channel, prepare_audio
from kicad_check import ROOT
from receiver_spice import circuit_lines, run_deck

FIRMWARE = ROOT / "Software/AVR128DA48/SignalSnagger"
SAMPLE_RATE = 48000
DURATION = 0.010
ADC_REFERENCE = 2.048
DAC_REFERENCE = 2.048
LO_HZ = 3600000
OFFSET_HZ = 800
RF_PEAK_VOLTS = 10e-6

# J105 bypasses the antenna and sense paths. U106 holds its configured
# gain code and U101 drives the recovered RF stage's bias network.
# U202 supplies ideal clocks here, so this run cannot qualify X202.
RF_REFS = """
C924 R113 C116 C919 R914 C122 XU302 XU103 C111 XT101 XU102 R109 R108
C114 C918 R112 R915 R117 C121 C920 R916 XU901 C106 R106 XQ102 XQ103 R105
C107 R103 R104 R122 R120 R121 R110 R111 XU101 XU106 C119 C126 L101
C120 C105 L102 L103 C110 R107 XU202 C311 R306 C901 R903 C902 R901 R902
C310 R304 R305 C227 R217 R218 R301 R302 C304
""".split()


def simulate(output, ngspice, name, circuit, probes, max_step):
    # Linearize at ADC instants while retaining the separate integration
    # step limit, which resolves the LO edges on the switching-level run.
    analysis = [
        f".tran {1 / SAMPLE_RATE:.16g} {DURATION} 0 {max_step}",
        ".control", "set noaskquit", "run", f"linearize {probes}",
    ]
    rows = run_deck(output, ngspice, name, circuit, analysis, probes)
    if len(rows) < round(DURATION * SAMPLE_RATE):
        raise RuntimeError(f"Incomplete waveform in {name}.dat")
    return rows


def settled_window(rows):
    # The final 5 ms spans four complete cycles of the 800 Hz beat. Exclude
    # the endpoint so the first sample of the next cycle is counted once.
    return [row for row in rows if DURATION / 2 - 1e-12 <= row[0] < DURATION - 1e-12]


def write_iq(output, stem, iq):
    settled = settled_window(iq)
    i_bias = mean(i for _, i, _ in settled)
    q_bias = mean(q for _, _, q in settled)
    # GNU Radio's complex File Source expects adjacent float32 I and Q.
    samples = array("f", (value for _, i, q in iq for value in (i - i_bias, q - q_bias)))
    if sys.byteorder != "little":
        samples.byteswap()
    (output / f"{stem}.cf32").write_bytes(samples.tobytes())
    (output / f"{stem}.json").write_text(json.dumps({
        "sample_rate_hz": SAMPLE_RATE, "center_frequency_hz": LO_HZ,
        "format": "cf32_le", "units": "V", "samples": len(iq),
        "i_dc_removed_v": i_bias, "q_dc_removed_v": q_bias,
    }, indent=2) + "\n")
    return i_bias, q_bias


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
    return ["Vdac audio_in 0 PWL(", *[f"+ {point}" for point in points], "+ )"], inputs, codes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rf-peak-uv", type=float, default=RF_PEAK_VOLTS * 1e6,
                        help="open-circuit amplitude at the 50-ohm source, in microvolts")
    # Both decks see the same two-cell battery. Specify the load per ear
    # for the primary U304 path of a full board in DAC mode.
    parser.add_argument("--rail-v", type=float, default=7.4, help="switched battery rail in volts")
    parser.add_argument("--load-ohms", type=float, default=32, help="resistive load at J301.4")
    args = parser.parse_args()
    if not 6 <= args.rail_v <= 8.4 or not 4 <= args.load_ohms <= 32:
        parser.error("expected 6–8.4 V and a 4–32 ohm load")
    if not isfinite(args.rf_peak_uv) or args.rf_peak_uv <= 0:
        parser.error("--rf-peak-uv must be positive and finite")
    rf_peak = args.rf_peak_uv * 1e-6
    version, ngspice, output, exported_lines = prepare_audio("receiver-sim-")
    print(f"Receiver simulation output: {output}", flush=True)

    program = output / "audio-dsp"
    subprocess.run(
        [os.environ.get("CXX", "c++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
         "-pedantic", "-I", FIRMWARE / "include", ROOT / "scripts/receiver-sim-audio.cpp",
         FIRMWARE / "src/audio_path.cpp", FIRMWARE / "src/receiver_frequency.cpp",
         "-o", program], check=True,
    )

    rf = [
        "V5 +5V 0 5", "V3 +3V3 0 3.3", f"Vsw +VSW 0 {args.rail_v}",
        "Ecommand rf_gain_dac 0 Net-_U106-VOUT_ 0 1",
        "Ebias rf_bias 0 Net-_J909-Pin_1_ 0 1",
        f"Vrf source 0 SIN(0 {rf_peak} {LO_HZ + OFFSET_HZ})",
        "Rsource source Net-_J105-Pin_1_ 50",
    ]
    # Preserve the detector loading when the entire Q amplifier is omitted.
    lean_refs = [ref for ref in RF_REFS if ref.lstrip("X") not in FULL_ONLY]
    lean_wave = simulate(output, ngspice, "rf-lean",
                         rf + circuit_lines(exported_lines, lean_refs + ["R323"]),
                         "v(i_adc)", "20n")
    rf.extend(circuit_lines(exported_lines, RF_REFS))
    # U302 pin 7 precedes the mirrored PD3 coupling and bias network.
    q_amp = circuit_lines(exported_lines, ["XU302"])[0].split()[7].lower()
    rf_waveform = simulate(
        output, ngspice, "rf", rf,
        f"v(i_amped) v(q_adc) v(i_adc) v(rf_gain_dac) v(rf_bias) v({q_amp})", "20n",
    )
    # Keep both captures aligned to the same RF run. Only the ADC stream
    # supplies the firmware input and existing summary measurements.
    amplified = [(t, i, q) for t, i, _, _, _, _, q in rf_waveform]
    write_iq(output, "iq-amped", amplified)
    iq = [(t, i, q) for t, _, q, i, _, _, _ in rf_waveform]
    adc_waveform = [(time, i_adc) for time, i_adc, _ in iq]
    i_bias, q_bias = write_iq(output, "iq", iq)
    settled = settled_window(iq)
    # The final 5 ms spans exactly four 800 Hz cycles, so this projection
    # extracts the desired beat from the residual switching waveform.
    phases = [cmath.exp(-1j * tau * OFFSET_HZ * time) for time, _, _ in settled]
    i_tone = 2 * sum((i - i_bias) * phase for (_, i, _), phase in zip(settled, phases)) / len(settled)
    q_tone = 2 * sum((q - q_bias) * phase for (_, _, q), phase in zip(settled, phases)) / len(settled)
    if min(abs(i_tone), abs(q_tone)) < 1e-6:
        raise RuntimeError("The expected beat is missing from I or Q")
    lean = settled_window(lean_wave)
    lean_bias = mean(row[1] for row in lean)
    lean_tone = 2 * sum((i - lean_bias) * phase for (_, i), phase in zip(lean, phases)) / len(lean)
    lean_db = 20 * log10(abs(lean_tone / i_tone))
    if abs(lean_db) > 0.3 or abs(lean_bias - i_bias) > 0.01:
        raise RuntimeError("Review the lean detector termination and ADC bias")
    dac_source, inputs, codes = adc_to_dac(program, adc_waveform)
    (output / "as-wired-codes.tsv").write_text(
        "time_s\tadc_code\tdac_code\n" + "".join(
            f"{time:.14g}\t{adc}\t{dac}\n"
            for (time, _), adc, dac in zip(adc_waveform, inputs, codes)
        )
    )
    audio = [*dac_source, *channel(exported_lines, "U304", args.rail_v, args.load_ohms, digital=True)]
    headphone = simulate(output, ngspice, "as-wired", audio, "v(jack)", "2u")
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
        "headphone_ac_power_w": ac_rms ** 2 / args.load_ohms,
    }

    summary = {
        "kicad": version,
        "schematic_revision": "0.4.11",
        "gain_dac_output_v": mean(row[4] for row in rf_waveform),
        "rf_bias_output_v": mean(row[5] for row in rf_waveform),
        "ngspice": next(line.strip() for line in subprocess.check_output(
            [ngspice, "--version"], text=True).splitlines() if "ngspice-" in line),
        "rf_hz": LO_HZ + OFFSET_HZ, "rf_open_circuit_peak_v": rf_peak,
        "rf_source_ohms": 50, "headphone_load_ohms": args.load_ohms,
        "switched_rail_v": args.rail_v, "headphone_contact": "J301.4",
        "adc_reference_v": ADC_REFERENCE, "i_adc_dc_v": i_bias, "q_adc_dc_v": q_bias,
        "lean_i_beat_peak_v": abs(lean_tone), "lean_i_relative_to_full_db": lean_db,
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
