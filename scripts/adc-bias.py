"""Compare the 0.4.1 I-channel input network with the archived DC divider."""

import json
from math import isclose, log10, sqrt
import subprocess
import sys

from receiver_spice import circuit_lines, prepare, run_deck

# These are the nominal bias parts for the study. Reject stale assumptions
# about the noise resistance, half-capacitance trial or terminal names.
BIAS = {"C227 I_amped I_ADC 2.2u", "R217 Vref I_ADC 14.7k", "R218 I_ADC 0 10.2k"}
OFFSETS = (10, 20, 50, 100, 300, 500, 800, 1000, 2000, 3000, 10000, 24000)


def study():
    _, ngspice, output, netlist = prepare("adc-bias-")
    print(f"ADC bias study in {output}")
    bias = circuit_lines(netlist, ["C227", "R217", "R218"])
    amp = circuit_lines(netlist, ["R901", "R902", "R903", "C901", "C902"])
    chip = circuit_lines(netlist, ["XU901"])[0].split()
    if (set(bias) != BIAS or chip[7:] != ["I_amped", "+5V", "SS_TS912_DUAL"]
            or chip[4:6] != ["0", "Vref"]):
        raise ValueError("Review the 0.4.1 bias fixture against the exported schematic")

    # Isolate U901B with the same nominal reference impedance as the original study.
    common = [
        "V5 +5V 0 5", "Vreference ref_ideal 0 2.5",
        "Rref_out ref_ideal Vref 0.2", "Cref_out Vref 0 100n",
        f"Xamp {chip[7]} {chip[6]} {chip[5]} +5V 0 SS_TS912_CORE", *amp,
    ]

    def sweep(name, network, impedance=False):
        probe = "I_ADC" if network else "I_amped"
        circuit = [*common, f"Vin I_OUT 0 DC 2.5 AC {0 if impedance else 1}", *network]
        if impedance:
            circuit.append(f"Itest 0 {probe} DC 0 AC 1")
        rows = run_deck(output, ngspice, name, circuit,
                        [".control", "set noaskquit", "ac lin 23996 5 24000"], f"vm({probe})")
        if len(rows) != 23996 or any(not isclose(f, n) or v <= 0
                                     for n, (f, v) in enumerate(rows, start=5)):
            raise ValueError(f"Invalid AC sweep for {name}")
        return {round(f): v for f, v in rows}

    ideal = sweep("unloaded", [])
    actual = sweep("actual", bias)
    half = sweep("half-cap", [line.replace("2.2u", "1.1u") for line in bias])
    z = sweep("adc-impedance", bias, impedance=True)
    # R918 and R919 in the archived 0.4 audio sheet at 16ff2ec.
    old = ["R918 I_amped I_ADC 62k", "R919 I_ADC 0 43k"]
    dc = sweep("dc-divider", old)
    dc_z = sweep("dc-impedance", old, impedance=True)
    stacked = sweep("both-dividers", [line.replace("I_ADC", "old_out") for line in old]
                    + [line.replace("I_amped", "old_out") for line in bias])

    # Independent resistor current noise at 300 K, filtered by the driven
    # impedance. Integrate the power spectrum on the 1 Hz grid before RMS.
    resistance = 1 / (1 / 14700 + 1 / 10200)
    old_resistance = 1 / (1 / 62000 + 1 / 43000)
    thermal = 4 * 1.380649e-23 * 300
    current_noise = sqrt(thermal / resistance)

    def rms(lo, hi):
        area = sum((z[f] ** 2 + z[f + 1] ** 2) / 2 for f in range(lo, hi))
        return current_noise * sqrt(area)

    report = {
        "rev04_dc_bias_at_2p5v_v": 2.5 * 43000 / 105000,
        "rev04_dc_divider_thevenin_ohms": old_resistance,
        "rev04_dc_divider_johnson_nv_per_root_hz_800": sqrt(thermal / old_resistance) * dc_z[800] * 1e9,
        "rev04_comparison": [{
            "hz": f, "original_dc_divider_db": 20 * log10(dc[f] / ideal[f]),
            "replacement_gain_db": 20 * log10(actual[f] / dc[f]),
            "stacked_gain_db": 20 * log10(stacked[f] / dc[f]),
        } for f in OFFSETS],
        "divider_thevenin_ohms": resistance,
        "divider_johnson_open_circuit_nv_per_root_hz": current_noise * resistance * 1e9,
        "offsets": [{
            "hz": f, "gain_delta_db": 20 * log10(actual[f] / ideal[f]),
            "half_cap_gain_delta_db": 20 * log10(half[f] / ideal[f]),
            "driven_adc_impedance_ohms": z[f],
            "added_johnson_noise_nv_per_root_hz": current_noise * z[f] * 1e9,
        } for f in OFFSETS],
        "divider_johnson_noise_700_900_uv_rms": rms(700, 900) * 1e6,
        "divider_johnson_noise_300_3000_uv_rms": rms(300, 3000) * 1e6,
        "divider_johnson_noise_5_24000_uv_rms_in_band_only": rms(5, 24000) * 1e6,
    }
    (output / "baseband-summary.json").write_text(json.dumps(report, indent=2) + "\n")
    # Regression bounds from the original small-signal sweep, not hardware limits.
    gain = 20 * log10(actual[800] / dc[800])
    if not (7.74 < gain < 7.77 and 89 < z[800] < 91 and 6 < rms(300, 3000) * 1e9 < 7):
        raise ValueError("ADC bias study differs from the nominal 0.4.1 response")
    print(f"PASS at 800 Hz, {gain:.3f} dB relative to the old divider and {z[800]:.2f} ohms")


if __name__ == "__main__":
    try:
        study()
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
