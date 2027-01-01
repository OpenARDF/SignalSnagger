"""Check both loaded LM386 channels from the current KiCad netlist."""

import argparse
import csv
from math import degrees, isclose, log, log10, sqrt, tau
import subprocess
import sys

from audio_spice import CHANNELS, channel, prepare_audio, tone
from receiver_spice import run_deck


def audio_band_reference(device, load, hz):
    """Independent 0.4.11 AC check, omitting the amplifier's two HF poles."""
    def parallel(a, b):
        return a * b / (a + b)

    s = 1j * tau * hz
    # Fix the expected passive values here so a missing or misconnected
    # part in the exported deck cannot change both sides of the check.
    primary = device == "U304"
    # Selected analog leg sees one switch for I and two for Q. The
    # buffered, centered DAC is the other input to the passive summer.
    coupling = 1 / (s * 1e-6)
    series = 50 + (2 if primary else 4) + 22000 + coupling
    pin3 = parallel(50000, 1 / (s * 10e-9))
    wiper = 100 + coupling + 10000 + pin3
    mid = parallel(5000, 1 / (s * 47.1e-6))
    tap = parallel(25000 + mid, wiper)
    mixer = parallel(22005 + coupling, 25000 + tap)
    atten = mixer / (series + mixer) * tap / (25000 + tap) * pin3 / wiper
    # 470 ohms + 1 uF shunts 1350 ohms. The degeneration resistance
    # seen by the capacitor is 470 + (150 || 1350) = 605 ohms.
    gain = 20 * (1 + s * 1e-6 * 1820) / (1 + s * 1e-6 * 605)
    jack = parallel(load, 10 + 1 / (s * 10e-9)) if primary else load
    coupled = jack + 1 / (s * 47e-6)
    pin5 = parallel(coupled, 10 + 1 / (s * 100e-9))
    return abs(atten * gain * pin5 / (pin5 + 0.1) * jack / coupled)


def passband(response):
    """Interpolate the two half-power crossings around the maximum in log Hz."""
    peak = max(range(len(response)), key=lambda i: response[i][1])
    target = response[peak][1] / sqrt(2)

    def crossing(step):
        i = peak
        while 0 <= i + step < len(response):
            f, a = response[i][:2]
            g, b = response[i + step][:2]
            if b < target:
                return f * (g / f) ** (log(target / a) / log(b / a))
            i += step
        raise ValueError("Missing half-power crossing")

    return crossing(-1), crossing(1)


def measure(output, ngspice, netlist, device, rail, load):
    name = f"{device}-{rail:g}V-{load}ohm"
    parts = channel(netlist, device, rail, load)
    sweep = run_deck(
        output, ngspice, name + "-ac", [*parts, "Vin audio_in 0 DC 0 AC 1"],
        [".control", "op", "ac dec 80 10 1meg",
         "let bias = op1.v(pin5) + 0*real(frequency)",
         "let supply = op1.v(pin6) + 0*real(frequency)"],
        "mag(v(jack)) ph(v(jack)) mag(v(pin5)/v(pin3)) mag(v(jack)/v(pin3)) bias supply",
    )
    if len(sweep) != 401 or any(len(row) != 7 or not isclose(row[0], 10**(1 + i/80))
                                for i, row in enumerate(sweep)):
        raise ValueError(f"Incomplete AC sweep in {name}")
    hz, transfer, phase, gain, loaded, bias, supply = sweep[160]
    low, high = passband(sweep)
    if not (isclose(hz, 1000) and 57 < gain < 60 and low < hz < high
            and 0.02 < rail - supply < 0.07 and isclose(bias, supply/2, abs_tol=0.005)):
        raise ValueError(f"Review {name} gain, response or bias: {sweep[160]}")
    # The approximation begins to diverge near the upper audio limit.
    error_db = max(abs(20 * log10(v / audio_band_reference(device, load, f)))
                   for f, v, *_ in sweep if 20 <= f <= 20000)
    if error_db > 0.12:
        raise ValueError(f"{name} disagrees with the passive network by {error_db:.3f} dB")

    # Keep a 10 mV RMS sine phase-continuous across a 10-cycle overload.
    # The windows exclude onset transients and the duplicated final sample.
    quiet = 0.010 * sqrt(2)
    drive = [
        f"Vlevel level 0 PWL(0 {quiet} 20m {quiet} 20.000001m 0.9 30m 0.9 30.000001m {quiet})",
        "Bsignal audio_in 0 V={V(level)*sin(2*pi*1000*time)}",
    ]
    probes = "v(jack) v(pin5) v(pin6)"
    wave = run_deck(output, ngspice, name + "-burst", [*parts, *drive],
                    [".control", "tran 2u 60m 0 2u", f"linearize {probes}"], probes)
    if len(wave) != 30001 or any(len(r) != 4 or abs(r[0] - i * 2e-6) > 1e-10
                                  for i, r in enumerate(wave)):
        raise ValueError(f"Incomplete transient in {name}")
    if any(not 0 < pin5 < pin6 for _, _, pin5, pin6 in wave):
        raise ValueError(f"{name} output exceeded a supply rail")

    def window(end_ms):
        return tone([row[1] for row in wave[(end_ms - 4) * 500:end_ms * 500]])

    clean, thd = window(20)
    clipped, clip_thd = window(30)
    recovered, _ = window(60)
    compression = clipped / clean * quiet / 0.9
    if not (isclose(clean, transfer * 0.010, rel_tol=0.01) and thd < 0.01
            and compression < 0.98 and clip_thd > 0.01
            and isclose(recovered, clean, rel_tol=0.01)):
        raise ValueError(f"Review {name} burst: {clean}, {thd}, {compression}, {clip_thd}, {recovered}")

    return dict(device=device, rail_v=rail, load_ohm=load, pin6_v=supply, pin5_dc_v=bias,
                pin5_per_pin3_1k=gain, jack_per_pin3_1k=loaded, jack_per_source_1k=transfer,
                phase_deg_1k=degrees(phase), low_hz=low, high_hz=high,
                max_error_db=error_db, clean_fundamental_rms_v=clean, clean_thd_pct=100 * thd,
                burst_fundamental_rms_v=clipped, burst_thd_pct=100 * clip_thd,
                burst_pin6_min_v=min(r[3] for r in wave), recovered_fundamental_rms_v=recovered)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nominal", action="store_true", help="only 7.4 V into 32 ohms")
    args = parser.parse_args()
    _, ngspice, output, netlist = prepare_audio("audio-sim-")
    print(f"LM386 decks and data: {output}", flush=True)
    cases = [(7.4, 32)] if args.nominal else [
        (rail, load) for rail in (6, 7.4, 8.4) for load in (4, 8, 16, 32)
    ]
    rows = []
    for device in CHANNELS:
        for rail, load in cases:
            row = measure(output, ngspice, netlist, device, rail, load)
            rows.append(row)
            print(f"{device} {rail:g} V {load} ohm: {row['jack_per_source_1k']:.3f} V/V "
                  f"at 1 kHz, {row['low_hz']:.1f} to {row['high_hz']:.1f} Hz")
    with (output / "summary.csv").open("w", newline="") as report:
        writer = csv.DictWriter(report, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
