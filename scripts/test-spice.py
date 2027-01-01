"""LM386 gain, AVR sample hold and sense JFET transfer checks with ngspice."""

from math import isclose, log10, sqrt
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory

from audio_spice import tone

LIBRARY = Path(__file__).resolve().parents[1] / "KiCad/SignalSnagger/spice/signalsnagger-stage1.lib"


def simulate(circuit):
    with TemporaryDirectory() as directory:
        deck = Path(directory) / "test.cir"
        deck.write_text(circuit)
        result = run(["ngspice", "-n", "-b", deck.name], cwd=directory,
                     capture_output=True, text=True)
        if (result.returncode or result.stderr.strip()
                or any(msg in result.stdout.lower() for msg in ("error:", "warning:", "aborted"))):
            raise SystemExit(result.stdout + result.stderr)
        rows = (deck.parent / "samples.txt").read_text().splitlines()
        return [list(map(float, row.split())) for row in rows]


# TI's open and bypassed limits anchor the model. Both board channels
# also use a series 1 uF / 470 ohm path from pin 1 to ground, with pin 8 open.
CIRCUIT = """SignalSnagger LM386 regression
.include "{library}"
Vcc vcc 0 6
Vin in 0 DC 0 AC 1
Xopen a 0 in 0 vo vcc b c SS_LM386_1
Xbypass d 0 in 0 vb vcc e f SS_LM386_1
Cgain d f 10u
Xboard g 0 in 0 vp vcc h i SS_LM386_1
Cboard g j 1u
Rboard j 0 470
Xloaded k 0 in 0 vl vcc l m SS_LM386_1
Cout vl load 1000u
Rl load 0 8
.control
set wr_singlescale
ac lin 1000 1k 1meg
wrdata samples.txt vm(vo) vm(vb) vm(vp) vm(load)
.endc
.end
"""

response = {round(hz): (vo, vb, vp, vl)
            for hz, vo, vb, vp, vl in simulate(CIRCUIT.format(library=LIBRARY))}
opened, bypassed, board, loaded = response[1000]
high = response[300000][0]
bypass_db = 20 * log10(response[100000][1])
top_db = [20 * log10(g) for g in response[1000000][:2]]

checks = {
    "open gain": isclose(opened, 20, rel_tol=0.01),
    "bypassed gain": isclose(bypassed, 200, rel_tol=0.02),
    "board gain": isclose(board, 58.4, rel_tol=0.02),
    "8 ohm gain": isclose(loaded, 20, rel_tol=0.04),
    "300 kHz bandwidth": isclose(high, opened / sqrt(2), rel_tol=0.01),
    # Approximate readings from TI SNAS545D Fig. 6-4, not guaranteed limits.
    "bypassed at 100 kHz": 37 < bypass_db < 41,
    "high frequency convergence": all(10 < db < 16 for db in top_db),
}
print(f"LM386 1 kHz (open, bypassed, board, 8 ohm) {response[1000]}, open at 300 kHz {high}")
print(f"Bypassed at 100 kHz {bypass_db:.2f} dB, 1 MHz gains {top_db} dB")

# Exercise actual nonlinear transients near TI's 125 mW and 10% THD points.
for drive, label in [(0.072, "clean"), (0.135, "clipped")]:
    wave = simulate(f"""LM386 6 V, 8 ohm test
.include "{LIBRARY}"
Vcc rail 0 6
Vin in 0 SIN(0 {drive} 1k)
Xamp a 0 in 0 out rail b c SS_LM386_1
Cout out load 1000u
Rl load 0 8
.control
set wr_singlescale
tran 2u 40m 0 2u
linearize v(load) v(out) i(Vcc)
wrdata samples.txt v(load) v(out) i(Vcc)
.endc
.end
""")
    if len(wave) != 20001 or not isclose(wave[-1][0], 0.040):
        raise SystemExit("Incomplete LM386 transient")
    checks[f"{label} bias"] = (isclose(wave[0][2], 3, abs_tol=0.01)
                               and isclose(-wave[0][3], 0.004, rel_tol=0.02))
    rms, thd = tone([row[1] for row in wave[-2001:-1]])
    power = rms**2 * (1 + thd**2) / 8
    print(f"LM386 {label} {power*1000:.1f} mW, THD {thd*100:.3f}%")
    checks[label] = (0.12 < power < 0.13 and 0.001 < thd < 0.003 if label == "clean"
                     else 0.29 < power < 0.36 and 0.08 < thd < 0.12)

failed = [label for label, passed in checks.items() if not passed]
if failed:
    raise SystemExit("FAIL " + ", ".join(failed))

# The step is between apertures. No change should appear until the next sample.
pins = " ".join({22: "adc", 26: "dac"}.get(n, "0") for n in range(1, 49))
circuit = f"""AVR passthrough code hold
.include "{LIBRARY}"
Vin adc 0 PWL(0 2.502444 30u 2.502444 31u 4.0)
Xavr {pins} SS_AVR128DA48_PASS_44K1
.control
tran 50n 66u
wrdata samples.txt v(dac)
.endc
.end
"""

samples = simulate(circuit)
for begin, end, code in [(1, 22, 512), (23, 45, 512), (46, 66, 818)]:
    codes = [v * 1023 / 5 for t, v in samples if begin <= t * 1e6 <= end]
    if not codes or any(abs(value - code) > 0.001 for value in codes):
        raise SystemExit(f"FAIL expected code {code} throughout {begin}–{end} us, "
                         f"observed {min(codes, default=None)} to {max(codes, default=None)}")
print("PASS AVR DAC code held between samples")

# Exercise the JFET at onsemi's IDSS and forward transfer admittance
# test points. A swapped gate and source can still yield a converged deck.
circuit = f"""Q104 DC transfer at VDS = 10 V
.include "{LIBRARY}"
Vds d 0 10
Vgs g 0 0
Xfet d g 0 SS_SMMBFJ310LT3G
.control
dc Vgs -4 0 0.01
let idrain = -i(Vds)
wrdata samples.txt idrain
.endc
.end
"""
transfer = simulate(circuit)
gate, idss = transfer[-1]
if not isclose(gate, 0, abs_tol=1e-9) or not 0.024 <= idss <= 0.060:
    raise SystemExit(f"FAIL Q104 IDSS {idss}")
for (v1, i1), (v2, i2) in zip(transfer, transfer[1:]):
    if i1 <= 0.010 < i2:
        gm = (i2 - i1) / (v2 - v1)
        if not 0.008 <= gm <= 0.018:
            raise SystemExit(f"FAIL Q104 transconductance {gm}")
        print(f"PASS Q104 IDSS {idss * 1000:.2f} mA, slope at 10 mA {gm * 1000:.2f} mS")
        break
else:
    raise SystemExit("FAIL Q104 sweep missed 10 mA")
