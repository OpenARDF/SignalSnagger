"""LM386 gain, AVR sample hold and sense JFET transfer checks with ngspice."""

from math import isclose, sqrt
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory

LIBRARY = Path(__file__).resolve().parents[1] / "KiCad/SignalSnagger/spice/signalsnagger-stage1.lib"


def simulate(circuit):
    with TemporaryDirectory() as directory:
        deck = Path(directory) / "test.cir"
        deck.write_text(circuit)
        result = run(["ngspice", "-n", "-b", deck.name], cwd=directory,
                     capture_output=True, text=True)
        if result.returncode or result.stderr.strip():
            raise SystemExit(result.stdout + result.stderr)
        rows = (deck.parent / "samples.txt").read_text().splitlines()
        return [list(map(float, row.split())) for row in rows]


# TI's open and bypassed limits anchor the model. Both Rev 0.4.1 channels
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
.control
set wr_singlescale
ac lin 3 1k 300k
wrdata samples.txt vm(vo) vm(vb) vm(vp)
.endc
.end
"""

low, _, high = simulate(CIRCUIT.format(library=LIBRARY))

checks = {
    "open gain": isclose(low[1], 20, rel_tol=0.01),
    "bypassed gain": isclose(low[2], 200, rel_tol=0.02),
    "board gain": 50 < low[3] < 65,
    "300 kHz pole": isclose(high[1], low[1] / sqrt(2), rel_tol=0.01),
}
failed = [label for label, passed in checks.items() if not passed]
print(f"LM386 gains at 1 kHz (open, bypassed, board) {low[1:]}, open at 300 kHz {high[1]}")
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
