"""Exercise the shipping LM386 surrogate with ngspice, unloaded and small-signal."""

from math import isclose, sqrt
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory

LIBRARY = Path(__file__).resolve().parents[1] / "KiCad/SignalSnagger/spice/signalsnagger-stage1.lib"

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
wrdata gains.txt vm(vo) vm(vb) vm(vp)
.endc
.end
"""

with TemporaryDirectory() as directory:
    deck = Path(directory) / "gain.cir"
    deck.write_text(CIRCUIT.format(library=LIBRARY))
    result = run(["ngspice", "-b", deck.name], cwd=directory, capture_output=True, text=True)
    if result.returncode or result.stderr.strip():
        raise SystemExit(result.stdout + result.stderr)
    low, _, high = (list(map(float, line.split())) for line in
                 (deck.parent / "gains.txt").read_text().splitlines())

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
