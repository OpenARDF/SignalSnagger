"""Check both GNU Radio captures independently against one receiver simulation."""

import json
from math import isclose
from pathlib import Path
from statistics import mean
from struct import iter_unpack
import sys


def check(output):
    lines = (output / "rf.dat").read_text().splitlines()
    columns = lines[0].lower().split()
    rows = [list(map(float, line.split())) for line in lines[1:]]
    # The B outputs are package pin 7. Q_amped now names the divided ADC signal.
    netlist = (output / "reference.cir").read_text().splitlines()
    unscaled = [next(line for line in netlist if line.startswith(ref + " ")).split()[7]
                for ref in ("XU901", "XU302")]
    for stem, nodes in (("iq-amped", unscaled), ("iq", ["I_ADC", "Q_amped"])):
        data = output / (stem + ".cf32")
        if not data.exists():
            raise ValueError(f"Missing {data.name}")
        pairs = list(iter_unpack("<ff", data.read_bytes()))
        meta = json.loads((output / (stem + ".json")).read_text())
        if len(pairs) != len(rows) or meta["samples"] != len(rows) or meta["sample_rate_hz"] != 48000:
            raise ValueError(f"Incorrect sample count or rate in {stem}")
        for index, node in enumerate(nodes):
            col = columns.index(f"v({node.lower()})")
            offset = mean(row[col] for row in rows if 0.005 - 1e-12 <= row[0] < 0.010 - 1e-12)
            if not isclose(offset, meta["iq"[index] + "_dc_removed_v"], abs_tol=1e-10):
                raise ValueError(f"Incorrect {node} offset in {stem}")
            if any(not isclose(pair[index], row[col] - offset, abs_tol=1e-12, rel_tol=1e-6)
                   for pair, row in zip(pairs, rows)):
                raise ValueError(f"Capture does not match {node} in {stem}")
        print(f"PASS {stem} with {len(pairs)} pairs from {' and '.join(nodes)}")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
