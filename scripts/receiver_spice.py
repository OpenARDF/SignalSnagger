"""Shared netlist selection and checked ngspice execution for receiver studies."""

from math import isfinite
from pathlib import Path
import shutil
import subprocess
from tempfile import mkdtemp

from kicad_check import PROJECT, ROOT, export_netlist, version as kicad_version


def prepare(prefix):
    # Keep decks, diagnostics and input snapshots together for each run.
    version = kicad_version()
    if not (ngspice := shutil.which("ngspice")):
        raise ValueError("Install standalone ngspice and make it available on PATH.")

    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    output = Path(mkdtemp(prefix=prefix, dir=build))
    export = output / "reference.cir"
    export_netlist(export)
    exported_lines = export.read_text(encoding="utf-8").splitlines()
    shutil.copyfile(PROJECT / "spice/signalsnagger-stage1.lib", output / "signalsnagger-stage1.lib")
    return version, ngspice, output, exported_lines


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


def run_deck(output, ngspice, name, circuit, analysis, probes):
    deck = output / f"{name}.cir"
    data = output / f"{name}.dat"
    deck.write_text(
        "\n".join([
            f"SignalSnagger {name}",
            '.include "signalsnagger-stage1.lib"',
            *circuit,
            *analysis,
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
    if not rows or not all(all(isfinite(value) for value in row) for row in rows):
        raise RuntimeError(f"Incomplete or invalid waveform in {data}")
    return rows
