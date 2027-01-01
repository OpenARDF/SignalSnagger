"""Run KiCad's read-only design checks and verify every reported finding."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "KiCad/SignalSnagger"
KI_CAD = "9.0.4"
BASELINE = ROOT / "scripts/kicad-warnings.json"


def findings(drc, erc):
    yield from drc["violations"]
    for sheet in erc["sheets"]:
        yield from sheet["violations"]


def signature(row):
    # The report order and coordinates can change between runs.
    return "+".join(sorted(item["uuid"] for item in row["items"]))


def validate(drc, erc, baseline, release):
    if drc["unconnected_items"] or drc["schematic_parity"]:
        raise ValueError("Unconnected items or schematic parity findings")
    allowed = Counter((kind, identity) for kind, group in baseline.items()
                      for identity in group["items"])
    counts = Counter()
    for row in findings(drc, erc):
        key = row["type"], signature(row)
        if row["severity"] != "warning" or allowed[key] <= 0:
            raise ValueError(f"Unapproved KiCad finding {row}")
        allowed[key] -= 1
        counts[row["type"]] += 1
    if release and counts:
        raise ValueError(f"Release blocked by {sum(counts.values())} KiCad warnings")
    return counts


def run_cli(*args):
    mac = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
    cli = os.environ.get("KICAD_CLI") or (mac if sys.platform == "darwin"
                                         and Path(mac).is_file() else "kicad-cli")
    with TemporaryDirectory() as tmp:
        env = dict(os.environ, XDG_CACHE_HOME=tmp)
        if sys.platform == "darwin" and not env.get("FONTCONFIG_FILE"):
            # KiCad 9's bundled parser cannot read newer Homebrew aliases.
            # Only this CLI process uses native font paths and a private cache.
            config = Path(tmp) / "fonts.conf"
            config.write_text('<fontconfig><dir>/System/Library/Fonts</dir>'
                              '<dir>/Library/Fonts</dir><dir>~/Library/Fonts</dir>'
                              '<cachedir prefix="xdg">fontconfig</cachedir></fontconfig>')
            env["FONTCONFIG_FILE"] = str(config)
        result = subprocess.run([cli, *args], env=env, capture_output=True, text=True)
    if result.returncode or result.stderr.strip():
        raise RuntimeError(f"KiCad {args[0]} failed or emitted diagnostics\n"
                           f"{result.stdout}{result.stderr}")
    return result.stdout.strip()


def version():
    actual = run_cli("version")
    if actual != KI_CAD:
        raise ValueError(f"Expected KiCad {KI_CAD}, got {actual}. Set KICAD_CLI explicitly.")
    return actual


def export_netlist(path):
    run_cli("sch", "export", "netlist", "--format", "spice", "-o", path,
            PROJECT / "SignalSnagger.kicad_sch")


def check_board(release, project=PROJECT, reports=ROOT / "build/kicad"):
    version()
    reports.mkdir(parents=True, exist_ok=True)
    # A failed export must never reuse yesterday's clean report.
    def report(tool, command, extension, *extra):
        path = reports / f"{command}.json"
        path.unlink(missing_ok=True)
        print(run_cli(tool, command, "--severity-all", "--format", "json", *extra,
                      "-o", path, project / f"SignalSnagger.{extension}"))
        return json.loads(path.read_text())

    drc = report("pcb", "drc", "kicad_pcb", "--schematic-parity")
    erc = report("sch", "erc", "kicad_sch")
    baseline = json.loads(BASELINE.read_text())
    counts = validate(drc, erc, baseline, release)
    for kind, count in sorted(counts.items()):
        print(f"Temporary Development1 exception #{baseline[kind]['issue']}  {kind}  {count}")
    print(f"KiCad passed with {sum(counts.values())} known warnings")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--release", action="store_true")
    mode.add_argument("--export", type=Path)
    args = parser.parse_args()
    try:
        if args.export:
            export_netlist(args.export)
        else:
            check_board(args.release)
    except (ValueError, KeyError, OSError, RuntimeError) as error:
        sys.exit(str(error))
