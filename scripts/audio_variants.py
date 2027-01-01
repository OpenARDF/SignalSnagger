"""Check the audio pin map and export both assembly lists from KiCad XML."""

import csv
import re
import shutil
import xml.etree.ElementTree as ET

from kicad_check import PROJECT, ROOT, check_board, run_cli

# The checked-in schematic is full I/Q. Lean substitutes two detector links
# and a second coupling capacitor on U304 for the entire second audio chain.
LEAN_ONLY = set("R323 R324 C326".split())
FULL_ONLY = set("""
R112 U302 C117 R113 C116 C121 R117 R304 R305 R306 C310 C311 R301 R302 C304
R912 R913 C903 C914 C915 U903 C913 U902 R907 C906 C908 R910 R909 C907
C909 C910 C911 R911 C912
""".split())
UNUSED = set("C214 R930 R931 R310 R311 C313 R307 R308 D301 R313 C314 R309".split())
COMMON = set("""
U102 U103 U901 R914 R915 C918 C919 C920 R916 R901 R902 R903 C901 C902
C114 C227 R217 R218 U301 U303 U304 U305 U306 R209 R315 J301 C325 C204
C301 R312 C309 R314 C327 C328 C329 C330 C331 R325 R326 R327 R328 R329
R330 R331 R332 C302 C303 C319 R303 C312 C320 C321 C322 C324 R320 R321 R322
""".split())


def check(tree):
    components = {c.get("ref"): c for c in tree.findall("components/comp")}
    pins = {f"{p.get('ref')}.{p.get('pin')}": net.get("name")
            for net in tree.findall("nets/net") for p in net}
    # Check the firmware's physical port assignments independently of the
    # net labels. A swapped pin can pass both ERC and schematic parity.
    ports = {p.get("pin"): p.get("pinfunction") for p in tree.findall("nets/net/node")
             if p.get("ref") == "U201"}
    for number, port in zip("4 6 7 9 12 13 22 23 26 48".split(),
                            "PB0 PB2 PB3 PB5 PC2 PC3 PD2 PD3 PD6 PA4".split()):
        if ports.get(number) != port:
            raise ValueError(f"Firmware expects U201.{number} on {port}")
    if "JP301" in components:
        raise ValueError("JP301 can bridge two driven outputs")
    missing = (LEAN_ONLY | FULL_ONLY | COMMON | UNUSED) - components.keys()
    if missing:
        raise ValueError(f"Missing audio parts {sorted(missing)}")
    # Check actual pins, including amplifier output isolation and PD3 coupling.
    groups = """
U102.9 R112.2 R323.1 C114.1
R323.2 U103.5 R301.1 R217.1
U901.7 C227.1 U301.13
U302.7 C304.1 U301.1 R324.1
U201.23 C304.2 R301.2 R302.1
U201.22 C227.2 R217.2 R218.1
U201.9 U301.10 U301.11 R325.1
U201.4 U301.9 R326.1
U301.14 U301.5 C309.1
U301.15 U301.3
U301.4 C903.1
U301.2 U301.12 U303.7 U903.7 R327.2 R328.1 C328.1 C329.1
U201.26 R209.1
R209.2 U305.3 R329.1
U305.1 U305.4 C301.1 C914.1
C301.2 R312.1
C309.2 R314.2
R314.1 R312.2 U303.5
U303.6 C327.1
C327.2 R303.1
C903.2 R912.1
C914.2 R913.1
R912.2 R913.2 U903.5
U903.6 C915.1
C915.2 R907.1
U304.5 C325.2 C326.2
U902.5 C912.2
J301.4 C325.1 R315.1
J301.1 C326.1 C912.1
R315.2 D201.1 D202.1 C204.1
U201.48 D202.2
U201.6 U205.15 U205.16
U201.7 U205.17
U201.13 U306.3 U202.4
U201.12 U306.4 U202.5
U306.6 U106.5 U303.2 U903.2 R330.2
U306.5 U106.4 U303.3 U903.3 R331.2
U306.7 U306.8 R332.2
U306.2 U202.1
U303.8 U903.8 U303.1 U305.5 U301.16 U102.16 R330.1 R331.1 R332.1 R327.1
J301.5 U301.6 U301.7 U301.8 U303.4 U903.4 U903.1 R324.2 R325.2 R326.2 U305.2
"""
    seen = set()
    for group in groups.strip().splitlines():
        names = {pins.get(pin) for pin in group.split()}
        if len(names) != 1 or None in names or seen & names:
            raise ValueError(f"Open or shorted audio network {group}: {names}")
        seen.update(names)
    for value, refs in {
        "49.9": "R112 R323", "47nF": "C114", "14.7k": "R217 R301",
        "10.2k": "R218 R302", "2.2uF": "C227 C304", "47uF": "C325 C912 C326 C328",
        "22k": "R312 R314 R912 R913", "1uF": "C301 C309 C327 C903 C914 C915",
        "0": "R324", "4.7k": "R325 R326 R330 R331", "200k": "R332",
    }.items():
        for ref in refs.split():
            if components[ref].findtext("value") != value:
                raise ValueError(f"Check {ref} expected {value}")
    return components


def export(tree, output):
    parts = check(tree)
    default = {ref for ref, part in parts.items() if part.find("property[@name='dnp']") is None}
    if (default & (LEAN_ONLY | UNUSED)) or (FULL_ONLY | COMMON) - default:
        raise ValueError("Default schematic population must be full I/Q")
    for name, fitted in (("full", default), ("lean", (default - FULL_ONLY) | LEAN_ONLY)):
        for pair in ({"C912", "C326"}, {"R112", "R323"}, {"U302", "R324"}):
            if len(fitted & pair) != 1:
                raise ValueError(f"Unsafe {name} assembly {pair}")
        # Include omissions explicitly so a missing row cannot imply permission
        # to install a second output capacitor. Preserve unrelated DNP choices.
        with (output / f"audio-{name}.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["Reference", "Population", "Value", "Footprint", "Manufacturer PN"])
            for ref, part in sorted(parts.items()):
                if ref in COMMON | FULL_ONLY | LEAN_ONLY | UNUSED and part.findtext("footprint"):
                    writer.writerow([ref, "FIT" if ref in fitted else "DNP", part.findtext("value"),
                                     part.findtext("footprint"),
                                     part.findtext("fields/field[@name='Manufacturer PN']")])
        print(f"{name}: verified audio assembly, {len(fitted & (COMMON | LEAN_ONLY | FULL_ONLY))} controlled parts fitted")


def lean_population(block):
    # KiCad 9 stores one top-level block per footprint or symbol unit.
    # Preserve UUIDs, nets, formatting and unrelated population options.
    # Carry the population through to the printed assembly instructions.
    if block.startswith('\t(text "Full I/Q is shown.'):
        return block.replace("Full I/Q is shown. Fit R112 and C912.",
                             "Lean mono shown. Omit R112 and C912.")
    if block.startswith('\t(text "Lean mono uses R323,'):
        return block.replace("Lean mono uses R323, R324 and C326 instead.",
                             "Fit R323, R324 and C326 on this build.")
    board = block.startswith("\t(footprint ")
    if not board and not re.match(r"\t\(symbol\s", block):
        return block
    match = re.search(r'\(property "Reference" "([^"]+)"', block)
    if not match or match[1] not in FULL_ONLY | LEAN_ONLY:
        return block
    omit = match[1] in FULL_ONLY
    if board:
        return re.sub(r"\(attr ([^)]*)\)", lambda m: "(attr " + m[1].replace(" dnp", "")
                      + (" dnp)" if omit else ")"), block, count=1)
    return re.sub(r"\(dnp (yes|no)\)", "(dnp yes)" if omit else "(dnp no)", block, count=1)


def check_footprints(project, omit):
    # Check native board DNP flags as well as the schematic-derived BOM.
    blocks = re.split(r"(?m)(?=^\t\(\w)", (project / "SignalSnagger.kicad_pcb").read_text())
    flags = {}
    for block in blocks:
        if block.startswith("\t(footprint "):
            ref = re.search(r'\(property "Reference" "([^"]+)"', block)
            attr = re.search(r"\(attr ([^)]*)\)", block)
            if ref:
                flags[ref[1]] = bool(attr and "dnp" in attr[1].split())
    for ref in LEAN_ONLY | FULL_ONLY | COMMON | UNUSED:
        if flags.get(ref) != (ref in omit or ref in UNUSED):
            raise ValueError(f"Check {project.name} board population at {ref}")


def verify_lean(folder, full):
    target = folder / "lean"
    target.mkdir(exist_ok=True)
    for path in PROJECT.iterdir():
        if path.suffix in (".kicad_sch", ".kicad_pcb"):
            blocks = re.split(r"(?m)(?=^\t\(\w)", path.read_text())
            (target / path.name).write_text("".join(map(lean_population, blocks)))
        elif path.suffix in (".kicad_pro", ".kicad_sym") or path.name.endswith("-lib-table"):
            shutil.copyfile(path, target / path.name)
        elif path.name == "spice" or path.suffix == ".pretty":
            shutil.copytree(path, target / path.name, dirs_exist_ok=True)
    if "Lean mono shown. Omit R112 and C912." not in (target / "audio.kicad_sch").read_text():
        raise ValueError("Check the assembly instructions on the lean audio drawing")
    lean = check(read_parts(target, folder / "lean.xml"))
    for ref, part in full.items():
        expected = ref in FULL_ONLY or (ref not in LEAN_ONLY and
                                         part.find("property[@name='dnp']") is not None)
        if expected != (lean[ref].find("property[@name='dnp']") is not None):
            raise ValueError(f"Lean assembly mismatch for {ref}")
    check_footprints(target, FULL_ONLY)
    check_board(True, target, target)


def read_parts(project, xml):
    run_cli("sch", "export", "netlist", "--format", "kicadxml", "-o", xml,
            project / "SignalSnagger.kicad_sch")
    return ET.parse(xml)


if __name__ == "__main__":
    folder = ROOT / "build/kicad"
    folder.mkdir(parents=True, exist_ok=True)
    tree = read_parts(PROJECT, folder / "audio.xml")
    export(tree, folder)
    check_footprints(PROJECT, LEAN_ONLY)
    verify_lean(folder, check(tree))
