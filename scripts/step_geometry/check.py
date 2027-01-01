"""Check the R2 exchange set or stage a rebuild in a separate scratch directory."""

# FreeCAD must initialize its application before the native Part modules load.
import FreeCAD as App  # isort: skip
import Part  # isort: skip
import MeshPart  # isort: skip

import argparse
import ast
import csv
import shutil
from pathlib import Path as P

import numpy as np
from scipy.spatial import cKDTree

if not __debug__:
    raise RuntimeError("Validation requires Python assertions")
r = P(__file__).resolve().parents[2] / "FreeCAD/rod-antenna/X1C-R1/SignalSnagger-X1C-R1"
with (r / "Print-register.csv").open(encoding="utf-8-sig") as register:
    rows = list(csv.DictReader(register))


V = App.Vector
root = r.parent.parent
funnel = (
    root / "studies/Layout-B/Funnel-backup/SignalSnagger-7p5in-Threaded-Funnel.FCStd"
)
ref = r / "10-Reference-only"
parts = {
    row["individual_STEP"].split("/")[-1][:3]: row
    for row in rows
    if row["individual_STEP"].endswith(".step")
}
cuts = {
    "A01": "Part001",
    "A02": "Part006",
    "A10": "Part001",
    "A11": "Part",
    "A12": "Part",
    "A13": "Part003",
    "A16": "Part",
    "A17": "Part003",
    "A18": "Part",
    "A19": "AntennaLid",
    "A20": "Part003",
    "A21": "Part001",
    "A22": "Part",
    "A23": "Part",
    "A24": "AntennaLid",
    "A25": "Part",
    "A26": "Part003",
}


def bounds(s):
    b = s.optimalBoundingBox(False, False)
    return (b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax)


def load(path):
    doc = App.openDocument(str(path.resolve()))
    doc.recompute()
    assert not any(not obj.isValid() for obj in doc.Objects), path
    shapes = {
        o.Name: o.Shape.copy() for o in doc.Objects if o.isDerivedFrom("Part::Feature")
    }
    App.closeDocument(doc.Name)
    return shapes


def sources():
    model = load(ref / "SignalSnagger-7p5in-Threaded-Cup.FCStd")
    sample = load(ref / "SignalSnagger-Cup-Fit-Sample.FCStd")
    # The model also holds the electronics used as clearance references.
    model["sample"], model["locator"] = sample["Panel"], sample["Locator"]
    model["dialS"] = load(ref / "SignalSnagger-7p5in-Smooth-Cup.FCStd")["Part007"]
    # The removable 0.20 mm film is present only on the two web variants.
    film = Part.makeCylinder(5.2, 0.2, V(0, 36.94, 8.2332))
    model["web"] = model["sample"].fuse(film)
    model["printweb"] = model["Part003"].fuse(film)
    result = {}
    for key, row in parts.items():
        tag = row["source_in_model_or_cut_bounds_mm"]
        if key in cuts:
            x, u, y, v, z, w = ast.literal_eval(tag.removeprefix("Cut at "))
            tool = Part.makeBox(u - x, v - y, w - z, V(x, y, z))
            result[key] = model[cuts[key]].common(tool)
        else:
            result[key] = model[tag]
    result["F03"] = load(funnel)["Part003"]
    return model, result


def oriented(key, shape):
    """Apply the bed face from the R1 register and center the part on Z = 0."""
    s = shape.copy()
    if key in [
        "A01",
        "A03",
        "A04",
        "A06",
        "A10",
        "A13",
        "A17",
        "A19",
        "A20",
        "A21",
        "A24",
        "A26",
        "B01",
        "C02",
        "C03",
        "C04",
        "C05",
        "F03",
    ]:
        s.rotate(V(), V(1, 0, 0), 180)
    elif key in ("A08", "D03", "D04"):
        s.rotate(V(), V(1, 0, 0), 90)
    elif key in ("A09", "A15"):
        s.rotate(V(), V(0, 1, 0), -90)
    elif key in ("A14", "B03"):
        s.rotate(V(), V(0, 1, 0), 90)
    x, u, y, v, z, _ = [round(n, 8) for n in bounds(s)]
    s.translate(V(-(x + u) / 2, -(y + v) / 2, -z))
    assert len(s.Solids) == 1
    return s.Solids[0]


def path_for(dest, key):
    if key == "F03":
        return dest / "Backup-only/F03-Funnel-front.step"
    return dest / "Parts" / P(parts[key]["individual_STEP"]).name


def certified(shape):
    assert len(shape.Solids) == 1 and shape.isValid() and shape.Solids[0].isClosed()
    shape.check(True)


def compare(original, candidate):
    # Check all six limits on every face, including the seats hidden inside.
    expected, actual = ([bounds(f) for f in s.Faces] for s in (original, candidate))
    distances, matches = cKDTree(actual).query(expected, p=np.inf)
    assert len(set(matches)) == len(expected) == len(actual)
    assert max(distances) < 0.001 and abs(candidate.Volume / original.Volume - 1) < 1e-6
    return float(max(distances))


installed = [
    "C01",
    "B01",
    "C02",
    "C03",
    "B02",
    "B03",
    "A07",
    "A14",
    "A15",
    "C05",
    "A05",
    "A08",
    "A09",
]


def assembled(model, native, oriented_parts):
    """Invert the bed transform and place the three other copies at the R1 datums."""
    result = {}
    for key in installed:
        tag = parts[key]["source_in_model_or_cut_bounds_mm"]
        original = native[key].Solids[0]
        transform = original.Placement * oriented(key, native[key]).Placement.inverse()
        q = oriented_parts[key].copy()
        q.Placement = transform * q.Placement
        result[tag] = q
        if key in ("A08", "A09"):
            for i in (2, 3, 4):
                name = tag[:-1] + str(i)
                copy = q.copy()
                copy.Placement = (
                    model[name].Placement * model[tag].Placement.inverse() * q.Placement
                )
                result[name] = copy
    assert len(result) == 19
    return result


def write_reference(model, native, fixed, path):
    part_ids = {parts[k]["source_in_model_or_cut_bounds_mm"]: k for k in installed}
    doc = App.newDocument("Installed")
    try:
        for name, shape in assembled(model, native, fixed).items():
            obj = doc.addObject("Part::Feature", name)
            master = name[:-1] + "1" if name.startswith("Box") else name
            obj.Label = f"{part_ids[master]} {name}"
            obj.Shape = shape
        doc.recompute()
        doc.saveAs(str(path.resolve()))
    finally:
        App.closeDocument(doc.Name)


def fit(model, items):
    def overlap(a, b):
        return sum(abs(s.Volume) for s in a.common(b).Solids)

    # Cover the actual pin stacks, panel, PCB, switch, tape and battery interfaces.
    pairs = [
        ("Part010", "Part"),
        ("Part010", "AntennaLid"),
        ("Part", "AntennaLid"),
        ("Part", "Part003"),
        ("Part001", "Part006"),
        ("Part001", "Part"),
        ("Part003", "Part050"),
        ("Part", "Part050"),
        ("Part003", "Guard"),
        ("Part008", "Part057"),
        ("Part009", "Part058"),
        ("Part008", "Part050"),
        ("Part009", "Part050"),
    ]
    for i in range(1, 5):
        pairs.extend(
            (f"BoxPin{i}", name) for name in (f"BoxLock{i}", "Part001", "Part")
        )
    worst = 0.0
    for a, b in pairs:
        x, y = model[a], model[b]
        p, q = items[a], items.get(b, y)
        delta = abs(p.distToShape(q)[0] - x.distToShape(y)[0])
        assert delta < 0.001, (a, b, delta)
        worst = max(worst, delta)
        if p.BoundBox.intersect(q.BoundBox):
            extra = overlap(p, q) - overlap(x, y)
            assert extra < 1e-5, (a, b, extra)
    print("FIT", len(pairs), "pairs, peak gap change", worst, "mm", flush=True)
    for x in (-91, -48, 0, 48, 91):
        axis = Part.makeLine(V(x, 80.204, -20), V(x, 80.204, 25))
        depth = min(v.Point.z for v in axis.common(items["AntennaLid"]).Vertexes) - max(
            v.Point.z for v in axis.common(items["Part"]).Vertexes
        )
        assert abs(depth - 18.886) < 0.001, (x, depth)
    for travel, guard in ((0, 0.75), (0.4, 0.75), (0.8, 0.4981)):
        wheel = items["Part007"].copy()
        wheel.translate(V(0, 0, -travel))
        assert abs(wheel.distToShape(items["Guard"])[0] - guard) < 0.001
        for name in ["Guard", "Part051", "EncoderNut", "Part003"]:
            assert overlap(wheel, items.get(name, model[name])) < 1e-5, (travel, name)


def prepare(work, native):
    """Record both direct source geometry and a STEP round trip with surface curves."""
    work.mkdir(parents=True)
    for directory in ("native", "pc", "r1"):
        (work / directory).mkdir()
    for key, shape in native.items():
        q = oriented(key, shape)
        q.exportBrep(str(work / "native" / (key + ".brp")))
        if key != "F03":
            baseline = Part.read(str(r / parts[key]["individual_STEP"]))
            baseline.exportBrep(str(work / "r1" / (key + ".brp")))
        if key in replacements:
            file = work / "pc" / (key + ".step")
            q.exportStep(str(file))
            Part.read(str(file)).exportBrep(str(file.with_suffix(".brp")))


def export(work, model, native):
    """Generate new files only in scratch space, leaving both snapshots intact."""
    out = work / "STEP-R2"
    out.mkdir()
    fixed = {}
    for key, shape in native.items():
        dest = path_for(out, key)
        dest.parent.mkdir(exist_ok=True)
        fixed[key] = oriented(key, shape)
        if key in replacements:
            q = Part.read(str(work / "fixed" / (key + ".brp")))
            certified(q)
            compare(fixed[key], q)
            if key in ("A08", "C05"):
                fixed[key] = q
            q.exportStep(str(dest))
        else:
            shutil.copyfile(r / parts[key]["individual_STEP"], dest)
    write_reference(model, native, fixed, out / "Installed-T.FCStd")
    return out


def verify(out, model, native):
    paths = {path_for(out, k) for k in native}
    assert len(parts) == 38 and paths == set(out.rglob("*.step"))
    saved = load(out / "Installed-T.FCStd")
    names = {parts[k]["source_in_model_or_cut_bounds_mm"] for k in installed}
    names.update(f"Box{kind}{i}" for kind in ("Pin", "Lock") for i in (2, 3, 4))
    assert set(saved) == names
    for key, q in saved.items():
        certified(q)
        compare(model[key], q)
    # Reconstruct each source before export. Only the pin and tape clamp
    # need new native geometry. Keep R1 as the dimensional reference.
    updated = dict(native, A08=saved["BoxPin1"], C05=saved["Part010"])
    checked = {}
    for key in sorted(native):
        path = path_for(out, key)
        if key not in replacements:
            assert path.read_bytes() == (r / parts[key]["individual_STEP"]).read_bytes()
        source = oriented(key, updated[key])
        candidate = Part.read(str(path))
        certified(source)
        certified(candidate)
        delta = compare(oriented(key, native[key]), candidate)
        compare(source, candidate)
        mesh = MeshPart.meshFromShape(
            Shape=candidate,
            LinearDeflection=0.018,
            AngularDeflection=0.14,
            Relative=False,
        )
        assert (
            mesh.countComponents() == 1
            and mesh.isSolid()
            and abs(mesh.Volume / candidate.Volume - 1) < 0.01
        ), key
        checked[key] = candidate
        print(
            f"PASS {key}  {len(candidate.Faces)} faces  {delta:.6g} mm max face limit change  {mesh.CountFacets} triangles",
            flush=True,
        )
    fit(model, assembled(model, native, checked))
    print(
        "PASS 38 registered parts + isolated F03, native and imported solids, mesh and fit checks"
    )


replacements = {
    key for key, row in parts.items() if row["STEP_extra_kernel_check"] == "diagnostic"
} | {"F03"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--prepare", type=P, help="create a new scratch directory for repair.py"
    )
    mode.add_argument(
        "--export", type=P, help="export the repaired files under scratch and verify"
    )
    args = parser.parse_args()
    print("FreeCAD", ".".join(App.Version()[:3]), "OCCT", Part.OCC_VERSION, flush=True)
    assert len(replacements) == 19
    model, native = sources()
    out = root / "STEP-R2"
    if args.prepare or args.export:
        # Include trim curves on the faces to avoid lossy reconstruction on import.
        Part.setStaticValue("write.surfacecurve.mode", 1)
        if args.prepare:
            prepare(args.prepare.resolve(), native)
            return
        out = export(args.export.resolve(), model, native)
    verify(out, model, native)


if __name__ == "__main__":
    main()
