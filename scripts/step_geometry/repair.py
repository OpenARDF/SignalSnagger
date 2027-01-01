"""Rebuild the R2 geometry from R1 with OCCT bindings in a process separate from FreeCAD."""

import argparse
import csv
import itertools
import sys
from pathlib import Path

import numpy as np
from OCP.BOPAlgo import BOPAlgo_ArgumentAnalyzer as AA
from OCP.BRep import BRep_Builder
from OCP.BRep import BRep_Tool as BT
from OCP.BRepTools import BRepTools
from OCP.collections import (
    Array1_double,
    Array1_gp_Pnt,
    Array1_gp_Pnt2d,
    Array1_int,
    Array2_double,
    Array2_gp_Pnt,
)
from OCP.collections import (
    IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as TopTools_IndexedMapOfShape,
)
from OCP.Geom import (
    Geom_BezierSurface,
    Geom_BSplineCurve,
    Geom_BSplineSurface,
    Geom_CylindricalSurface,
    Geom_SurfaceOfRevolution,
    Geom_ToroidalSurface,
)
from OCP.Geom2d import Geom2d_BSplineCurve
from OCP.gp import gp_Pnt, gp_Pnt2d, gp_Vec
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCP.TopExp import TopExp
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Shape
from scipy.interpolate import BSpline, make_interp_spline

if not __debug__:
    raise RuntimeError("Geometry checks require Python assertions")


def read(path):
    s = TopoDS_Shape()
    assert BRepTools.Read_s(s, str(path), BRep_Builder())
    return s


def indexes(s, kind):
    m = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(s, kind, m)
    return m


def analyze(s):
    aa = AA()
    aa.SetShape1(s)
    aa.CurveOnSurfaceMode = True
    aa.ContinuityMode = True
    aa.Perform()
    return list(aa.GetCheckResult())


def arr(cls, values):
    a = cls(1, len(values))
    for i, v in enumerate(values):
        a.SetValue(i + 1, v)
    return a


def nodes(e, c):
    # Preserve C1 breaks of the 3D curve. Uniform resampling can smooth over
    # a knot, introducing a new gap even if every sample is exact. Sample at
    # the Greville abscissae of the target spline with clamped endpoints.
    a, b = BT.Range_s(e)
    spans = (
        [a]
        + (
            [v for v in c.Knots() if a + 1e-10 < v < b - 1e-10]
            if isinstance(c, Geom_BSplineCurve)
            else []
        )
        + [b]
    )
    k = 9
    ts = [a] * (k + 1)
    for l, h in itertools.pairwise(spans):
        m = max(2, round(14 * (h - l) / (b - a)))
        for z in np.linspace(l, h, m + 1)[1:]:
            ts.extend([z] * (k - 1))
    ts.extend([b, b])
    return (
        np.array(
            [a]
            + [np.mean(ts[i + 1 : i + k + 1]) for i in range(1, len(ts) - k - 2)]
            + [b]
        ),
        ts,
        k,
    )


def fit(params, y):
    x, ts, k = params
    two = len(y[0]) == 2
    cls, typ, pt = (
        (Geom2d_BSplineCurve, Array1_gp_Pnt2d, gp_Pnt2d)
        if two
        else (Geom_BSplineCurve, Array1_gp_Pnt, gp_Pnt)
    )
    spl = make_interp_spline(x, y, k=k, t=ts)
    knots, m = np.unique(spl.t, return_counts=True)
    return cls(
        arr(typ, [pt(*p) for p in spl.c]),
        arr(Array1_double, knots),
        arr(Array1_int, m),
        k,
        False,
    )


def proj(g, seed, p):
    # Newton projection in the tangent plane. Seed from the stored surface
    # coordinates so periodic faces keep the correct branch across a seam.
    u, v = seed
    q, a, b = gp_Pnt(), gp_Vec(), gp_Vec()
    for _ in range(15):
        g.D1(u, v, q, a, b)
        delta = gp_Vec(q, p)
        xx, yy, xy = a.Dot(a), b.Dot(b), a.Dot(b)
        du, dv = delta.Dot(a), delta.Dot(b)
        det = xx * yy - xy * xy
        assert det > 0, "Degenerate parameterization"
        du, dv = (yy * du - xy * dv) / det, (xx * dv - xy * du) / det
        u += du
        v += dv
        if abs(du) + abs(dv) < 1e-13:
            break
    return u, v


build = BRep_Builder()


def rebuild(e, f):
    c = BT.Curve_s(e, 0.0, 0.0)
    pc = BT.CurveOnSurface_s(e, f, 0.0, 0.0)
    g = BT.Surface_s(f)
    params = nodes(e, c)
    x = params[0]
    uv = [proj(g, pc.Value(u).Coord(), c.Value(u)) for u in x]
    new = fit(params, uv)
    build.UpdateEdge(e, new, f, BT.Tolerance_s(e))


def save(s, out):
    assert BRepTools.Write_s(s, str(out))


def revolutions(s, orig):
    # STEP approximates these spindle torus sections as surfaces of revolution.
    # Keep the imported axis and fit the meridian directly from the native torus.
    # Validate the correspondence before using a face number on another body.
    ff = indexes(s, TopAbs_FACE)
    nf = indexes(orig, TopAbs_FACE)
    for j in range(1, ff.Extent() + 1):
        f = TopoDS.Face(ff.FindKey(j))
        g = BT.Surface_s(f)
        if isinstance(g, Geom_SurfaceOfRevolution):
            w = BT.Surface_s(TopoDS.Face(nf.FindKey(j)))
            assert isinstance(w, Geom_ToroidalSurface) and f.Location().IsIdentity()
            lo, hi = g.Bounds()[2:]
            x = np.linspace(lo, hi, 21)
            assert max(g.Value(0, v).Distance(w.Value(0, v)) for v in x) < 1e-5
            g.SetBasisCurve(fit((x, None, 9), [w.Value(0, v).Coord() for v in x]))
            assert (
                max(
                    BT.Surface_s(f).Value(0, v).Distance(w.Value(0, v))
                    for v in np.linspace(lo, hi, 73)
                )
                < 1e-10
            )


def neighbors(s):
    mm = indexes(s, TopAbs_EDGE)
    ff = indexes(s, TopAbs_FACE)
    out = {}
    for j in range(1, ff.Extent() + 1):
        f = TopoDS.Face(ff.FindKey(j))
        es = indexes(f, TopAbs_EDGE)
        for idx in range(1, es.Extent() + 1):
            e = TopoDS.Edge(es.FindKey(idx))
            out.setdefault(mm.FindIndex(e), []).append((f, j))
    return out


def pin(s):
    # Each cheek uses less than a half-turn. Represent it with one rational
    # quadratic arc at each end of the same eccentric loft, free of interior knots.
    ff = indexes(s, TopAbs_FACE)
    for j, sign in [(13, 1), (14, -1)]:
        f = TopoDS.Face(ff.FindKey(j))
        old = BT.Surface_s(f)
        poles = Array2_gp_Pnt(1, 3, 1, 2)
        weights = Array2_double(1, 3, 1, 2)
        a = np.deg2rad(78.0)
        cs, sn = np.cos(a), np.sin(a)
        for v in [1, 2]:
            x = np.array(old.Pole(1, v).Coord())
            z = np.array(old.Pole(3, v).Coord())
            center = (x + np.array(old.Pole(5, v).Coord())) / 2
            dx = sign * (x - center)
            dz = sign * (z - center)
            for i, (u, b, w) in enumerate(
                [(cs, -sn, 1), (1 / cs, 0, cs), (cs, sn, 1)], 1
            ):
                poles.SetValue(i, v, gp_Pnt(*(center + u * dx + b * dz)))
                weights.SetValue(i, v, w)
        g = Geom_BezierSurface(poles, weights)
        es = indexes(f, TopAbs_EDGE)
        curves = []
        for i in range(1, es.Extent() + 1):
            e = TopoDS.Edge(es.FindKey(i))
            c = BT.Curve_s(e, 0.0, 0.0)
            pc = BT.CurveOnSurface_s(e, f, 0.0, 0.0)
            params = nodes(e, c)
            uv = [proj(g, (0.5, pc.Value(u).Y()), c.Value(u)) for u in params[0]]
            new = fit(params, uv)
            err = max(
                c.Value(u).Distance(g.Value(*new.Value(u).Coord()))
                for u in np.linspace(*BT.Range_s(e), 513)
            )
            assert err < BT.Tolerance_s(e)
            curves.append((e, new))
        build.UpdateFace(f, g, TopLoc_Location(), BT.Tolerance_s(f))
        for e, new in curves:
            build.UpdateEdge(e, new, f, BT.Tolerance_s(e))


def refine(s):
    # Refresh both sides of the spline seams where the profile changed.
    # For the other flagged pairs retain the 3D edge and its tolerance.
    mm = indexes(s, TopAbs_EDGE)
    nb = neighbors(s)
    for n, faces in nb.items():
        e = TopoDS.Edge(mm.FindKey(n))
        if not isinstance(BT.Curve_s(e, 0.0, 0.0), Geom_BSplineCurve):
            continue
        if any(isinstance(BT.Surface_s(f), Geom_SurfaceOfRevolution) for f, j in faces):
            for f, j in faces:
                rebuild(e, f)
    for a in analyze(s):
        e, f = list(a.GetFaultyShapes1())
        e, f = TopoDS.Edge(e), TopoDS.Face(f)
        rebuild(e, f)


def clamp(s):
    # The eight 3D edges lie on the spline blends but miss their adjoining
    # cylinders. Refit only the boundary rows in local coordinates. Preserve
    # the rational weights and interior poles, then use the same iso-curve
    # as the common edge and project its trim back onto the cylinder.
    mm = indexes(s, TopAbs_EDGE)
    for i, fs in neighbors(s).items():
        if i not in [7, 19, 22, 26, 27, 29, 36, 39]:
            continue
        e = TopoDS.Edge(mm.FindKey(i))
        f, h = sorted(
            [f for f, j in fs],
            key=lambda f: isinstance(BT.Surface_s(f), Geom_CylindricalSurface),
        )
        loc = TopLoc_Location()
        g = BT.Surface_s(f, loc)
        w = BT.Surface_s(h)
        assert isinstance(g, Geom_BSplineSurface) and isinstance(
            w, Geom_CylindricalSurface
        )
        pc = BT.CurveOnSurface_s(e, h, 0.0, 0.0)
        c = BT.Curve_s(e, 0.0, 0.0)
        a, b = BT.Range_s(e)
        index = (
            1 if BT.CurveOnSurface_s(e, f, 0.0, 0.0).Value(a).X() < 1 else g.NbUPoles()
        )
        d = max(9, g.VDegree())
        if g.NbVKnots() <= 3:
            g.IncreaseDegree(2, d)
            for z in np.linspace(a, b, 9)[1:-1]:
                g.InsertVKnot(z, d - 1, 1e-10, False)
        ts = np.repeat(list(g.VKnots()), list(g.VMultiplicities()))
        x = (
            [a]
            + [np.mean(ts[j + 1 : j + 1 + d]) for j in range(1, g.NbVPoles() - 1)]
            + [b]
        )
        m = BSpline.design_matrix(x, ts, d, extrapolate=True).toarray()
        weights = [g.Weight(index, j + 1) for j in range(g.NbVPoles())]
        m = m * weights
        m = m / m.sum(axis=1, keepdims=True)
        local = loc.Transformation().Inverted()
        pts = [
            w.Value(*proj(w, pc.Value(u).Coord(), c.Value(u)))
            .Transformed(local)
            .Coord()
            for u in x
        ]
        coeff = np.linalg.solve(m, pts)
        for j, xyz in enumerate(coeff, 1):
            g.SetPole(index, j, gp_Pnt(*xyz))
        edgecurve = BT.Surface_s(f).UIso(g.Bounds()[int(index > 1)])
        build.UpdateEdge(e, edgecurve, BT.Tolerance_s(e))
        assert (
            max(
                c.Value(u).Distance(BT.Curve_s(e, 0.0, 0.0).Value(u))
                for u in np.linspace(a, b, 513)
            )
            < 0.000016
        )
        rebuild(e, h)
    for a in analyze(s):
        e, f = list(a.GetFaultyShapes1())
        rebuild(TopoDS.Edge(e), TopoDS.Face(f))


def diagnose(t):
    """Report the original edge and face IDs in the oriented FreeCAD BReps."""
    out = sys.stdout
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(
        [
            "part",
            "baseline",
            "face",
            "edge",
            "diagnostic",
            "max_gap_mm",
            "edge_tolerance_mm",
        ]
    )
    for folder in ("native", "r1", "pc"):
        for p in sorted((t / folder).glob("*.brp")):
            if folder == "pc" and p.stem != "F03":
                continue
            s = read(p)
            mm = indexes(s, TopAbs_EDGE)
            ff = indexes(s, TopAbs_FACE)
            errs = analyze(s)

            for a in errs:
                shapes = list(a.GetFaultyShapes1())
                row = [p.stem, folder, ff.FindIndex(shapes[-1]), "", "C0", "", ""]
                if len(shapes) == 2:
                    assert "InvalidCurveOnSurface" in str(a.GetCheckStatus())
                    e = TopoDS.Edge(shapes[0])
                    row[3:] = [
                        mm.FindIndex(e),
                        "InvalidCurveOnSurface",
                        f"{a.GetMaxDistance1():.10g}",
                        f"{BT.Tolerance_s(e):.10g}",
                    ]
                else:
                    assert "C0" in str(a.GetCheckStatus())
                writer.writerow(row)


def main(t):
    out = t / "fixed"
    out.mkdir()
    keys = {p.stem for p in (t / "pc").glob("*.brp")}
    assert len(keys) == 19
    for k in sorted(keys):
        src = read(t / "native" / (k + ".brp"))
        if k == "A08":
            s = src
            pin(s)
        elif k == "C05":
            s = src
            clamp(s)
        else:
            assert not analyze(src), k
            s = read(t / "pc" / (k + ".brp"))
            revolutions(s, src)
            refine(s)
        assert not analyze(s), k
        save(s, out / (k + ".brp"))
        print("PASS", k, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "directory", type=Path, help="output directory of check.py --prepare"
    )
    parser.add_argument(
        "--diagnose",
        action="store_true",
        help="report pre-repair edge and face failures as CSV",
    )
    args = parser.parse_args()
    if args.diagnose:
        diagnose(args.directory)
    else:
        main(args.directory)
