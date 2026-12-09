"""Turn JAKA's Zu 7 STEP model into meshes for the headset app.

    pip install cadquery-ocp numpy
    python step_to_meshes.py "JAKA Zu 7-V2.0_20231016.STEP" --out meshes

Then copy the `meshes` folder to the headset (see README). Your CAD file never leaves your PC.

The STEP assembly has one part per link, named "Zu 7 00" (base) ... "Zu 7 06" (flange), drawn in the robot's
zero pose (all joints 0, Y up). Each part is tessellated, moved into the robot base frame (Z up) and then into its
link's DH frame, so the app can pose it straight from the joint angles. Faces are split by colour into
link<k>_red.stl, link<k>_silver.stl and link<k>_cap.stl (dark), which the app paints in JAKA's colours.
"""
import argparse
import os
import re
import struct
import sys

import numpy as np

# JAKA Zu 7 in JAKA's modified-DH convention (alpha deg, a mm, d mm, offset deg), as in config.txt mdh1..mdh6.
ZU7_MDH = [(0, 0, 120.15, 0), (90, 0, 0, 0), (0, 360, 0, 0), (0, 303.5, -115.01, 0), (90, 0, 113.5, 0), (-90, 0, 107, 0)]

# CAD frame (SolidWorks, Y up) -> robot base frame (Z up): robot = (x, -z, y)
CAD_TO_ROBOT = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])


def mdh_T(alpha, a, d, theta):
    ca, sa, ct, st = np.cos(alpha), np.sin(alpha), np.cos(theta), np.sin(theta)
    return np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -d * sa], [st * sa, ct * sa, ca, d * ca], [0, 0, 0, 1.0]])


def read_mdh(config):
    rows = list(ZU7_MDH)
    if config:
        for line in open(config, encoding="utf-8", errors="ignore"):
            k, _, v = line.split("#")[0].partition("=")
            k = k.strip()
            if len(k) == 4 and k.startswith("mdh") and k[3] in "123456":
                rows[int(k[3]) - 1] = tuple(float(x) for x in v.split()[:4])
    return [(np.radians(al), a, d, np.radians(off)) for al, a, d, off in rows]


def zero_frames(mdh):
    T = [np.eye(4)]
    for al, a, d, off in mdh:
        T.append(T[-1] @ mdh_T(al, a, d, off))
    return T


def link_of(name):
    """'Zu 7 03' / 'ZU 7 03' / 'Zu7_03' -> 3; None if the name doesn't end in 00..06."""
    m = re.search(r"0([0-6])\s*$", name.strip())
    return int(m.group(1)) if m else None


def finish_of(rgb):
    if rgb is None:
        return "silver"
    r, g, b = rgb
    if r > 0.45 and g < 0.3 and b < 0.3:
        return "red"
    if 0.299 * r + 0.587 * g + 0.114 * b < 0.3:
        return "cap"
    return "silver"


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32).reshape(-1, 3, 3)
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["v"] = tris
    with open(path, "wb") as f:
        f.write(b"quest-jaka-teleop link mesh (mm, DH frame)".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


def static(cls, name):
    """OCP 7 names static methods `name_s`; OCP 8 dropped the suffix for some of them."""
    return getattr(cls, name + "_s", None) or getattr(cls, name)


def read_parts(step_path, deflection):
    """Returns [(name, finish, triangles Nx3x3 in CAD assembly coords)]. Needs OCP (pip install cadquery-ocp)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_ColorTool, XCAFDoc_ColorType, XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

    try:  # OCP 7.x
        from OCP.TDF import TDF_LabelSequence
    except ImportError:  # OCP 8.x
        from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence

    def labels(seq):
        if hasattr(seq, "Length"):
            return [seq.Value(i) for i in range(1, seq.Length() + 1)]
        return list(seq)

    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    if reader.ReadFile(step_path) != IFSelect_RetDone:
        raise ValueError(f"cannot read {step_path}")
    reader.Transfer(doc)
    shapes = static(XCAFDoc_DocumentTool, "ShapeTool")(doc.Main())
    colors = static(XCAFDoc_DocumentTool, "ColorTool")(doc.Main())

    def name_of(label):
        n = TDataStd_Name()
        return n.Get().ToExtString() if label.FindAttribute(static(TDataStd_Name, "GetID")(), n) else ""

    def color_of(obj):
        """Colour of a shape or of a label; the label form is static in OCP 8, an instance method in OCP 7."""
        c = Quantity_Color()
        is_label = isinstance(obj, TDF_Label)
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            calls = [lambda: static(XCAFDoc_ColorTool, "GetColor")(obj, t, c), lambda: colors.GetColor(obj, t, c)] if is_label \
                else [lambda: colors.GetColor(obj, t, c)]
            for call in calls:
                try:
                    if call():
                        return (c.Red(), c.Green(), c.Blue())
                    break
                except (TypeError, AttributeError):
                    continue
        return None

    out = []

    def mesh_part(name, label, trsf):
        shape = static(XCAFDoc_ShapeTool, "GetShape")(label)
        BRepMesh_IncrementalMesh(shape, deflection, False, 0.35, True)
        part_rgb = color_of(label)
        by_finish = {}
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        while exp.More():
            face = static(TopoDS, "Face")(exp.Current())
            loc = TopLoc_Location()
            tri = static(BRep_Tool, "Triangulation")(face, loc)
            if tri is not None:
                t = trsf.Multiplied(loc.Transformation())
                pts = []
                for i in range(1, tri.NbNodes() + 1):
                    p = tri.Node(i).Transformed(t)
                    pts.append((p.X(), p.Y(), p.Z()))
                pts = np.array(pts)
                rev = face.Orientation() == TopAbs_REVERSED
                idx = []
                for i in range(1, tri.NbTriangles() + 1):
                    a, b, c = tri.Triangle(i).Get()
                    idx.append((a - 1, c - 1, b - 1) if rev else (a - 1, b - 1, c - 1))
                rgb = color_of(face) or part_rgb
                by_finish.setdefault(finish_of(rgb), []).append(pts[np.array(idx)])
            exp.Next()
        for fin, chunks in by_finish.items():
            out.append((name, fin, np.concatenate(chunks)))

    def walk(label, trsf, inherited_name):
        if static(XCAFDoc_ShapeTool, "IsAssembly")(label):
            comps = TDF_LabelSequence()
            static(XCAFDoc_ShapeTool, "GetComponents")(label, comps, False)
            for comp in labels(comps):
                ref = TDF_Label()
                static(XCAFDoc_ShapeTool, "GetReferredShape")(comp, ref)
                loc = static(XCAFDoc_ShapeTool, "GetLocation")(comp)
                nm = name_of(ref) or name_of(comp)
                walk(ref, trsf.Multiplied(loc.Transformation()), nm if link_of(nm) is not None else inherited_name)
        else:
            mesh_part(inherited_name or name_of(label), label, trsf)

    from OCP.gp import gp_Trsf

    free = TDF_LabelSequence()
    shapes.GetFreeShapes(free)
    for lab in labels(free):
        walk(lab, gp_Trsf(), name_of(lab) if link_of(name_of(lab)) is not None else "")
    return out


def convert(parts, out_dir, mdh, log=print):
    """parts: [(name, finish, tris in CAD coords)] -> link<k>_<finish>.stl in each link's DH frame (mm)."""
    F0 = zero_frames(mdh)
    os.makedirs(out_dir, exist_ok=True)
    for f in os.listdir(out_dir):
        if re.match(r"link\d(_\w+)?\.stl$", f):
            os.remove(os.path.join(out_dir, f))
    groups, skipped = {}, set()
    for name, fin, tris in parts:
        k = link_of(name)
        if k is None:
            skipped.add(name)
            continue
        w = tris @ CAD_TO_ROBOT.T  # robot base frame, zero pose
        inv = np.linalg.inv(F0[k])
        groups.setdefault((k, fin), []).append(w @ inv[:3, :3].T + inv[:3, 3])
    for nm in sorted(skipped):
        log(f"skipped part '{nm}' (name doesn't end in 00..06)")
    total = 0
    for (k, fin), chunks in sorted(groups.items()):
        tris = np.concatenate(chunks)
        write_stl(os.path.join(out_dir, f"link{k}_{fin}.stl"), tris)
        total += len(tris)
        log(f"link{k}_{fin}.stl: {len(tris)} triangles")
    missing = sorted(set(range(7)) - {k for k, _ in groups})
    if missing:
        log(f"WARNING no parts found for link(s) {missing}; the app uses its built-in shapes there")
    if total > 300000:
        log(f"WARNING {total} triangles; if the headset stutters, re-run with a larger --deflection (e.g. 1.0)")
    return total


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("step")
    ap.add_argument("--out", default="meshes")
    ap.add_argument("--deflection", type=float, default=0.4, help="mesh tolerance in mm (bigger = fewer triangles)")
    ap.add_argument("--config", help="the app's config.txt, if you changed mdh1..mdh6")
    args = ap.parse_args()
    try:
        import OCP  # noqa: F401
    except ImportError:
        sys.exit("Needs OpenCascade for Python: pip install cadquery-ocp numpy")
    parts = read_parts(args.step, args.deflection)
    if not parts:
        sys.exit("ERROR: no shapes found in the STEP file")
    convert(parts, args.out, read_mdh(args.config))
    print(f"done -> {args.out}/  (copy to the headset, see README)")
