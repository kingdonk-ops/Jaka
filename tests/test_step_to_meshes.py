"""Checks tools/step_to_meshes.py. The geometry part always runs; the STEP-reading part runs where OCP is installed
(GitHub Actions installs it). Run: python test_step_to_meshes.py"""
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import step_to_meshes as s  # noqa: E402

mdh = s.read_mdh(None)
F0 = s.zero_frames(mdh)

# Zero pose matches JAKA's CAD: flange face at (663.5, 8.01, 6.65), wrist axis at y = +115.01
assert np.allclose(F0[6][:3, 3], [663.5, 8.01, 6.65]) and np.allclose(F0[4][:3, 3], [663.5, 115.01, 120.15])
assert [s.link_of(n) for n in ["Zu 7 00", "ZU 7 03", "Zu7_06", "Zu 7", "bolt"]] == [0, 3, 6, None, None]
assert s.finish_of((1, 0, 0)) == "red" and s.finish_of((0.17, 0.17, 0.17)) == "cap" and s.finish_of((0.85, 0.85, 0.85)) == "silver"
assert s.finish_of(None) == "silver"


def cad(p_robot):  # robot (x, y, z) -> CAD (x, y_up, z) = (x, z, -y)
    x, y, z = p_robot
    return [x, z, -y]


def check_roundtrip(out_dir, k, fin, robot_pts):
    data = open(os.path.join(out_dir, f"link{k}_{fin}.stl"), "rb").read()
    n = int.from_bytes(data[80:84], "little")
    rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
    world = rec["v"].astype(float) @ F0[k][:3, :3].T + F0[k][:3, 3]  # back to robot frame at zero pose
    assert np.allclose(world.reshape(-1, 3), np.array(robot_pts).reshape(-1, 3), atol=1e-3), (k, world, robot_pts)


with tempfile.TemporaryDirectory() as d:
    flange_tri = [[663.5, 10, 6.65], [690, 10, 6.65], [663.5, 10, 30]]
    base_tri = [[0, 0, 0], [80, 0, 0], [0, 80, 40]]
    parts = [("Zu 7 06", "cap", np.array([[cad(p) for p in flange_tri]])),
             ("Zu 7 00", "silver", np.array([[cad(p) for p in base_tri]])),
             ("screw", "silver", np.zeros((1, 3, 3)))]
    logs = []
    s.convert(parts, d, mdh, log=logs.append)
    check_roundtrip(d, 6, "cap", flange_tri)
    check_roundtrip(d, 0, "silver", base_tri)
    assert any("skipped part 'screw'" in l for l in logs) and any("link(s) [1, 2, 3, 4, 5]" in l for l in logs), logs
    # in its own frame, the flange triangle sits just in front of frame 6 (flange face 2 mm back along z)
    data = open(os.path.join(d, "link6_cap.stl"), "rb").read()
    v = np.frombuffer(data[84:84 + 48], dtype=np.float32)[3:12].reshape(3, 3)
    assert np.allclose(v[0], [0, 0, -1.99], atol=1e-3), v

try:
    import OCP  # noqa: F401
except ImportError:
    print("converter geometry checks passed (OCP not installed: STEP reading not tested here)")
    sys.exit(0)

# ---- end to end with a real STEP file, built with OpenCascade ----
import OCP  # noqa: E402
from OCP.XCAFDoc import XCAFDoc_ShapeTool as _ST  # noqa: E402

print("OCP", getattr(OCP, "__version__", "?"))
for _n in ("GetComponents_s", "GetFreeShapes", "GetReferredShape_s", "GetLocation_s", "GetShape_s", "IsAssembly_s"):
    print(_n, (getattr(_ST, _n).__doc__ or "").strip().splitlines()[:3])
import OCP.TDF as _TDF  # noqa: E402

print("TDF names:", [n for n in dir(_TDF) if "Label" in n][:40])
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox  # noqa: E402
from OCP.gp import gp_Pnt, gp_Trsf, gp_Vec  # noqa: E402
from OCP.Quantity import Quantity_Color, Quantity_TypeOfColor  # noqa: E402
from OCP.STEPCAFControl import STEPCAFControl_Writer  # noqa: E402
from OCP.STEPControl import STEPControl_StepModelType  # noqa: E402
from OCP.TCollection import TCollection_ExtendedString  # noqa: E402
from OCP.TDataStd import TDataStd_Name  # noqa: E402
from OCP.TDocStd import TDocStd_Document  # noqa: E402
from OCP.TopLoc import TopLoc_Location  # noqa: E402
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool  # noqa: E402

with tempfile.TemporaryDirectory() as d:
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    asm = st.NewShape()
    TDataStd_Name.Set_s(asm, TCollection_ExtendedString("Zu 7"))
    # one 20 mm cube per link, centred on that link's DH-frame origin (in CAD coords), placed by an assembly offset
    centres = {}
    for k in range(7):
        c_robot = F0[k][:3, 3] if k else np.array([0.0, 0, 20])
        c = np.array(cad(c_robot))
        box = BRepPrimAPI_MakeBox(gp_Pnt(-10, -10, -10), gp_Pnt(10, 10, 10)).Shape()
        part = st.AddShape(box, False)
        TDataStd_Name.Set_s(part, TCollection_ExtendedString(f"Zu 7 0{k}"))
        if k in (1, 2):
            ct.SetColor(part, Quantity_Color(0.8, 0.05, 0.05, Quantity_TypeOfColor.Quantity_TOC_RGB), XCAFDoc_ColorType.XCAFDoc_ColorGen)
        tr = gp_Trsf()
        tr.SetTranslation(gp_Vec(*c))
        st.AddComponent(asm, part, TopLoc_Location(tr))
        centres[k] = c_robot
    st.UpdateAssemblies()
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.SetColorMode(True)
    w.Transfer(doc, STEPControl_StepModelType.STEPControl_AsIs)
    step = os.path.join(d, "zu7_test.step")
    w.Write(step)

    parts = s.read_parts(step, 0.5)
    names = sorted({(n, f) for n, f, _ in parts})
    assert ("Zu 7 01", "red") in names and ("Zu 7 00", "silver") in names, names
    out = os.path.join(d, "meshes")
    s.convert(parts, out, mdh)
    for k in range(7):
        fin = "red" if k in (1, 2) else "silver"
        data = open(os.path.join(out, f"link{k}_{fin}.stl"), "rb").read()
        n = int.from_bytes(data[80:84], "little")
        assert n == 12, (k, n)  # a cube is 12 triangles
        rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
        pts = rec["v"].reshape(-1, 3).astype(float)
        world = pts @ F0[k][:3, :3].T + F0[k][:3, 3]
        assert np.allclose((world.min(0) + world.max(0)) / 2, centres[k], atol=1e-3) and np.allclose(np.ptp(world, 0), 20, atol=1e-3), (k, world.mean(0))
print("converter checks passed (including STEP reading)")
