"""Builds a synthetic Zu 7 URDF from the DH model and checks the converter puts each mesh where expected.
Run: python test_urdf_to_meshes.py"""
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import urdf_to_meshes as u  # noqa: E402


def R_to_rpy(R):
    ry = np.arcsin(-np.clip(R[2, 0], -1, 1))
    return np.arctan2(R[2, 1], R[2, 2]), ry, np.arctan2(R[1, 0], R[0, 0])


def make_urdf(d, shift_joint=None):
    dh = u.read_dh(None)
    cube = np.array([[[-.01, -.01, 0], [.01, -.01, 0], [0, .01, 0]]])  # one triangle, centroid (0, -1/300, 0) m
    u.write_stl(os.path.join(d, "pkg", "meshes", "part.stl"), cube)
    # URDF link k frame = DH frame k-1 (on joint k's axis), so joint k turns about its own z.
    xml = ['<robot name="zu7">'] + [f'<link name="l{k}"><visual><origin xyz="0 0 0.05"/><geometry>'
                                    f'<mesh filename="package://pkg/meshes/part.stl"/></geometry></visual></link>' for k in range(7)]
    for k in range(1, 7):
        T = np.eye(4) if k == 1 else u.dh_T(*dh[k - 2][:3], dh[k - 2][3])
        xyz = T[:3, 3] / 1000
        if shift_joint == k:
            xyz = xyz + [0, 0.01, 0]
        r = R_to_rpy(T[:3, :3])
        xml.append(f'<joint name="j{k}" type="revolute"><parent link="l{k-1}"/><child link="l{k}"/>'
                   f'<origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}" rpy="{r[0]} {r[1]} {r[2]}"/><axis xyz="0 0 1"/></joint>')
    xml.append('<link name="tool"/><joint name="flange" type="fixed"><parent link="l6"/><child link="tool"/></joint></robot>')
    path = os.path.join(d, "zu7.urdf")
    open(path, "w").write("\n".join(xml))
    return path, dh, cube


with tempfile.TemporaryDirectory() as d:
    os.makedirs(os.path.join(d, "pkg", "meshes"))
    urdf, dh, cube = make_urdf(d)
    logs = []
    assert u.convert(urdf, d, os.path.join(d, "out"), log=logs.append), logs
    Tdh = [np.eye(4)]
    for a, al, dd, off in dh:
        Tdh.append(Tdh[-1] @ u.dh_T(a, al, dd, off))
    for k in range(7):
        got = u.read_stl(os.path.join(d, "out", f"link{k}.stl"))
        # where the triangle really is (world, mm), at zero pose
        F = Tdh[k - 1] if k > 0 else np.eye(4)  # URDF frame of link k
        world = (cube[0] * 1000 + [0, 0, 50]) @ F[:3, :3].T + F[:3, 3]
        expect = (world - Tdh[k][:3, 3]) @ Tdh[k][:3, :3]  # in DH frame k
        assert np.allclose(got[0], expect, atol=1e-3), (k, got[0], expect)
    # a URDF whose joint sits 10 mm off the DH axis must be flagged
    urdf, *_ = make_urdf(d, shift_joint=3)
    logs = []
    assert not u.convert(urdf, d, os.path.join(d, "out2"), log=logs.append)
    assert any("joint 3" in l for l in logs), logs
print("converter checks passed")
