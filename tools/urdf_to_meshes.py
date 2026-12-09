"""Convert the Zu 7 URDF + STL meshes into link0.stl .. link6.stl for the headset app.

Each output file holds one arm segment in millimetres, expressed in that segment's DH frame (same DH model as the
app's config.txt), so the app can pose it directly from the joint angles.

    python urdf_to_meshes.py path/to/jaka_zu7.urdf path/to/package_folder --out meshes [--config config.txt]

Needs Python 3 + numpy. Meshes must be STL (binary or ASCII); convert .dae files to STL in Blender first.
"""
import argparse
import os
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

ZU7_DH = [(0, 90, 120.15, 0), (360, 0, 0, 0), (303.5, 0, 0, 0), (0, 90, 115.01, 0), (0, 90, 113.5, 0), (0, 0, 107, 0)]


def rpy(r, p, y):
    cx, sx, cy, sy, cz, sz = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                     [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                     [-sy, cy * sx, cy * cx]])


def origin_T(el):
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, :3] = rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()])
        T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
    return T


def dh_T(a, alpha, d, theta):  # mm, radians
    ca, sa, ct, st = np.cos(alpha), np.sin(alpha), np.cos(theta), np.sin(theta)
    return np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1]])


def read_dh(config):
    dh = list(ZU7_DH)
    if config:
        for line in open(config):
            k, _, v = line.split("#")[0].partition("=")
            k = k.strip()
            if len(k) == 3 and k.startswith("dh") and k[2] in "123456":
                dh[int(k[2]) - 1] = tuple(float(x) for x in v.split()[:4])
    return [(a, np.radians(al), d, np.radians(off)) for a, al, d, off in dh]


def read_stl(path):
    data = open(path, "rb").read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
            return rec["v"].astype(float)
    verts = [[float(x) for x in ln.split()[1:4]] for ln in data.decode("ascii", "ignore").splitlines() if ln.strip().startswith("vertex")]
    if not verts or len(verts) % 3:
        raise ValueError(f"{path}: not a readable STL")
    return np.array(verts).reshape(-1, 3, 3)


def write_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"quest-jaka-teleop link mesh (mm, DH frame)".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        rec = np.zeros(len(tris), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        rec["v"] = tris
        f.write(rec.tobytes())


def resolve(filename, root):
    if filename.startswith("package://"):
        filename = filename[len("package://"):].split("/", 1)[1]
    elif filename.startswith("file://"):
        filename = filename[len("file://"):]
    cand = [os.path.join(root, filename), filename]
    for c in cand:
        if os.path.isfile(c):
            return c
    base = os.path.basename(filename)
    for d, _, files in os.walk(root):
        if base in files:
            return os.path.join(d, base)
    raise FileNotFoundError(f"mesh {filename} not found under {root}")


def convert(urdf, root, out, config=None, log=print):
    robot = ET.parse(urdf).getroot()
    links = {l.get("name"): l for l in robot.findall("link")}
    joints = robot.findall("joint")
    children = {j.find("child").get("link") for j in joints}
    roots = [n for n in links if n not in children]
    if len(roots) != 1:
        raise ValueError(f"expected one root link, found {roots}")
    # Walk the tree at zero pose: world pose and segment index (0 = base, k = after k-th moving joint) per link.
    pose, group, axes = {roots[0]: np.eye(4)}, {roots[0]: 0}, []
    todo = [roots[0]]
    while todo:
        parent = todo.pop()
        for j in joints:
            if j.find("parent").get("link") != parent:
                continue
            child = j.find("child").get("link")
            pose[child] = pose[parent] @ origin_T(j)
            moving = j.get("type") in ("revolute", "continuous", "prismatic")
            group[child] = group[parent] + (1 if moving else 0)
            if moving:
                ax = j.find("axis")
                a = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()])
                axes.append((group[child], pose[child][:3, 3] * 1000, pose[child][:3, :3] @ a / np.linalg.norm(a), j.get("name")))
            todo.append(child)
    if sorted(g for g, *_ in axes) != [1, 2, 3, 4, 5, 6]:
        raise ValueError(f"expected a chain of 6 moving joints, found {len(axes)}")

    dh = read_dh(config)
    Tdh = [np.eye(4)]
    for a, alpha, d, off in dh:
        Tdh.append(Tdh[-1] @ dh_T(a, alpha, d, off))

    # Zero-pose check: joint k must turn about the z axis of DH frame k-1, through the same line.
    ok = True
    for k, p, a, name in sorted(axes):
        z, o = Tdh[k - 1][:3, 2], Tdh[k - 1][:3, 3]
        ang = np.degrees(np.arccos(min(1.0, abs(float(z @ a)))))
        dist = np.linalg.norm(np.cross(p - o, z))
        if ang > 2 or dist > 2:
            ok = False
            log(f"WARNING joint {k} ({name}): URDF axis is {ang:.1f} deg / {dist:.1f} mm away from the DH model's. "
                "The URDF zero pose or the DH values differ from the controller's; the meshes will look misplaced.")

    os.makedirs(out, exist_ok=True)
    total = 0
    for g in range(7):
        parts = []
        for name, link in links.items():
            if group.get(name) != g:
                continue
            for vis in link.findall("visual"):
                mesh = vis.find("geometry/mesh")
                if mesh is None:
                    continue
                path = resolve(mesh.get("filename"), root)
                if not path.lower().endswith(".stl"):
                    raise ValueError(f"{path}: only STL is supported - convert it to STL (e.g. in Blender) first")
                s = np.array([float(v) for v in mesh.get("scale", "1 1 1").split()])
                T = pose[name] @ origin_T(vis)
                T[:3, 3] *= 1000  # metres -> mm
                M = np.linalg.inv(Tdh[g]) @ T
                v = read_stl(path) * s * 1000
                parts.append(v @ M[:3, :3].T + M[:3, 3])
        if parts:
            tris = np.concatenate(parts)
            write_stl(os.path.join(out, f"link{g}.stl"), tris)
            total += len(tris)
            log(f"link{g}.stl: {len(tris)} triangles")
        else:
            log(f"link{g}: no meshes in the URDF")
    if total > 200000:
        log(f"WARNING {total} triangles in total; decimate the meshes (Blender) if the headset stutters")
    return ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("urdf")
    ap.add_argument("mesh_root", help="folder that contains the URDF package (where package:// paths point)")
    ap.add_argument("--out", default="meshes")
    ap.add_argument("--config", help="the app's config.txt, if you changed dh1..dh6")
    args = ap.parse_args()
    try:
        good = convert(args.urdf, args.mesh_root, args.out, args.config)
    except (ValueError, FileNotFoundError) as e:
        sys.exit(f"ERROR: {e}")
    print(f"done -> {args.out}/  (copy to the headset, see README)" + ("" if good else "  - check the warnings above"))
