#!/usr/bin/env python3
"""Render robots of an mc_rtc log (matplotlib, offscreen).

  render_scene.py SPEC.json

SPEC: {"out": png, "size": [w, h], "panels": [panel, ...]}
panel: {"log": bin, "state": FSM state (last sample of it) or "time": s, "title": str,
        "robots": [{"module": [args], "prefix": "" | "robogami_2_" | null (fixed at "pose"),
                    "pose": [x,y,z] (fixed robots), "color": [r,g,b],
                    "rgba": [r,g,b,a] (overrides the URDF colours, e.g. a semi-transparent person)}],
        "ground": z or null, "trace": {"entry": log entry (PTransformd), "state": state},
        "points": {"npz": ..., "case": ..., "frame_prefix": "" (ff of the arm base robot)},
        "view": [elev, azim], "center": [x,y,z], "radius": m}
"""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection
from stl import mesh as stlmesh

import mc_log_ui
import mc_rbdyn

ROBOGAMI = [("top_leg_plate", (0.62, 0.64, 0.70)), ("leg_plate", (0.62, 0.64, 0.70)), ("leg", (0.90, 0.42, 0.28)),
            ("motor", (0.25, 0.25, 0.28)), ("base", (0.80, 0.82, 0.86)), ("top", (0.80, 0.82, 0.86))]
LIGHT = np.array([0.4, -0.5, 0.77]) / np.linalg.norm([0.4, -0.5, 0.77])
_logs = {}
_meshes = {}


def rpy(r, p, y):
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def origin(el):
    T = np.eye(4)
    if el is None:
        return T
    T[:3, :3] = rpy(*[float(v) for v in el.get("rpy", "0 0 0").split()])
    T[:3, 3] = [float(v) for v in el.get("xyz", "0 0 0").split()]
    return T


def axis_angle(axis, q):
    a = np.array(axis) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K
    return T


def quat_T(qw, qx, qy, qz, tx, ty, tz):
    # mc_rtc logs PTransformd with the rotation of sva (transposed w.r.t. the usual world rotation)
    w, x, y, z = qw, qx, qy, qz
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3] = R.T
    T[:3, 3] = [tx, ty, tz]
    return T


def log_T(log, name, i):
    return quat_T(*[float(log[f"{name}_{k}"][i]) for k in ("qw", "qx", "qy", "qz", "tx", "ty", "tz")])


def mesh_tris(path, scale):
    if path not in _meshes:
        m = stlmesh.Mesh.from_file(path)
        _meshes[path] = m.vectors.astype(float)
    return _meshes[path] * np.array(scale)


def box_tris(size):
    sx, sy, sz = np.array(size) / 2
    v = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = []
    for a, b, c, d in faces:
        tris += [[v[a], v[b], v[c]], [v[a], v[c], v[d]]]
    return np.array(tris)


def cyl_tris(r, l, n=32):
    a = np.linspace(0, 2 * np.pi, n + 1)
    tris = []
    for i in range(n):
        p0, p1 = [r * math.cos(a[i]), r * math.sin(a[i])], [r * math.cos(a[i + 1]), r * math.sin(a[i + 1])]
        b0, b1, t0, t1 = p0 + [-l / 2], p1 + [-l / 2], p0 + [l / 2], p1 + [l / 2]
        tris += [[b0, b1, t1], [b0, t1, t0], [[0, 0, l / 2], t0, t1], [[0, 0, -l / 2], b1, b0]]
    return np.array(tris)


def sphere_tris(r, n=16):
    tris = []
    th = np.linspace(0, np.pi, n + 1)
    ph = np.linspace(0, 2 * np.pi, 2 * n + 1)
    P = lambda t, p: [r * math.sin(t) * math.cos(p), r * math.sin(t) * math.sin(p), r * math.cos(t)]
    for i in range(n):
        for j in range(2 * n):
            a, b, c, d = P(th[i], ph[j]), P(th[i + 1], ph[j]), P(th[i + 1], ph[j + 1]), P(th[i], ph[j + 1])
            tris += [[a, b, c], [a, c, d]]
    return np.array(tris)


def robot_tris(module, q, X_base, color, rgba=None, links=None):
    """Triangles of the robot's visuals; links: only these links (all if None)"""
    rm = mc_rbdyn.get_robot_module(*module)
    urdf = rm.urdf_path.decode() if isinstance(rm.urdf_path, bytes) else rm.urdf_path
    share = os.path.dirname(os.path.dirname(os.path.dirname(urdf)))
    root = ET.parse(urdf).getroot()
    links_ = {l.get("name"): l for l in root.iter("link")}
    materials = {m.get("name"): [float(v) for v in m.find("color").get("rgba").split()]
                 for m in root.iter("material") if m.find("color") is not None}
    joints = list(root.iter("joint"))
    child_of = {j.find("child").get("link") for j in joints}
    base = [n for n in links_ if n not in child_of][0]
    T = {base: X_base}
    pending = list(joints)
    while pending:
        rest = []
        for j in pending:
            p, c = j.find("parent").get("link"), j.find("child").get("link")
            if p not in T:
                rest.append(j)
                continue
            M = T[p] @ origin(j.find("origin"))
            if j.get("type") in ("revolute", "continuous", "prismatic"):
                ax = [float(v) for v in (j.find("axis").get("xyz") if j.find("axis") is not None else "1 0 0").split()]
                v = q.get(j.get("name"), 0.0)
                if j.get("type") == "prismatic":
                    D = np.eye(4)
                    D[:3, 3] = np.array(ax) * v
                    M = M @ D
                else:
                    M = M @ axis_angle(ax, v)
            T[c] = M
        if len(rest) == len(pending):
            break
        pending = rest
    global LAST_T
    LAST_T = T
    out = []
    for name, link in links_.items():
        if name not in T or (links is not None and name not in links):
            continue
        for vis in link.findall("visual"):
            g = vis.find("geometry")
            if g is None:
                continue
            Xv = T[name] @ origin(vis.find("origin"))
            if g.find("mesh") is not None:
                fn = g.find("mesh").get("filename")
                sc = [float(s) for s in g.find("mesh").get("scale", "1 1 1").split()]
                if fn.startswith("package://"):
                    pkg, rel = fn[len("package://"):].split("/", 1)
                    path = os.path.join(share, pkg, rel)
                    if not os.path.exists(path):
                        path = os.path.join(os.path.dirname(os.path.dirname(urdf)), rel)
                else:
                    path = fn.replace("file://", "")
                tris = mesh_tris(path, sc)
            elif g.find("box") is not None:
                tris = box_tris([float(s) for s in g.find("box").get("size").split()])
            elif g.find("cylinder") is not None:
                c = g.find("cylinder")
                tris = cyl_tris(float(c.get("radius")), float(c.get("length")))
            elif g.find("sphere") is not None:
                tris = sphere_tris(float(g.find("sphere").get("radius")))
            else:
                continue
            # the URDF's colour (rgba), as RViz shows it; the spec's color only for visuals without one
            mat = vis.find("material")
            col = None
            if mat is not None:
                col = ([float(x) for x in mat.find("color").get("rgba").split()] if mat.find("color") is not None
                       else materials.get(mat.get("name")))
            if col is None:
                col = list(color or (0.6, 0.6, 0.6)) + [1.0]
            if rgba is not None:
                col = list(rgba)
            w = tris @ Xv[:3, :3].T + Xv[:3, 3]
            out.append((w, col))
    return out, rm


def subtree(module, root_link):
    """Names of root_link and all links below it in the module's URDF"""
    rm = mc_rbdyn.get_robot_module(*module)
    urdf = rm.urdf_path.decode() if isinstance(rm.urdf_path, bytes) else rm.urdf_path
    kids = {}
    for j in ET.parse(urdf).getroot().iter("joint"):
        kids.setdefault(j.find("parent").get("link"), []).append(j.find("child").get("link"))
    out, todo = set(), [root_link]
    while todo:
        n = todo.pop()
        out.add(n)
        todo += kids.get(n, [])
    return out


def sample_index(log, state=None, time=None):
    if state is not None:
        ex = log["Executor_Main"]
        idx = [i for i, s in enumerate(ex) if s == state]
        if not idx:
            raise RuntimeError(f"state {state} not in log ({sorted(set(ex))})")
        return idx[-1], idx
    t = log["t"]
    return int(np.argmin(np.abs(np.array(t) - time))), None


_hinge0 = {}
_keep = []


def stance_hinge(module):
    """Legs 2/3 top hinge in the module's stance; logs recorded before 2026-12-14 measured l2TopMove / l3TopMove from it"""
    key = tuple(module)
    if key not in _hinge0:
        rm = mc_rbdyn.get_robot_module(*module)
        rs = mc_rbdyn.loadRobot(rm)
        _keep.append((rm, rs))
        r = rs.robot()
        _hinge0[key] = r.mbc.q[r.jointIndexByName("l2TopMove")][0] if r.hasJoint("l2TopMove") else 0.0
    return _hinge0[key]


def draw_panel(ax, p):
    if p["log"] not in _logs:
        _logs[p["log"]] = mc_log_ui.read_log(p["log"])
    log = _logs[p["log"]]
    i, _ = sample_index(log, p.get("state"), p.get("time"))
    tris, cols = [], []
    for r in p["robots"]:
        rm = mc_rbdyn.get_robot_module(*r["module"])
        order = [j.decode() if isinstance(j, bytes) else j for j in rm.ref_joint_order()]
        q = {}
        if r.get("prefix") is not None:
            pre = r["prefix"]
            for k, jn in enumerate(order):
                key = f"{pre}qOut_{k}"
                if key in log:
                    q[jn] = float(log[key][i])
            if p.get("old_hinges", True):  # log from before the top leg plates of legs 2/3 moved onto the legs
                for jn in ("l2TopMove", "l3TopMove"):
                    if jn in q:
                        q[jn] += stance_hinge(r["module"])
            if f"{pre}ff_qw" in log and not r.get("pose"):
                X = log_T(log, f"{pre}ff", i)
            else:
                X = np.eye(4)
                X[:3, 3] = r.get("pose", [0, 0, 0])
        else:
            X = np.eye(4)
            X[:3, 3] = r.get("pose", [0, 0, 0])
            for jn, v in r.get("q", {}).items():
                q[jn] = v
        rt, _ = robot_tris(r["module"], q, X, r.get("color"), r.get("rgba"))
        for w, c in rt:
            tris.append(w)
            cols.append(np.repeat([c], len(w), axis=0))
    c = np.array(p["center"])
    R = p["radius"]
    if p.get("ground") is not None:
        z = p["ground"]
        G = p.get("ground_tiles", 24)
        xs = np.linspace(c[0] - R, c[0] + R, G + 1)
        ys = np.linspace(c[1] - R, c[1] + R, G + 1)
        gt = []
        for a in range(G):
            for b in range(G):
                q0, q1, q2, q3 = [xs[a], ys[b], z], [xs[a + 1], ys[b], z], [xs[a + 1], ys[b + 1], z], [xs[a], ys[b + 1], z]
                gt += [[q0, q1, q2], [q0, q2, q3]]
        gt = np.array(gt)
        tris.insert(0, gt)
        cols.insert(0, np.repeat([[0.93, 0.93, 0.93, 1.0]], len(gt), axis=0))
    tris = np.concatenate(tris)
    cols = np.concatenate(cols)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    nn = np.linalg.norm(n, axis=1)
    ok = nn > 1e-12
    tris, cols, n = tris[ok], cols[ok], n[ok] / nn[ok][:, None]
    shade = 0.55 + 0.45 * np.abs(n @ LIGHT)
    if p.get("ground") is not None:
        shade[np.all(np.isclose(cols[:, :3], 0.93), axis=1)] = 1.0
    fc = np.clip(np.c_[cols[:, :3] * shade[:, None], cols[:, 3]], 0, 1)
    ec = fc.copy()
    ec[ec[:, 3] < 1, 3] = 0  # no edge lines on semi-transparent faces (they would show as a wireframe)
    pc = Poly3DCollection(tris, facecolors=fc, edgecolors=ec, linewidths=0.15)
    ax.add_collection3d(pc)
    if p.get("points"):
        pt = p["points"]
        pts = workspace_points(pt["npz"], pt["case"])
        X = log_T(log, f"{pt.get('frame_prefix', '')}ff", i)
        w = pts @ X[:3, :3].T + X[:3, 3]
        ax.scatter(w[:, 0], w[:, 1], w[:, 2], s=pt.get("size", 1.5), c=[pt.get("color", (0.2, 0.45, 0.9))],
                   alpha=pt.get("alpha", 0.15), depthshade=False, linewidths=0)
    if p.get("trace"):
        tr = p["trace"]
        _, idx = sample_index(log, tr.get("state"), None)
        e = tr["entry"]
        sfx = "_t" if f"{e}_tx" in log else "_"
        xyz = np.array([[float(log[f"{e}{sfx}{a}"][k]) for a in "xyz"] for k in idx[:: max(1, len(idx) // 600)]])
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        ax.plot(xyz[:, 0], xyz[:, 1], xyz[:, 2], color=tr.get("color", (0.1, 0.1, 0.1)), lw=1.2)
    ax.set_xlim(c[0] - R, c[0] + R)
    ax.set_ylim(c[1] - R, c[1] + R)
    ax.set_zlim(c[2] - R, c[2] + R)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(*p.get("view", [20, -60]))
    ax.set_axis_off()
    if p.get("title"):
        ax.set_title(p["title"], fontsize=11, y=0.95)


def workspace_points(npz, case):
    d = np.load(npz, allow_pickle=True)
    header = json.loads(str(d["header"]))
    occ = d[f"occ_{case}"].astype(bool)
    v = float(header["voxel"])
    o = np.asarray(header["origin"], float)
    pad = np.pad(occ, 1)
    inner = pad[2:, 1:-1, 1:-1] & pad[:-2, 1:-1, 1:-1] & pad[1:-1, 2:, 1:-1] & pad[1:-1, :-2, 1:-1] & pad[1:-1, 1:-1, 2:] & pad[1:-1, 1:-1, :-2]
    idx = np.argwhere(occ & ~inner)
    return o + (idx + 0.5) * v


def main():
    spec = json.load(open(sys.argv[1]))
    panels = spec["panels"]
    w, h = spec.get("size", [4 * len(panels), 4])
    fig = plt.figure(figsize=(w, h), dpi=spec.get("dpi", 130))
    for k, p in enumerate(panels):
        ax = fig.add_subplot(1, len(panels), k + 1, projection="3d")
        draw_panel(ax, p)
    plt.subplots_adjust(left=0, right=1, bottom=0, top=1, wspace=0)
    fig.savefig(spec["out"], bbox_inches="tight", pad_inches=0.05, facecolor="white")
    from PIL import Image, ImageChops
    im = Image.open(spec["out"]).convert("RGB")
    bbox = ImageChops.difference(im, Image.new("RGB", im.size, "white")).getbbox()
    if bbox:
        m = spec.get("margin", 20)
        im = im.crop((max(0, bbox[0] - m), max(0, bbox[1] - m), min(im.width, bbox[2] + m), min(im.height, bbox[3] + m)))
        im.save(spec["out"], optimize=True)
    print("wrote", spec["out"], im.size)


if __name__ == "__main__":
    main()
