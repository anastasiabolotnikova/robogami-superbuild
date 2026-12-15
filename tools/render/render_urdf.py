#!/usr/bin/env python3
"""Render Robogami URDFs side by side in their closed-chain stance (matplotlib, offscreen).

  render_urdf.py OUT.png PKG_DIR:TITLE[:LEG_ANGLE] ...
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from stl import mesh as stlmesh


PALETTE = [("top_leg_plate", (0.62, 0.64, 0.70)), ("leg_plate", (0.62, 0.64, 0.70)), ("leg", (0.90, 0.42, 0.28)),
           ("motor", (0.25, 0.25, 0.28)), ("base", (0.80, 0.82, 0.86)), ("top", (0.80, 0.82, 0.86)), ("", (0.6, 0.6, 0.6))]
LIGHT = np.array([0.4, -0.5, 0.77]) / np.linalg.norm([0.4, -0.5, 0.77])


def rpy_xyz(el):
    if el is None:
        return np.eye(4)
    xyz = [float(v) for v in el.get("xyz", "0 0 0").split()]
    r, p, y = [float(v) for v in el.get("rpy", "0 0 0").split()]
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3] = xyz
    return T


def axis_angle(axis, q):
    a = np.array(axis) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K
    return T


def render(ax, pkg, leg_angle):
    sys.path.insert(0, os.path.join(pkg, "src"))
    import importlib.util as u
    spec = u.spec_from_file_location("show_urdf", os.path.join(pkg, "src", "show_urdf.py"))
    su = u.module_from_spec(spec)
    spec.loader.exec_module(su)
    urdf_path = os.path.join(pkg, "urdf", "robogami_big.urdf")
    text = open(urdf_path).read()
    q = su.compute_stance(text, leg_angle)
    root = ET.fromstring(text)
    materials = {m.get("name"): [float(v) for v in m.find("color").get("rgba").split()]
                 for m in root.iter("material") if m.find("color") is not None}
    children = {}
    for j in root.iter("joint"):
        children.setdefault(j.find("parent").get("link"), []).append(j)
    links = {l.get("name"): l for l in root.iter("link")}
    child_links = {j.find("child").get("link") for j in root.iter("joint")}
    base = next(n for n in links if n not in child_links)
    poses = {base: np.eye(4)}
    stack = [base]
    while stack:
        p = stack.pop()
        for j in children.get(p, []):
            T = poses[p] @ rpy_xyz(j.find("origin"))
            if j.get("type") in ("revolute", "continuous"):
                axis = [float(v) for v in j.find("axis").get("xyz").split()]
                T = T @ axis_angle(axis, q.get(j.get("name"), 0.0))
            c = j.find("child").get("link")
            poses[c] = T
            stack.append(c)
    pts = []
    for name, link in links.items():
        for v in link.findall("visual"):
            m = v.find("geometry/mesh")
            if m is None:
                continue
            f = m.get("filename").replace("package://robogami_description/", pkg + "/")
            T = poses[name] @ rpy_xyz(v.find("origin"))
            tri = stlmesh.Mesh.from_file(f).vectors.reshape(-1, 3)
            tri = (T[:3, :3] @ tri.T).T + T[:3, 3]
            mat = v.find("material")
            rgba = materials.get(mat.get("name"), [0.6, 0.6, 0.6, 1]) if mat is not None else [0.6, 0.6, 0.6, 1]
            if mat is not None and mat.find("color") is not None:
                rgba = [float(x) for x in mat.find("color").get("rgba").split()]
            base_c = np.array(rgba[:3])
            V = tri.reshape(-1, 3, 3)
            n = np.cross(V[:, 1] - V[:, 0], V[:, 2] - V[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
            shade = 0.45 + 0.55 * np.abs(n @ LIGHT)
            cols = np.c_[np.clip(base_c[None, :] * shade[:, None], 0, 1), np.full(len(shade), rgba[3])]
            ax.add_collection3d(Poly3DCollection(V * 1000, facecolors=cols, edgecolor="none"))
            pts.append(tri * 1000)
    top_h = (poses["topCenter"][2, 3] if "topCenter" in poses else float("nan")) * 1000
    return np.vstack(pts), top_h, math.degrees(q["l1"])


def main():
    out, specs = sys.argv[1], sys.argv[2:]
    fig = plt.figure(figsize=(4.2 * len(specs), 4.2))
    allpts, axes, titles = [], [], []
    for i, s in enumerate(specs):
        parts = s.split("|")
        pkg, title = parts[0], parts[1]
        leg = float(parts[2]) if len(parts) > 2 else None
        ax = fig.add_subplot(1, len(specs), i + 1, projection="3d")
        P, h, l1 = render(ax, pkg, leg)
        allpts.append(P)
        axes.append(ax)
        titles.append(f"{title}\nmotors at {l1:.0f}°, top plate {h:.0f} mm high")
    P = np.vstack(allpts)
    lo, hi = P.min(0), P.max(0)
    c, r = (lo + hi) / 2, (hi - lo).max() / 2
    for ax, t in zip(axes, titles):
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); z0, z1 = lo[2] - 0.05 * r, hi[2] + 0.1 * r
        ax.set_zlim(z0, z1)
        ax.set_box_aspect((2 * r, 2 * r, z1 - z0))
        ax.view_init(elev=10, azim=-60)
        ax.set_axis_off()
        ax.set_title(t, fontsize=11)
    for ax in axes:
        ax.set_title("")
    fig.subplots_adjust(left=0, right=1, bottom=0, top=1, wspace=0)
    fig.savefig(out, dpi=130)
    from PIL import Image, ImageChops, ImageDraw, ImageFont
    im = Image.open(out).convert("RGB")
    W, H = im.size
    tiles, n = [], len(axes)
    for k in range(n):
        tile = im.crop((k * W // n, 0, (k + 1) * W // n, H))
        bbox = ImageChops.difference(tile, Image.new("RGB", tile.size, "white")).getbbox()
        tiles.append(tile.crop(bbox))
    font = ImageFont.truetype("DejaVuSans.ttf", 18)
    pad, th = 30, 56
    tw = max(t.size[0] for t in tiles); hh = max(t.size[1] for t in tiles)
    canvas = Image.new("RGB", (n * tw + (n + 1) * pad, hh + th + 2 * pad), "white")
    d = ImageDraw.Draw(canvas)
    for k, (tile, title) in enumerate(zip(tiles, titles)):
        x = pad + k * (tw + pad)
        canvas.paste(tile, (x + (tw - tile.size[0]) // 2, pad + hh - tile.size[1]))
        for li, line in enumerate(title.split("\n")):
            w = d.textlength(line, font=font)
            d.text((x + (tw - w) / 2, pad + hh + 10 + li * 24), line, fill="black", font=font)
    canvas.save(out)


main()
