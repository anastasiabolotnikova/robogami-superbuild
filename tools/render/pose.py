"""pose.py OUT.png 'title|{json q}' ... : robogami_small at fixed joint values, URDF colours"""
import sys, json, numpy as np
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import render_scene as rs
def draw(ax, q, view=(22, -60), center=(0, 0, 0.04), R=0.1, title=None, ground=0.0):
    out, _ = rs.robot_tris(["robogami_small"], q, np.eye(4), None)
    tris = np.concatenate([w for w, _ in out]); cols = np.concatenate([np.repeat([c], len(w), 0) for w, c in out])
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]); nn = np.linalg.norm(n, axis=1); ok = nn > 1e-12
    tris, cols, n = tris[ok], cols[ok], n[ok] / nn[ok][:, None]
    shade = 0.55 + 0.45 * np.abs(n @ rs.LIGHT)
    fc = np.clip(np.c_[cols[:, :3] * shade[:, None], cols[:, 3]], 0, 1)
    c = np.array(center)
    G = 24; xs = np.linspace(c[0] - R, c[0] + R, G + 1); ys = np.linspace(c[1] - R, c[1] + R, G + 1)
    gt = np.array([t for a in range(G) for b in range(G) for t in (
        [[xs[a], ys[b], ground], [xs[a + 1], ys[b], ground], [xs[a + 1], ys[b + 1], ground]],
        [[xs[a], ys[b], ground], [xs[a + 1], ys[b + 1], ground], [xs[a], ys[b + 1], ground]])])
    if ground is not None:
        tris = np.concatenate([gt, tris])
        fc = np.concatenate([np.repeat([[0.93, 0.93, 0.93, 1]], len(gt), 0), fc])
    ax.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolors=fc, linewidths=0.15))
    ax.set_xlim(c[0] - R, c[0] + R); ax.set_ylim(c[1] - R, c[1] + R); ax.set_zlim(c[2] - R, c[2] + R)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(*view); ax.set_axis_off()
    if title: ax.set_title(title, fontsize=10)
if __name__ == "__main__":
    import os; GROUND = float(os.environ.get("GROUND", 0))
    items = [a.split("|", 1) for a in sys.argv[2:]]
    fig = plt.figure(figsize=(4 * len(items), 4), dpi=100)
    for k, (t, q) in enumerate(items):
        draw(fig.add_subplot(1, len(items), k + 1, projection="3d"), json.loads(q), title=t, R=0.17, center=(-0.08, 0, 0.03), ground=GROUND)
    fig.savefig(sys.argv[1], facecolor="white")
