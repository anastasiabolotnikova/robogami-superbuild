"""anim.py: robogami_small from flat, open leg chains to the middle posture (chains closed), one PNG per frame"""
import sys, numpy as np
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import pose
J = ["l1", "l2", "l3", "x_l1roty", "x_l2roty", "x_l3roty", "l1topBase", "l2TopMove", "l3TopMove"]
start = dict(zip(J, [0, 0, 0, 0.1, 0.1, 0.1, 0, 0, 0]))
middle = dict(zip(J, [0.518918] * 3 + [1.812955] * 3 + [0.80972, 0.80972, 0.80972]))
FPS, HOLD0, MOVE, HOLD1 = 15, 0.8, 3.5, 1.2
n = int(MOVE * FPS)
for k in range(n + 1):
    s = k / n; s = s * s * s * (s * (6 * s - 15) + 10)  # smootherstep: zero velocity and acceleration at both ends
    q = {j: start[j] + s * (middle[j] - start[j]) for j in J}
    fig = plt.figure(figsize=(5, 4), dpi=110)
    ax = fig.add_axes([-0.2, -0.3, 1.4, 1.6], projection="3d")
    pose.draw(ax, q, view=(24, 55), center=(-0.07, 0, 0.07), R=0.19, ground=None)
    fig.savefig(f"f_{k:03d}.png", facecolor="white"); plt.close(fig)
print(n + 1, "frames")
