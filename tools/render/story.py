"""story.py OUTDIR [RUNS_DIR]: frames of the Robogami story, one PNG per frame (URDF colours, offscreen).

 A  big module from flat (open leg chains) to its middle posture (chains closed)
 B  medium, then small module lowered onto it (middle posture)
 C  the arm circles its end-effector (motors scripted, passive joints from mc_robogami's closed-chain solver)
 D  the torso fades in; the arm moves onto its Front surface (StretchOut-like posture of the recorded run)
 E  the cup appears at the end-effector
 F  recorded PBVSRobogamiController run (TorsoTiltPBVS): torso sways, the arm keeps the cup level
 G  the torso settles; the cup is swapped for a spoon
 H  the arm goes around to the torso's Back; a pot appears
 I  recorded TrajectoryRobogamiController run: figure-eight in the pot (3 modules)
 J  the human gets hips, legs and arms; a floor appears
 K  the arm goes down onto the left shin; a ball appears
 L  recorded HandoverRobogamiController run: above the ball, pick-up, lift
"""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from scipy.spatial.transform import Rotation as Rot, Slerp

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.expanduser("~/research/code/qp/workspace/devel/robot_modules/mc_robogami/workspace/scripts"))
import mc_log_ui
import mc_rbdyn
import render_scene as rs
import robogami_kinematics as rk

OUT = sys.argv[1]
FPS = 12
PERSON = os.environ.get("STORY_PERSON", "male")  # male or female (person_description)
ARCHIVE = os.path.expanduser("~/research/archive/robogami_scratch_2026-12-14")
RUNS = os.path.expanduser(sys.argv[2]) if len(sys.argv) > 2 else f"{ARCHIVE}/story_runs" + ("" if PERSON == "male" else f"_{PERSON}")  # pbvs/ traj8/ hand/
LOG = f"{RUNS}/pbvs/logs/pbvs-PBVSRobogamiController-latest.bin"
SHARE = os.path.expanduser("~/research/code/qp/workspace/devel/catkin_data_ws/install/share")
TORSO = ["object", f"{SHARE}/person_description", f"{PERSON}_torso"]
CUP = ["object", os.path.expanduser("~/research/code/qp/workspace/devel/controllers/pbvs_robogami_controller/description"), "cup"]
SIZES = ["big", "medium", "small"]
MODS = {v: [f"robogami_{v}"] for v in SIZES}
KIN = {v: rk.Module(f"{SHARE}/robogami_description/urdf/robogami_{v}.urdf") for v in SIZES}
MIDDLE = {"big": 0.546450, "medium": 0.546450, "small": 0.518918}  # mc_robogami's middle posture (motor angle)
VIEW = (20, 50)
F0, F1 = 10.0, 12.5  # recorded run: TorsoTiltPBVS from 10 s
SPEED = 0.2  # log playback speed (slow motion)

log = mc_log_ui.read_log(LOG)
lt = np.array(log["t"])
ORDER = {}
for v in SIZES:
    rm = mc_rbdyn.get_robot_module(*MODS[v])
    ORDER[v] = [j.decode() if isinstance(j, bytes) else j for j in rm.ref_joint_order()]


def ease(s):
    s = min(max(s, 0.0), 1.0)
    return min(s * s * s * (s * (6 * s - 15) + 10), 1.0)  # rounding can overshoot 1


def solved(v, motors):
    """Closed-chain joint vector of module v for its three motor angles"""
    s = KIN[v].solve(np.asarray([motors], float))
    assert s["closed"][0], (v, motors)
    q = dict(zip(rk.MOTORS, map(float, motors)))
    q.update({n: float(s["p"][0, k]) for k, n in enumerate(rk.PASSIVE)})
    q.update({n: float(s["hinge"][n][0]) for n in ("l2TopMove", "l3TopMove")})
    return q


def logged(i, k, v):
    return {jn: float(log[f"robogami_{k}_qOut_{j}"][i]) for j, jn in enumerate(ORDER[v])}


def li(t):
    return int(np.argmin(np.abs(lt - t)))


def T_xyz(x, y, z):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


# where things are: the recorded run at F0 (torso at the origin, arm on its Front)
i0 = li(F0)
T_torso0 = rs.log_T(log, "ff", i0)
T_mount = rs.log_T(log, "robogami_1_ff", i0)          # arm base on the torso
MOT0 = {v: [logged(i0, k + 1, v)[m] for m in rk.MOTORS] for k, v in enumerate(SIZES)}
T_ground = T_xyz(0.42, 0.05, -0.42)                     # where the arm is built, in front of and below the chest


def stack(qs, T_base):
    """[(module, q, T)] of the arm, each module's base on the topCenter of the one below; also the endEffector"""
    out = []
    T = T_base
    for v in SIZES:
        if v not in qs:
            break
        out.append((MODS[v], qs[v], T))
        rs.robot_tris(MODS[v], qs[v], T, None)
        T = rs.LAST_T["topCenter"]
    return out, rs.LAST_T.get("endEffector")


# ------------------------------------------------------------------ the scenes: t (s) -> [(module, q, T, alpha)]
FLAT = {"x_l1roty": 0.1, "x_l2roty": 0.1, "x_l3roty": 0.1}
MID_Q = {v: solved(v, [MIDDLE[v]] * 3) for v in SIZES}


def scene_A(s):  # flat -> middle, joint space
    a = ease(s)
    q = {n: FLAT.get(n, 0.0) + a * (MID_Q["big"][n] - FLAT.get(n, 0.0)) for n in MID_Q["big"]}
    return [(MODS["big"], q, T_ground, 1.0)]


def scene_B(s):  # medium then small lowered on top
    items, _ = stack({"big": MID_Q["big"]}, T_ground)
    out = [(m, q, T, 1.0) for m, q, T in items]
    T_top = rs.LAST_T["topCenter"]
    for k, v in enumerate(("medium", "small")):
        u = (s - 0.5 * k) / 0.5
        if u <= 0:
            break
        a = ease(u)
        T = T_xyz(0, 0, 0.10 * (1 - a)) @ T_top
        out.append((MODS[v], MID_Q[v], T, min(1.0, 2.5 * u)))
        rs.robot_tris(MODS[v], MID_Q[v], T_top, None)
        T_top = rs.LAST_T["topCenter"]
    return out


C_DUR, C_AMP = 6.0, 0.28


def motors_C(v, t):
    w = math.sin(math.pi * min(max(t / C_DUR, 0), 1)) ** 2  # amplitude window: 0 -> 1 -> 0
    ph = 2 * math.pi * 1.0 * t / C_DUR * 1.5
    return [MIDDLE[v] + C_AMP * w * math.cos(ph - 2 * math.pi * j / 3) for j in range(3)]


def scene_C(t):
    qs = {v: solved(v, motors_C(v, t)) for v in SIZES}
    items, _ = stack(qs, T_ground)
    return [(m, q, T, 1.0) for m, q, T in items]


D_FADE, D_MOVE = 1.6, 3.0  # torso fade waits 0.8 s for the camera to settle
key = Slerp([0, 1], Rot.from_matrix([T_ground[:3, :3], T_mount[:3, :3]]))


def scene_D(t):
    out = [(TORSO, {}, T_torso0, ease((t - 0.8) / (D_FADE - 0.8)))]
    a = ease((t - D_FADE) / D_MOVE)
    T = np.eye(4)
    T[:3, :3] = key([a])[0].as_matrix()
    p0, p1 = T_ground[:3, 3], T_mount[:3, 3]
    T[:3, 3] = p0 + a * (p1 - p0) + np.array([0, 0, 0.12]) * math.sin(math.pi * a)  # a small lift on the way
    qs = {v: solved(v, [MIDDLE[v] + a * (m - MIDDLE[v]) for m in MOT0[v]]) for v in SIZES}
    items, _ = stack(qs, T)
    return out + [(m, q, T, 1.0) for m, q, T in items]


def scene_E(t):
    out = scene_D(D_FADE + D_MOVE)
    _, T_ee = stack({v: solved(v, MOT0[v]) for v in SIZES}, T_mount)
    a = ease(t / 0.8)
    return out + [(CUP, {}, T_xyz(0, 0, 0.08 * (1 - a)) @ T_ee, a)]


def scene_F(t):
    i = li(F0 + SPEED * t)
    out = [(TORSO, {}, rs.log_T(log, "ff", i), 1.0)]
    for k, v in enumerate(SIZES):
        out.append((MODS[v], logged(i, k + 1, v), rs.log_T(log, f"robogami_{k + 1}_ff", i), 1.0))
    return out + [(CUP, {}, rs.log_T(log, "cup_ff", i), 1.0)]


# ------------------------------------------------------------------ G..L: spoon, stirring on the back, full body, ball pick-up
MALE = ["env", f"{SHARE}/person_description", PERSON]  # the whole human
BALL = ["object", os.path.expanduser("~/research/code/qp/workspace/devel/controllers/handover_robogami_controller/description"), "ball"]
tlog = mc_log_ui.read_log(f"{RUNS}/traj8/logs/mc-control-TrajectoryRobogamiController-latest.bin")  # 3 modules, eight
hlog = mc_log_ui.read_log(f"{RUNS}/hand/logs/mc-control-HandoverRobogamiController-latest.bin")
I0, I1 = 4.63, 14.63  # trajectory run: Stir from 4.63 s (2 s ramp, then 6 s per eight)
L_SPEED = 1.5  # handover run played faster: AboveBall, PickUp, Lift, Handover, TouchBall (the hand reaches the ball)


def idx(lg, t):
    return int(np.argmin(np.abs(np.asarray(lg["t"]) - t)))


def q_of(lg, i, pre, module):
    rm = mc_rbdyn.get_robot_module(*module)
    order = [j.decode() if isinstance(j, bytes) else j for j in rm.ref_joint_order()]
    return {jn: float(lg[f"{pre}qOut_{k}"][i]) for k, jn in enumerate(order) if f"{pre}qOut_{k}" in lg}


q_male = lambda i: q_of(hlog, i, "", MALE)
_ex = list(hlog["Executor_Main"])
_tt = np.asarray(hlog["t"])
L0 = 0.0
L1 = min(float(_tt[_ex.index("TouchBall")]) + 8.0, float(_tt[-1]))  # TouchBall settles in about 7.5 s
if os.environ.get("STORY_NO_TOUCH"):  # stop when the ball is offered (before the human reaches)
    L1 = float(_tt[_ex.index("TouchBall")])


def human_pose(q):
    """The handover controller's human: identity orientation, lowest sole (LeftFoot / RightFoot surface) at z = 0"""
    import xml.etree.ElementTree as ET
    rsdf = ET.parse(f"{SHARE}/person_description/rsdf/{PERSON}/{PERSON}.rsdf").getroot()
    rs.robot_tris(MALE, q, np.eye(4), None)
    z = []
    for el in rsdf:
        if el.get("name") in ("LeftFoot", "RightFoot"):
            z.append((rs.LAST_T[el.get("link")] @ rs.origin(el.find("origin")))[2, 3])
    return T_xyz(0, 0, -min(z))


MALE_POSE = human_pose(q_male(0))
print("human base height", round(float(MALE_POSE[2, 3]), 4))
rs.robot_tris(MALE, q_male(0), MALE_POSE, None)
W_h = T_torso0 @ np.linalg.inv(rs.LAST_T["torso"])            # handover world -> story world (torsos coincide)
W_t = T_torso0 @ np.linalg.inv(rs.log_T(tlog, "ff", idx(tlog, I0)))  # trajectory world -> story world


def arm_logged(lg, i, W):
    """[(module, q, T, 1)] of the logged arm in the story world, and its endEffector"""
    out = []
    for k, v in enumerate(SIZES):
        T = W @ rs.log_T(lg, f"robogami_{k + 1}_ff", i)
        q = q_of(lg, i, f"robogami_{k + 1}_", MODS[v])
        out.append((MODS[v], q, T, 1.0))
    rs.robot_tris(*out[-1][:3], None)
    return out, rs.LAST_T["endEffector"]


def motors_of(items):
    return {v: [items[k][1][m] for m in rk.MOTORS] for k, v in enumerate(SIZES)}


def frame_in(T_ref, T):
    return np.linalg.inv(T_ref) @ T


def Rz(a):
    T = np.eye(4)
    T[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return T


def swing(Ma, Mb, a, out=0.15, up=0.0, turn=None):
    """Base pose (torso frame) going around the torso's vertical axis from Ma to Mb, pushed out by `out` mid-way"""
    ta, tb = math.atan2(Ma[1, 3], Ma[0, 3]), math.atan2(Mb[1, 3], Mb[0, 3])
    d = turn if turn is not None else (tb - ta + math.pi) % (2 * math.pi) - math.pi
    A, B = Rz(-ta) @ Ma, Rz(-ta - d) @ Mb
    M = np.eye(4)
    M[:3, :3] = Slerp([0, 1], Rot.from_matrix([A[:3, :3], B[:3, :3]]))([a])[0].as_matrix()
    M[:3, 3] = A[:3, 3] + a * (B[:3, 3] - A[:3, 3])
    s = math.sin(math.pi * a)
    return Rz(ta + a * d) @ T_xyz(out * s, 0, up * s) @ M


def arm_built(motors, T_base):
    qs = {v: solved(v, motors[v]) for v in SIZES}
    items, ee = stack(qs, T_base)
    return [(m, q, T, 1.0) for m, q, T in items], ee


def lerp_motors(m0, m1, a):
    return {v: [x + a * (y - x) for x, y in zip(m0[v], m1[v])] for v in SIZES}


# props: spoon (wooden, hangs straight down from the end-effector) and pot, as raw triangles
def ellipsoid(rx, ry, rz):
    return rs.sphere_tris(1.0, 12) * np.array([rx, ry, rz])


_ti = idx(tlog, I0)
_, _ee = arm_logged(tlog, _ti, W_t)
_d = _ee[:3, :3].T @ np.array([0, 0, -1.0])          # world down, in the end-effector frame at the stirring start
_z = _d / np.linalg.norm(_d)
_x = np.cross(_z, [1, 0, 0] if abs(_z[0]) < 0.9 else [0, 1, 0])
_x /= np.linalg.norm(_x)
R_SP = np.eye(4)
R_SP[:3, :3] = np.c_[_x, np.cross(_z, _x), _z]
SPOON_L = 0.15
SPOON = np.concatenate([rs.cyl_tris(0.004, SPOON_L, 12) + [0, 0, SPOON_L / 2],
                        ellipsoid(0.015, 0.006, 0.026) + [0, 0, SPOON_L + 0.018]])
SPOON_C = (0.72, 0.52, 0.30, 1.0)
POT_R, POT_TOP, POT_BOT = 0.09, -0.07, -0.20  # pot below the stirring plane (the end-effector height)


def pot_tris(n=48):
    a = np.linspace(0, 2 * np.pi, n + 1)
    tris = []
    for i in range(n):
        p0 = [POT_R * math.cos(a[i]), POT_R * math.sin(a[i])]
        p1 = [POT_R * math.cos(a[i + 1]), POT_R * math.sin(a[i + 1])]
        tris += [[p0 + [POT_BOT], p1 + [POT_BOT], p1 + [POT_TOP]], [p0 + [POT_BOT], p1 + [POT_TOP], p0 + [POT_TOP]],
                 [[0, 0, POT_BOT], p0 + [POT_BOT], p1 + [POT_BOT]]]
    return np.array(tris)


POT = pot_tris()
POT_C = (0.55, 0.57, 0.62, 0.55)
_px = np.nanmean([[float(tlog[f"Stir_target_{c}"][i]) for c in "xyz"] for i in range(_ti, idx(tlog, I1))], axis=0)
POT_T = W_t @ T_xyz(_px[0], _px[1], _ee[2, 3])
FLOOR_Z = (W_h @ T_xyz(0, 0, 0))[2, 3]


def floor_tris(c, half=0.8, n=16):
    xs = np.linspace(-half, half, n + 1)
    tris = []
    for i in range(n):
        for j in range(n):
            x0, x1, y0, y1 = xs[i], xs[i + 1], xs[j], xs[j + 1]
            tris += [[[x0, y0, 0], [x1, y0, 0], [x1, y1, 0]], [[x0, y0, 0], [x1, y1, 0], [x0, y1, 0]]]
    return np.array(tris)


FLOOR = floor_tris(None)
FLOOR_T = T_xyz(0.0, 0.15, FLOOR_Z)
FLOOR_C = (0.86, 0.86, 0.86, 1.0)


def raw(tris, col, T, alpha):
    return ("raw", (tris, col), T, alpha)


def spoon(ee, alpha):
    return raw(SPOON, SPOON_C, ee @ R_SP, alpha)


# end of F, the arm and cup as logged
_iF = li(F1)
T_torsoF = rs.log_T(log, "ff", _iF)
G_SETTLE, G_SWAP = 1.5, 1.2


def scene_G(t):  # the torso settles upright (all rigidly), then the cup is swapped for the spoon
    a = ease(t / G_SETTLE)
    D = T_torso0 @ np.linalg.inv(T_torsoF)
    W = np.eye(4)
    W[:3, :3] = Slerp([0, 1], Rot.from_matrix([np.eye(3), D[:3, :3]]))([a])[0].as_matrix()
    W[:3, 3] = a * D[:3, 3]
    out = [(m, q, W @ T, al) for m, q, T, al in scene_F((F1 - F0) / SPEED) if m is not CUP]
    _, ee = stack({v: out[k + 1][1] for k, v in enumerate(SIZES)}, out[1][2])
    u = t - G_SETTLE
    out.append((CUP, {}, W @ rs.log_T(log, "cup_ff", _iF), 1 - ease(u / 0.6)))
    out.append(spoon(ee, ease((u - 0.4) / 0.6)))
    return out


_G_end = scene_G(G_SETTLE + G_SWAP)
H_DUR = 4.0
M_front = frame_in(T_torso0, _G_end[1][2])
M_back = frame_in(T_torso0, arm_logged(tlog, _ti, W_t)[0][0][2])
MOT_G = {v: [_G_end[k + 1][1][m] for m in rk.MOTORS] for k, v in enumerate(SIZES)}
MOT_I = motors_of(arm_logged(tlog, _ti, W_t)[0])


def scene_H(t):  # the arm goes around the left side of the torso to its Back; the pot appears
    a = ease(t / H_DUR)
    items, ee = arm_built(lerp_motors(MOT_G, MOT_I, a), T_torso0 @ swing(M_front, M_back, a, turn=math.pi))
    return [(TORSO, {}, T_torso0, 1.0)] + items + [spoon(ee, 1.0), raw(POT, POT_C, POT_T, ease((t - H_DUR + 1.2) / 1.0))]


def scene_I(t):  # recorded TrajectoryRobogamiController run: figure-eight in the pot
    items, ee = arm_logged(tlog, idx(tlog, I0 + t), W_t)
    return [(TORSO, {}, T_torso0, 1.0)] + items + [spoon(ee, 1.0), raw(POT, POT_C, POT_T, 1.0)]


_I_end, _ee_I = arm_logged(tlog, idx(tlog, I1), W_t)
J_DUR = 2.4
T_male = W_h @ MALE_POSE
_hi = idx(hlog, L0)
_L0_arm, _ = arm_logged(hlog, _hi, W_h)
T_ball0 = W_h @ rs.log_T(hlog, "ball_ff", _hi)


def scene_J(t):  # spoon and pot go; the human gets hips, legs, arms and a floor
    a = ease((t - 0.5) / 1.4)
    out = [] if a >= 1 else [(TORSO, {}, T_torso0, 1.0)]
    out += [(MALE, q_male(_hi), T_male, a), raw(FLOOR, FLOOR_C, FLOOR_T, a)]
    f = 1 - ease(t / 0.6)
    return out + _I_end + [spoon(_ee_I, f), raw(POT, POT_C, POT_T, f)]


K_DUR = 4.5
M_shin = frame_in(T_torso0, _L0_arm[0][2])
M_backI = frame_in(T_torso0, _I_end[0][2])
MOT_K0, MOT_L = motors_of(_I_end), motors_of(_L0_arm)


def scene_K(t):  # the arm goes from the back, around the left side, down onto the left shin; the ball appears
    a = ease(t / K_DUR)
    items, _ = arm_built(lerp_motors(MOT_K0, MOT_L, a), T_torso0 @ swing(M_backI, M_shin, a, out=0.2))
    return [(MALE, q_male(_hi), T_male, 1.0), raw(FLOOR, FLOOR_C, FLOOR_T, 1.0)] + items + \
        [(BALL, {}, T_ball0, ease((t - K_DUR + 1.5) / 1.0))]


MARK = np.array([[[0, 0, 0], [0.001, 0, 0], [0, 0.001, 0]]])


def scene_L(t):  # recorded HandoverRobogamiController run: above the ball, pick it up, lift it
    i = idx(hlog, L0 + t)
    items, _ = arm_logged(hlog, i, W_h)
    rs.robot_tris(MALE, q_male(i), T_male, None)
    palm = ("mark", (MARK, (1, 1, 1, 1)), rs.LAST_T["LHandLink"], 0.02)  # invisible: keeps the left hand in the frame
    return [(MALE, q_male(i), T_male, 1.0), raw(FLOOR, FLOOR_C, FLOOR_T, 1.0)] + items + \
        [(BALL, {}, W_h @ rs.log_T(hlog, "ball_ff", i), 1.0), palm]


SCENES = [("A", 3.5, lambda t: scene_A(t / 3.5)), ("A", 0.5, lambda t: scene_A(1.0)),
          ("B", 2.5, lambda t: scene_B(t / 2.5)), ("B", 0.4, lambda t: scene_B(1.0)),
          ("C", C_DUR, scene_C), ("C", 0.3, lambda t: scene_C(C_DUR)),
          ("D", D_FADE + D_MOVE, scene_D), ("E", 1.2, scene_E),
          ("F", (F1 - F0) / SPEED, scene_F), ("F", G_SETTLE + G_SWAP, scene_G),
          ("H", H_DUR, scene_H), ("I", I1 - I0, scene_I), ("J", J_DUR, scene_J),
          ("K", K_DUR, scene_K), ("L", (L1 - L0) / L_SPEED, lambda t: scene_L(L_SPEED * t)), ("L", 1.0, lambda t: scene_L(L1 - L0))]
# camera per scene: view (elevation, azimuth), what the bounding box ignores, radius factor, seconds to ease in
BIG = (TORSO, MALE)
CAM = {"A": ((20, 50), (), 1.02, 0.8), "B": ((20, 50), (), 1.02, 0.8), "C": ((20, 50), (), 1.02, 0.8),
       "D": ((20, 50), (), 1.02, 0.8), "E": ((20, 50), BIG, 1.1, 0.8), "F": ((20, 50), BIG, 1.1, 0.8),
       "H": ((20, 150), (), 1.02, H_DUR), "I": ((22, 150), BIG, 1.1, 0.8),
       "J": ((12, 75), ("raw",), 1.0, J_DUR), "K": ((12, 75), ("raw",), 1.0, 0.8),
       "L": ((15, 75), ("raw", MALE), 1.4, 1.2)}
SHARED = ["EF"]


def frames():
    for name, dur, f in SCENES:
        for k in range(int(round(dur * FPS))):
            yield name, f(k / FPS)


def geometry(items, skip=()):
    tris, cols = [], []
    for mod, q, T, alpha in items:
        if alpha <= 0.01 or any(mod is s or mod == s for s in skip):
            continue
        if mod in ("raw", "mark"):
            w, c = q
            out = [((T[:3, :3] @ w.reshape(-1, 3).T).T.reshape(w.shape) + T[:3, 3], c)]
        else:
            out, _ = rs.robot_tris(mod, q, T, None)
        for w, c in out:
            c = list(c)
            c[3] *= alpha
            tris.append(w)
            cols.append(np.repeat([c], len(w), axis=0))
    return np.concatenate(tris), np.concatenate(cols)


# ------------------------------------------------------------------ camera: bounding box per scene, eased between
print("pass 1: framing")
boxes = {}
for name, items in frames():
    V, _ = geometry(items, CAM[name][1])
    V = V.reshape(-1, 3)
    lo, hi = V.min(0), V.max(0)
    b = boxes.get(name)
    boxes[name] = (lo, hi) if b is None else (np.minimum(b[0], lo), np.maximum(b[1], hi))
for group in SHARED:
    lo = np.min([boxes[n][0] for n in group], axis=0)
    hi = np.max([boxes[n][1] for n in group], axis=0)
    for n in group:
        boxes[n] = (lo, hi)
cam = {n: ((lo + hi) / 2, 0.5 * (hi - lo).max() * CAM[n][2]) for n, (lo, hi) in boxes.items()}

print("pass 2: drawing")
EVERY = int(os.environ.get("STORY_EVERY", "1"))  # preview: draw every n-th frame only
FROM = int(os.environ.get("STORY_FROM", "0"))  # redraw only from this frame on
os.makedirs(OUT, exist_ok=True)
prev, since = None, 0
cur_c, cur_r = cam["A"]
cur_v = np.array(CAM["A"][0], float)
from_c, from_r, from_v = cur_c, cur_r, cur_v
for n, (name, items) in enumerate(frames()):
    if name != prev:
        from_c, from_r, from_v, since, prev = cur_c, cur_r, cur_v, 0, name
    a = ease(since / (CAM[name][3] * FPS))
    cur_c = from_c + a * (cam[name][0] - from_c)
    cur_r = from_r + a * (cam[name][1] - from_r)
    cur_v = from_v + a * (np.array(CAM[name][0], float) - from_v)
    since += 1
    if n % EVERY or n < FROM:
        continue
    tris, cols = geometry(items)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    nn = np.linalg.norm(nrm, axis=1)
    ok = nn > 1e-12
    tris, cols, nrm = tris[ok], cols[ok], nrm[ok] / nn[ok][:, None]
    shade = 0.55 + 0.45 * np.abs(nrm @ rs.LIGHT)
    fc = np.clip(np.c_[cols[:, :3] * shade[:, None], cols[:, 3]], 0, 1)
    fig = plt.figure(figsize=(5.2, 5.2), dpi=100)
    ax = fig.add_axes([-0.12, -0.12, 1.24, 1.24], projection="3d")
    ax.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolors=fc, linewidths=0.15))
    ax.set_xlim(cur_c[0] - cur_r, cur_c[0] + cur_r)
    ax.set_ylim(cur_c[1] - cur_r, cur_c[1] + cur_r)
    ax.set_zlim(cur_c[2] - cur_r, cur_c[2] + cur_r)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(*cur_v)
    ax.set_axis_off()
    fig.savefig(f"{OUT}/f_{n:04d}.png", facecolor="white")
    plt.close(fig)
    if n % 50 == 0:
        print(n, name, flush=True)
print(n + 1, "frames")
