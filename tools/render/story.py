"""story.py OUTDIR [RUNS_DIR]: frames of the Robogami story, one PNG per frame (URDF colours, offscreen).

 A  big module from flat (open leg chains) to its middle posture (chains closed)
 B  medium, then small module lowered onto it (middle posture)
 P  all modules to compact (a line beside the arm: its length), to stretched (a second line), back to middle
 C  the arm circles its end-effector (motors scripted, passive joints from mc_robogami's closed-chain solver)
 D  the torso fades in; the arm moves onto its Front surface (StretchOut-like posture of the recorded run)
 E  the cup appears at the end-effector
 F  recorded PBVSRobogamiController run (TorsoTiltPBVS): torso sways, the arm keeps the cup level (its first tilt slowed)
 G  the torso settles; the cup is swapped for a spoon
 H  the arm goes around to the torso's Back; a pot appears
 I  recorded TrajectoryRobogamiController run: figure-eight in the pot (3 modules), played I_SPEED x
 J  the human gets hips, legs and arms; a floor and the ball on it appear (and the leg-mounted title)
 K  the arm goes down onto the left shin
 L  recorded HandoverRobogamiController run: above the ball, pick-up, lift, hand-over; the human takes the ball and
    straightens up
 M  the human, ball and floor fade; the arm goes back to where it was built, the medium and small modules fading on
    the way, the big module arriving in its middle posture
 Z  A backwards (the big module opens flat): the GIF loops; no title in M and Z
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
FULL = bool(os.environ.get("STORY_FULL"))  # the whole human in every scene (not just the torso until J)
_rgba = os.environ.get("STORY_PERSON_RGBA")  # "r,g,b,a": one colour for the human instead of the URDF's
PERSON_RGBA = [float(v) for v in _rgba.split(",")] if _rgba else None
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
F_SLOW, F_RAMP = 0.2, 3.0  # the torso's first tilt (27 deg in 0.1 s of the run) played at F_SLOW x SPEED, eased to
# SPEED over F_RAMP s
F_DUR = F_RAMP + (F1 - F0 - SPEED * F_RAMP * (1 + F_SLOW) / 2) / SPEED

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
# STORY_STANDOFF=DEPTH (m): a standoff (person_description meshes/<person>/FrontStandoff.stl, scripts/make_standoff.py) on
# the chest in the torso tilt part (D to G), the arm (and cup) moved out DEPTH along the torso's x onto it (the recorded
# run's motion, shifted rigidly)
SO_DEPTH = float(os.environ.get("STORY_STANDOFF", "0"))


def on_standoff(T_torso, T):
    """Pose T (world) moved out SO_DEPTH along the torso's x (the torso at T_torso)"""
    return T_torso @ T_xyz(SO_DEPTH, 0, 0) @ np.linalg.inv(T_torso) @ T


T_mount = on_standoff(T_torso0, T_mount)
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


# P: mc_robogami's named postures (motor angle, all three motors alike; src/robogami_postures.h)
POSTURES = {"compact": {"big": 0.014, "medium": 0.014, "small": 0.014}, "middle": MIDDLE,
            "stretched": {"big": 1.0115, "medium": 1.0115, "small": 0.9595}}


def arm_at(motor):
    """The arm on the ground with every module at motor[size]; also its top (last module's topCenter)"""
    items, _ = stack({v: solved(v, [motor[v]] * 3) for v in SIZES}, T_ground)
    return [(m, q, T, 1.0) for m, q, T in items], rs.LAST_T["topCenter"]


ARM_LEN = {p: float(np.linalg.norm(arm_at(POSTURES[p])[1][:3, 3] - T_ground[:3, 3])) for p in ("compact", "stretched")}
print("arm length (Base to topCenter) cm:", {p: round(100 * v, 1) for p, v in ARM_LEN.items()})
_az = math.radians(VIEW[1])
RIGHT = np.array([-math.sin(_az), math.cos(_az), 0.0])  # to the right of the arm, as the camera sees it
# (start, duration) of each part of P: to compact, hold, to stretched, hold, back to middle, hold
P_STEPS = [("compact", 1.5), (None, 1.5), ("stretched", 2.0), (None, 1.8), ("middle", 1.5), (None, 0.4)]
P_DUR = sum(d for _, d in P_STEPS)


def length_line(posture, offset, alpha):
    """A line beside the arm from its base up to its top in the posture, with its length in cm"""
    p0 = T_ground[:3, 3] + offset * RIGHT
    p1 = p0 + T_ground[:3, 2] * ARM_LEN[posture]
    return ("line", (p0, p1, f"{posture}: {100 * ARM_LEN[posture]:.1f} cm"), None, alpha)


def scene_P(t):
    cur, t0, shown = dict(MIDDLE), 0.0, {}
    for target, d in P_STEPS:
        a = ease((t - t0) / d)
        if target:
            prev = dict(cur)
            cur = {v: prev[v] + a * (POSTURES[target][v] - prev[v]) for v in SIZES}
        if target in ARM_LEN:  # the line appears once the posture is reached; the previous one goes as the arm moves on
            shown = {k: min(v, 1 - ease((t - t0) / 0.4)) for k, v in shown.items()}
            shown[target] = ease((t - t0 - d + 0.1) / 0.5)
        if target == "middle":  # the lines go on the way back
            shown = {k: min(v, 1 - a) for k, v in shown.items()}
        if t < t0 + d:
            break
        t0 += d
    items, _ = arm_at(cur)
    return items + [length_line(p, 0.14, shown.get(p, 0.0)) for p in ("compact", "stretched")]


C_DUR, C_AMP = 6.0 / 1.3, 0.28  # 1.5 turns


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


def standoff(T_torso, alpha):
    return [raw(SO_TRIS, SO_C, T_torso, alpha)] if SO_DEPTH else []


M_SO = np.linalg.inv(T_mount) @ T_torso0  # the standoff's mesh frame (torso) in the arm base's frame on the mount


def standoff_on_arm(T_base, alpha):
    """The standoff under the arm's base (the base at T_base), as when mounted"""
    return standoff(T_base @ M_SO, alpha)


def scene_D(t):
    out = [(TORSO, {}, T_torso0, ease((t - 0.8) / (D_FADE - 0.8)))]
    a = ease((t - D_FADE) / D_MOVE)
    T = np.eye(4)
    T[:3, :3] = key([a])[0].as_matrix()
    p0, p1 = T_ground[:3, 3], T_mount[:3, 3]
    T[:3, 3] = p0 + a * (p1 - p0) + np.array([0, 0, 0.12]) * math.sin(math.pi * a)  # a small lift on the way
    qs = {v: solved(v, [MIDDLE[v] + a * (m - MIDDLE[v]) for m in MOT0[v]]) for v in SIZES}
    items, _ = stack(qs, T)
    # the standoff appears under the arm's base before it moves, and goes onto the chest with it
    return out + standoff_on_arm(T, ease(t / 0.8)) + [(m, q, T, 1.0) for m, q, T in items]


def scene_E(t):
    out = scene_D(D_FADE + D_MOVE)
    _, T_ee = stack({v: solved(v, MOT0[v]) for v in SIZES}, T_mount)
    a = ease(t / 0.8)
    return out + [(CUP, {}, T_xyz(0, 0, 0.08 * (1 - a)) @ T_ee, a)]


def t_tilt(t):
    """Run time of F's t: playback rate F_SLOW x SPEED eased (smootherstep) to SPEED over F_RAMP"""
    s = min(t / F_RAMP, 1.0)
    ramp = F_RAMP * (s ** 6 - 3 * s ** 5 + 2.5 * s ** 4)  # integral of ease over [0, t]
    return F0 + SPEED * (F_SLOW * min(t, F_RAMP) + (1 - F_SLOW) * ramp + max(t - F_RAMP, 0.0))


def scene_F(t):
    i = li(t_tilt(t))
    Tt = rs.log_T(log, "ff", i)
    out = [(TORSO, {}, Tt, 1.0)]
    for k, v in enumerate(SIZES):
        out.append((MODS[v], logged(i, k + 1, v), on_standoff(Tt, rs.log_T(log, f"robogami_{k + 1}_ff", i)), 1.0))
    return out + [(CUP, {}, on_standoff(Tt, rs.log_T(log, "cup_ff", i)), 1.0)] + standoff(Tt, 1.0)


# ------------------------------------------------------------------ G..L: spoon, stirring on the back, full body, ball pick-up
MALE = ["env", f"{SHARE}/person_description", PERSON]  # the whole human
BALL = ["object", os.path.expanduser("~/research/code/qp/workspace/devel/controllers/handover_robogami_controller/description"), "ball"]
tlog = mc_log_ui.read_log(f"{RUNS}/traj8/logs/mc-control-TrajectoryRobogamiController-latest.bin")  # 3 modules, eight
# handover run: B-M-S (the controller's default arm), the human takes the ball and stands up; STORY_HAND for another
HAND = os.environ.get("STORY_HAND", f"{ARCHIVE}/story_runs_bms/hand_take3" if PERSON == "male" else f"{RUNS}/hand_bms")
hlog = mc_log_ui.read_log(f"{HAND}/logs/mc-control-HandoverRobogamiController-latest.bin")
I0, I1 = 5.2, 14.63  # trajectory run: Stir from 4.63 s (2 s ramp, then 6 s per eight); its slow first 0.57 s left out
I_CUT = (6.25, 7.35)  # the ramp slowing into the eight's start, the standstill there and the eight's slow start: left out
I_DUR = I1 - I0 - (I_CUT[1] - I_CUT[0])
I_SPEED = 2.0  # the eight played this much faster than recorded


def t_stir(t):
    """Trajectory run time of I's t (s from I's start), the standstill at I_CUT left out"""
    return I0 + t if I0 + t < I_CUT[0] else I0 + t + I_CUT[1] - I_CUT[0]
L_SPEED = 1.5  # handover run played faster: AboveBall, PickUp, Lift, Handover, TouchBall (the hand reaches the ball),
# TakeBall (the hand holds it), StandUp (torso and head straight)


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
if "StandUp" in _ex:
    L1 = min(float(_tt[_ex.index("StandUp")]) + 4.0, float(_tt[-1]))  # StandUp settles in about 4 s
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


def ray_hits(P, d, tris):
    """Distances along direction d from each point of P to the triangles it crosses (Moller-Trumbore): (n, m), nan
    where the ray misses"""
    A, E1, E2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    h = np.cross(d, E2)
    a = np.einsum("ij,ij->i", E1, h)
    ok = np.abs(a) > 1e-12
    f = np.where(ok, 1.0 / np.where(ok, a, 1.0), 0.0)
    s = P[:, None, :] - A[None]
    u = f * np.einsum("nmj,mj->nm", s, h)
    q = np.cross(s, E1[None])
    v = f * (q @ d)
    t = f * np.einsum("nmj,mj->nm", q, E2)
    hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0)
    return np.where(hit, t, np.nan)


def back_sink():
    """How far the first module's base link must move along its normal (its z axis, out of the back) to leave the
    drawn torso (the whole human's torso link where the story puts the torso) while stirring (m, largest over the run):
    a base point is inside when a ray along the normal crosses the torso mesh an odd number of times"""
    parts, _ = rs.robot_tris(MALE, q_male(0), np.eye(4), None, links=["torso"])
    X = T_torso0 @ np.linalg.inv(rs.LAST_T["torso"])
    body = np.concatenate([t for t, _ in parts]) @ X[:3, :3].T + X[:3, 3]
    depth = 0.0
    for t in np.linspace(I0, I1, 6):
        i = idx(tlog, t)
        T = W_t @ rs.log_T(tlog, "robogami_1_ff", i)
        n = T[:3, 2]
        base, _ = rs.robot_tris(MODS["big"], q_of(tlog, i, "robogami_1_", MODS["big"]), T, None, links=["base"])
        P = np.unique(np.concatenate([w for w, _ in base]).reshape(-1, 3).round(5), axis=0)
        H = ray_hits(P, n, body)
        inside = np.sum(~np.isnan(H), axis=1) % 2 == 1
        if inside.any():
            depth = max(depth, float(np.nanmin(H[inside], axis=1).max()))
    return depth, n


# the back mount as drawn: the arm (and pot, spoon, path) moved out along the base normal, off the torso mesh
_depth, _n = back_sink()
_shift = max(_depth + 0.003, 0.0) if os.environ.get("STORY_KEEP_SINK") is None else 0.0
print(f"back mount: base {1000 * _depth:.1f} mm into the torso, moved out {1000 * _shift:.1f} mm")
W_t = T_xyz(*(_shift * _n)) @ W_t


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
PROP_RGBA = [0.56, 0.90, 0.56, 0.5]  # cup and ball: light green, semi-transparent
_px = np.nanmean([[float(tlog[f"Stir_target_{c}"][i]) for c in "xyz"] for i in range(_ti, idx(tlog, I1))], axis=0)
POT_T = W_t @ T_xyz(_px[0], _px[1], _ee[2, 3])
FLOOR_Z = (W_h @ T_xyz(0, 0, 0))[2, 3]


def table_tris(near=POT_R, far=0.22, half=0.18):
    """Table top under the pot (pot frame), from the pot's side toward the person to `far` beyond its center"""
    d = (np.linalg.inv(POT_T) @ T_torso0)[:2, 3]
    u = -d / np.linalg.norm(d)  # away from the person
    w = np.array([-u[1], u[0]])
    tris = []  # a grid of small triangles: matplotlib sorts whole triangles by depth, a big one hides the pot's bottom
    a, b = np.linspace(-near, far, 13), np.linspace(-half, half, 13)
    for i in range(12):
        for j in range(12):
            c = [np.r_[x * u + y * w, POT_BOT - 0.004] for x, y in ((a[i], b[j]), (a[i + 1], b[j]), (a[i + 1], b[j + 1]),
                                                                    (a[i], b[j + 1]))]
            tris += [[c[0], c[1], c[2]], [c[0], c[2], c[3]]]
    return np.array(tris)


TABLE = table_tris()
TABLE_C = (0.80, 0.68, 0.50, 1.0)  # light wood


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


if SO_DEPTH:
    from stl import mesh as _stl
    SO_TRIS = _stl.Mesh.from_file(f"{SHARE}/person_description/meshes/{PERSON}/FrontStandoff.stl").vectors.astype(float)
SO_C = (0.08, 0.08, 0.08, 1.0)  # black


def pot(alpha):
    """The pot on its table"""
    return [raw(POT, POT_C, POT_T, alpha), raw(TABLE, TABLE_C, POT_T, alpha)]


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
    out = [(m, q, W @ T, al) for m, q, T, al in scene_F(F_DUR) if m is not CUP]
    _, ee = stack({v: out[k + 1][1] for k, v in enumerate(SIZES)}, out[1][2])
    u = t - G_SETTLE
    out.append((CUP, {}, W @ on_standoff(T_torsoF, rs.log_T(log, "cup_ff", _iF)), 1 - ease(u / 0.6)))
    out.append(spoon(ee, ease((u - 0.4) / 0.6)))
    return out


_G_end = scene_G(G_SETTLE + G_SWAP)
H_DUR = 3.4
M_front = frame_in(T_torso0, _G_end[1][2])
M_back = frame_in(T_torso0, arm_logged(tlog, _ti, W_t)[0][0][2])
MOT_G = {v: [_G_end[k + 1][1][m] for m in rk.MOTORS] for k, v in enumerate(SIZES)}
MOT_I = motors_of(arm_logged(tlog, _ti, W_t)[0])


def scene_H(t):  # the arm goes around the left side of the torso to its Back; the pot appears
    a = ease(t / H_DUR)
    items, ee = arm_built(lerp_motors(MOT_G, MOT_I, a), T_torso0 @ swing(M_front, M_back, a, turn=math.pi))
    # the standoff leaves with the arm (under its base), fading
    return [(TORSO, {}, T_torso0, 1.0)] + standoff_on_arm(items[0][2], 1 - ease(t / 1.5)) + items + [spoon(ee, 1.0)] + \
        pot(ease((t - H_DUR + 1.5) / 0.9))


# the stirring tool's tip (the spoon's bowl, in the end-effector frame): the spoon vertices lowest at the start
_V = SPOON.reshape(-1, 3) @ R_SP[:3, :3].T + R_SP[:3, 3]
_zw = (_V @ _ee[:3, :3].T + _ee[:3, 3])[:, 2]  # world heights
SPOON_TIP = _V[_zw < _zw.min() + 0.015].mean(0)
I_PATH_HZ = 48  # its path while stirring: positions at this rate (story world)
I_PATH = np.array([(lambda E: E[:3, :3] @ SPOON_TIP + E[:3, 3])(arm_logged(tlog, idx(tlog, t_stir(k / I_PATH_HZ)), W_t)[1])
                   for k in range(int(I_DUR * I_PATH_HZ) + 1)])


def scene_I(t):  # recorded TrajectoryRobogamiController run: figure-eight in the pot, the spoon tip's path drawn
    items, ee = arm_logged(tlog, idx(tlog, t_stir(t)), W_t)
    path = np.vstack([I_PATH[:int(t * I_PATH_HZ) + 1], ee[:3, :3] @ SPOON_TIP + ee[:3, 3]])
    return [(TORSO, {}, T_torso0, 1.0)] + items + [spoon(ee, 1.0), ("path", path, None, 1.0)] + pot(1.0)


_I_end, _ee_I = arm_logged(tlog, idx(tlog, I1), W_t)
J_DUR = 2.4
T_male = W_h @ MALE_POSE
_hi = idx(hlog, L0)
_L0_arm, _ = arm_logged(hlog, _hi, W_h)
T_ball0 = W_h @ rs.log_T(hlog, "ball_ff", _hi)


def scene_J(t):  # spoon and pot go; the human gets hips, legs, arms and a floor; the ball appears on it
    a = ease((t - J_BALL) / 1.4)
    if FULL:  # the human is already whole: only the floor appears
        out = [(MALE, q_male(_hi), T_male, 1.0), raw(FLOOR, FLOOR_C, FLOOR_T, a)]
    else:
        out = [] if a >= 1 else [(TORSO, {}, T_torso0, 1.0)]
        out += [(MALE, q_male(_hi), T_male, a), raw(FLOOR, FLOOR_C, FLOOR_T, a)]
    f = 1 - ease(t / 0.6)
    return out + [(BALL, {}, T_ball0, a)] + _I_end + [spoon(_ee_I, f)] + pot(f)


K_DUR = 4.5
M_shin = frame_in(T_torso0, _L0_arm[0][2])
M_backI = frame_in(T_torso0, _I_end[0][2])
MOT_K0, MOT_L = motors_of(_I_end), motors_of(_L0_arm)


def K_base(t):
    return T_torso0 @ swing(M_backI, M_shin, ease(t / K_DUR), out=0.2)


def scene_K(t):  # the arm goes from the back, around the left side, down onto the left shin
    items, _ = arm_built(lerp_motors(MOT_K0, MOT_L, ease(t / K_DUR)), K_base(t))
    return [(MALE, q_male(_hi), T_male, 1.0), raw(FLOOR, FLOOR_C, FLOOR_T, 1.0)] + items + [(BALL, {}, T_ball0, 1.0)]


J_BALL = 0.5  # s into J: the ball (and the floor) start to appear
J_TITLE = J_BALL + 0.9  # s into J: the leg-mounted title, once the camera has the ball in view


MARK = np.array([[[0, 0, 0], [0.001, 0, 0], [0, 0.001, 0]]])


def scene_L(t):  # recorded HandoverRobogamiController run: above the ball, pick it up, lift it
    i = idx(hlog, L0 + t)
    items, _ = arm_logged(hlog, i, W_h)
    rs.robot_tris(MALE, q_male(i), T_male, None)
    palm = ("mark", (MARK, (1, 1, 1, 1)), rs.LAST_T["LHandLink"], 0.02)  # invisible: keeps the left hand in the frame
    return [(MALE, q_male(i), T_male, 1.0), raw(FLOOR, FLOOR_C, FLOOR_T, 1.0)] + items + \
        [(BALL, {}, W_h @ rs.log_T(hlog, "ball_ff", i), 1.0), palm]


# M: back to the start, so that the GIF loops. The human, the ball and the floor fade; the arm goes from the shin
# around to where it was built, all modules to middle, the medium and small modules fading on the way: the big module
# arrives as at A's end. Then A backwards (Z): it opens to flat. No title.
M_DUR = 4.5
_iL1 = idx(hlog, L1)
_L1_arm, _ = arm_logged(hlog, _iL1, W_h)
M_shinL1, M_ground = frame_in(T_torso0, _L1_arm[0][2]), frame_in(T_torso0, T_ground)
MOT_L1, MOT_MID = motors_of(_L1_arm), {v: [MIDDLE[v]] * 3 for v in SIZES}
T_ballL1 = W_h @ rs.log_T(hlog, "ball_ff", _iL1)


def scene_M(t):
    a = ease(t / M_DUR)
    f = 1 - ease(t / 3.0)
    items, _ = arm_built(lerp_motors(MOT_L1, MOT_MID, a), T_torso0 @ swing(M_shinL1, M_ground, a, out=0.2))
    g = 1 - ease(t / (0.75 * M_DUR))  # medium and small
    items = items[:1] + [(m, q, T, g) for m, q, T, _ in items[1:]]
    return [(MALE, q_male(_iL1), T_male, f), raw(FLOOR, FLOOR_C, FLOOR_T, f), (BALL, {}, T_ballL1, f)] + items


SCENES = [("A", 3.5, lambda t: scene_A(t / 3.5)), ("A", 0.5, lambda t: scene_A(1.0)),
          ("B", 2.5, lambda t: scene_B(t / 2.5)), ("B", 0.4, lambda t: scene_B(1.0)), ("P", P_DUR, scene_P),
          ("C", C_DUR, scene_C), ("C", 0.3, lambda t: scene_C(C_DUR)),
          ("D", D_FADE + D_MOVE, scene_D), ("E", 1.2, scene_E),
          ("F", F_DUR, scene_F), ("F", G_SETTLE + G_SWAP, scene_G),
          ("H", H_DUR, scene_H), ("I", I_DUR / I_SPEED, lambda t: scene_I(I_SPEED * t)), ("J", J_DUR, scene_J),
          ("K", K_DUR, scene_K), ("L", (L1 - L0) / L_SPEED, lambda t: scene_L(L_SPEED * t)), ("L", 1.0, lambda t: scene_L(L1 - L0)),
          ("M", M_DUR, scene_M), ("Z", 0.3, lambda t: scene_A(1.0)), ("Z", 3.5, lambda t: scene_A(1 - t / 3.5)),
          ("Z", 0.4 - 1 / FPS, lambda t: scene_A(0.0))]  # flat; no repeat of A's first frame at the loop
# title per scene: the story's six parts
_T = ["Single module open-chain to closed-chain assembly", "Multiple Robogami modules form a longer robotic limb",
      "Multi-module configurations and end-effector control",
      "Supernumerary Robotic Limb (SRL) for torso tilt compensation",
      "Back-mounted SRL for tasks outside of visible workspace", "Leg-mounted SRL for object pick up and handover task"]
PART = {"A": _T[0], "B": _T[1], "P": _T[2], "C": _T[2], "D": _T[3], "E": _T[3], "F": _T[3], "H": _T[4], "I": _T[4],
        "J": lambda t: _T[5] if t >= J_TITLE else _T[4], "K": _T[5], "L": _T[5]}  # M, Z (the ending): none
# camera per scene: view (elevation, azimuth), what the bounding box ignores, radius factor, seconds to ease in
BIG = (TORSO, MALE)
CAM = {"A": ((20, 50), (), 1.02, 0.8), "B": ((20, 50), (), 1.02, 0.8), "P": ((20, 50), (), 1.05, 0.8), "C": ((20, 50), (), 1.02, 0.8),
       "D": ((20, 50), (), 1.02, 0.8), "E": ((20, 50), BIG, 1.1, 0.8), "F": ((20, 50), BIG, 1.1, 0.8),
       "H": ((20, 150), (), 1.02, H_DUR), "I": ((22, 150), BIG, 1.1, 0.8),
       "J": ((12, 75), ("raw",), 1.0, J_DUR), "K": ((12, 75), ("raw",), 1.0, 0.8),
       "L": ((15, 75), ("raw", MALE), 1.4, 1.2), "M": ((20, 50), ("raw", MALE, BALL), 1.02, M_DUR),
       "Z": ((20, 50), (), 1.02, 0.8)}
SHARED = ["EF"]


def frames():
    for name, dur, f in SCENES:
        for k in range(int(round(dur * FPS))):
            yield name, f(k / FPS)


def title(name, k):
    """Title of scene name's k-th frame (k from its first SCENES entry)"""
    p = PART.get(name)
    return p(k / FPS) if callable(p) else p


def full_body(T_torso):
    """The whole human (J's posture) for a torso pose: hips where J has them, the torso joints (Torso_0 about x,
    Torso_1 about y, at the hips, then Torso_2 about z) turned to the torso's orientation; also the offset from
    T_torso to where its torso link then is (a translation: the orientations agree)"""
    a, b, c = Rot.from_matrix(T_male[:3, :3].T @ T_torso[:3, :3]).as_euler("XYZ")
    q = dict(q_male(_hi), Torso_0=a, Torso_1=b, Torso_2=c)
    rs.robot_tris(MALE, q, T_male, None)
    R_torso = rs.LAST_T["torso"][:3, :3]
    torso, _ = rs.robot_tris(MALE, q, T_male, None, links=["torso"])
    torso = np.concatenate([t for t, _ in torso])
    for side in "LR":
        q.update(hanging_arm(q, side, R_torso, torso))
    rs.robot_tris(MALE, q, T_male, None)
    return q, rs.LAST_T["torso"] @ np.linalg.inv(T_torso)


# arms while the torso tilts: they hang as when standing (world orientation of J's posture). Where the joint limits or
# the body don't allow it (a sideways lean pushes the arm on the high side against the torso, then the hip), the arm
# swings out to the side and/or forward, by the smallest angle that keeps it within its joint limits, its forearm and
# hand off the torso and the whole arm off the legs and hips (ARM_CLEAR)
ARM = {s: [f"{s}ArmLink", f"{s}ElbowLink", f"{s}ForearmLink", f"{s}HandLink"] for s in "LR"}
ARM_JOINTS = {s: [f"{s}Arm_0", f"{s}Arm_1", f"{s}Arm_2"] for s in "LR"}
ARM_CLEAR = 0.01  # m
ARM_RAY = np.array([0.31, 0.17, 0.93]) / np.linalg.norm([0.31, 0.17, 0.93])  # inside test direction (generic)
ARM_DIRS = np.radians(np.arange(0, 360, 30))  # tilt directions around the standing direction
ARM_MAX = math.radians(75)


def _arm_setup():
    from scipy.spatial import cKDTree
    import xml.etree.ElementTree as ET
    q0 = q_male(_hi)
    rs.robot_tris(MALE, q0, T_male, None)
    R0 = {s: (rs.LAST_T[f"{s}ElbowLink"][:3, 3] - rs.LAST_T[f"{s}ArmLink"][:3, 3]) for s in "LR"}
    R0 = {s: v / np.linalg.norm(v) for s, v in R0.items()}  # standing upper-arm directions (world)
    legs, _ = rs.robot_tris(MALE, q0, T_male, None, links=["HipsLink", "LLegLink", "RLegLink", "LShinLink", "RShinLink"])
    tris = np.concatenate([t for t, _ in legs])
    lim = {}
    for j in ET.parse(f"{SHARE}/person_description/urdf/{PERSON}.urdf").getroot().iter("joint"):
        if j.find("limit") is not None:
            lim[j.get("name")] = (float(j.find("limit").get("lower")), float(j.find("limit").get("upper")))
    return R0, tris, cKDTree(surface_points(tris)), lim


def surface_points(tris):
    """Vertices, edge midpoints and centroids of triangles (for nearest-point distances)"""
    return np.concatenate([tris.reshape(-1, 3), tris.mean(1)] + [0.5 * (tris[:, k] + tris[:, (k + 1) % 3]) for k in range(3)])


R_ARM0, LEG_TRIS, LEG_TREE, LIMITS = _arm_setup()
ARM_LOG = {}  # side -> largest swing (deg), reported at the end
ARM_PREV = {}  # side -> swing direction of the previous frame (kept unless another needs clearly less)


def clear_of(P, tris, tree):
    """Points outside the triangles' closed surface and at least ARM_CLEAR from it"""
    d, _ = tree.query(P)
    if d.min() < ARM_CLEAR:
        return False
    near = P[d < 0.05]
    return not (len(near) and np.any(np.sum(~np.isnan(ray_hits(near, ARM_RAY, tris)), axis=1) % 2 == 1))


def arm_clear(q, side, torso):
    """The whole arm clear of the legs and hips, its forearm and hand clear of the torso (the upper arm touches it at
    the shoulder)"""
    pts = lambda links: np.unique(np.concatenate([t for t, _ in rs.robot_tris(MALE, q, T_male, None, links=links)[0]])
                                  .reshape(-1, 3).round(4), axis=0)
    if not clear_of(pts(ARM[side]), LEG_TRIS, LEG_TREE):
        return False
    return clear_of(pts(ARM[side][2:]), *torso)


def arm_joints(side, d_torso):
    """Shoulder joints pointing the upper arm (link y axis, -y for the right arm) along d_torso (unit, torso frame):
    of the solutions within the limits, the one with the least Arm_1 (the standing posture has Arm_1 = 0); whether
    there is one. The direction Rx(a0) Ry(a1) Rz(a2) (0, s, 0) = Rx(a0) (-s c1 sin a2, s cos a2, s s1 sin a2): a1 on a
    grid, a2 from the x component (two branches), a0 turning the rest onto the direction's y-z part"""
    sgn = 1.0 if side == "L" else -1.0
    x, y, z = d_torso
    j0, j1, j2 = ARM_JOINTS[side]
    best = None
    for a1 in np.radians(np.arange(0, 70, 2.5)):
        for a1s in ((a1,) if a1 == 0 else (a1, -a1)):
            c1 = math.cos(a1s)
            sa2 = -x / (sgn * c1)
            if abs(sa2) > 1:
                continue
            for a2 in (math.asin(sa2), math.pi - math.asin(sa2)):
                a2 = (a2 + math.pi) % (2 * math.pi) - math.pi
                vy, vz = sgn * math.cos(a2), sgn * math.sin(a1s) * math.sin(a2)
                a0 = math.atan2(z, y) - math.atan2(vz, vy)
                a0 = (a0 + math.pi) % (2 * math.pi) - math.pi
                js = {j0: a0, j1: a1s, j2: a2}
                if all(LIMITS[j][0] - 1e-3 <= v <= LIMITS[j][1] + 1e-3 for j, v in js.items()):
                    cost = abs(a1s) + 0.1 * abs(a2)
                    if best is None or cost < best[0]:
                        best = (cost, js)
        if best is not None:
            break
    if best is None:  # Arm_1 = 0, clipped
        a2 = math.asin(np.clip(-x / sgn, -1, 1))
        a0 = math.atan2(z, y) - math.atan2(0.0, sgn * math.cos(a2))
        return {j0: float(np.clip(a0, *LIMITS[j0])), j1: 0.0, j2: float(np.clip(a2, *LIMITS[j2]))}, False
    return {j: float(v) for j, v in best[1].items()}, True


def hanging_arm(q, side, R_torso, torso_tris):
    """Shoulder joints pointing the upper arm along its standing world direction, or the nearest direction (tilted
    from it toward one of ARM_DIRS, by the smallest angle at 0.5 deg resolution) within the joint limits and clear of
    the body"""
    from scipy.spatial import cKDTree
    torso = (torso_tris, cKDTree(surface_points(torso_tris)))
    d0 = R_ARM0[side]
    e1 = np.cross(d0, [1.0, 0, 0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(d0, e1)

    def joints(alpha, beta):
        d = math.cos(alpha) * d0 + math.sin(alpha) * (math.cos(beta) * e1 + math.sin(beta) * e2)
        return arm_joints(side, R_torso.T @ d)

    def ok(alpha, beta):
        js, within = joints(alpha, beta)
        return within and arm_clear(dict(q, **js), side, torso)

    if ok(0.0, 0.0):
        return joints(0.0, 0.0)[0]
    best = {}
    for beta in ARM_DIRS:
        if not ok(ARM_MAX, beta):
            continue
        lo, hi = 0.0, ARM_MAX
        while hi - lo > math.radians(0.5):
            mid = 0.5 * (lo + hi)
            lo, hi = (lo, mid) if ok(mid, beta) else (mid, hi)
        best[beta] = hi
    if not best:  # nothing clear: the standing direction, clipped to the limits
        return joints(0.0, 0.0)[0]
    beta = min(best, key=best.get)
    prev = ARM_PREV.get(side)
    if prev in best and best[prev] <= best[beta] + math.radians(5):
        beta = prev
    ARM_PREV[side] = beta
    ARM_LOG[side] = max(ARM_LOG.get(side, 0.0), math.degrees(best[beta]))
    return joints(best[beta], beta)[0]


LAST_D = np.eye(4)  # the last drawn frame's offset of the non-human items (full_body), for the path


def geometry(items, skip=(), draw=False):
    """Triangles and colours; with draw and FULL the torso is drawn as the whole human bending at the hips, and the rest
    (arm, cup, ...) moved with its torso link (framing still uses the torso)"""
    D = np.eye(4)
    if draw and FULL:
        torso = [it for it in items if it[0] is TORSO]
        if torso:
            global LAST_D
            q_full, D = full_body(torso[0][2])
            LAST_D = D
            items = [(MALE, q_full, T_male, alpha) if mod is TORSO else
                     (mod, q, None if T is None else D @ T, alpha) for mod, q, T, alpha in items]
    tris, cols = [], []
    for mod, q, T, alpha in items:
        if alpha <= 0.01 or mod in ("line", "path") or any(mod is s or mod == s for s in skip):
            continue
        if mod in ("raw", "mark"):
            w, c = q
            out = [((T[:3, :3] @ w.reshape(-1, 3).T).T.reshape(w.shape) + T[:3, 3], c)]
        else:
            person = mod is TORSO or mod is MALE
            rgba = PERSON_RGBA if person else PROP_RGBA if (mod is CUP or mod is BALL) else None
            out, _ = rs.robot_tris(mod, q, T, None, rgba)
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
    V = np.concatenate([V.reshape(-1, 3)] + [np.array([q[0], q[1], q[1] + 0.24 * RIGHT])  # line and its label
                                             for m, q, T, a in items if m == "line"])
    lo, hi = V.min(0), V.max(0)
    b = boxes.get(name)
    boxes[name] = (lo, hi) if b is None else (np.minimum(b[0], lo), np.maximum(b[1], hi))
for group in SHARED:
    lo = np.min([boxes[n][0] for n in group], axis=0)
    hi = np.max([boxes[n][1] for n in group], axis=0)
    for n in group:
        boxes[n] = (lo, hi)
BOX_OF = {"M": "A", "Z": "A"}  # M aims at where it ends (the big module), eased over the whole scene as it gets there
for n, m in BOX_OF.items():
    boxes[n] = boxes[m]
cam = {n: ((lo + hi) / 2, 0.5 * (hi - lo).max() * CAM[n][2]) for n, (lo, hi) in boxes.items()}

print("pass 2: drawing")
EVERY = int(os.environ.get("STORY_EVERY", "1"))  # preview: draw every n-th frame only
FROM = int(os.environ.get("STORY_FROM", "0"))  # redraw only from this frame on
TO = int(os.environ.get("STORY_TO", "1000000"))  # and only up to this frame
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
    if n >= TO:
        break
    if n % EVERY or n < FROM:
        continue
    LAST_D = np.eye(4)
    tris, cols = geometry(items, draw=True)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    nn = np.linalg.norm(nrm, axis=1)
    ok = nn > 1e-12
    tris, cols, nrm = tris[ok], cols[ok], nrm[ok] / nn[ok][:, None]
    shade = 0.55 + 0.45 * np.abs(nrm @ rs.LIGHT)
    fc = np.clip(np.c_[cols[:, :3] * shade[:, None], cols[:, 3]], 0, 1)
    fig = plt.figure(figsize=(5.2, 5.2), dpi=100)
    ax = fig.add_axes([-0.12, -0.12, 1.24, 1.24], projection="3d")
    ax.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolors=fc, linewidths=0.15))
    for _, path, _, alpha in (it for it in items if it[0] == "path"):
        P = path @ LAST_D[:3, :3].T + LAST_D[:3, 3]
        ax.plot(*P.T, color=(0.0, 0.0, 0.5), alpha=alpha, linewidth=1.2, zorder=10)  # navy
    for mod, (p0, p1, label), _, alpha in (it for it in items if it[0] == "line"):
        if alpha <= 0.01:
            continue
        tick = 0.012 * np.cross(RIGHT, [0, 0, 1])
        for a, b in ((p0, p1), (p0 - tick, p0 + tick), (p1 - tick, p1 + tick)):
            ax.plot(*np.array([a, b]).T, color=(0.1, 0.1, 0.1), alpha=alpha, linewidth=1.2)
        ax.text(*(p1 + 0.012 * RIGHT), label, color=(0.1, 0.1, 0.1), alpha=alpha, fontsize=15, va="bottom")
    ax.set_xlim(cur_c[0] - cur_r, cur_c[0] + cur_r)
    ax.set_ylim(cur_c[1] - cur_r, cur_c[1] + cur_r)
    ax.set_zlim(cur_c[2] - cur_r, cur_c[2] + cur_r)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(*cur_v)
    ax.set_axis_off()
    if title(name, since - 1):
        fig.text(0.5, 0.975, title(name, since - 1), ha="center", va="top", fontsize=11, color="black",  # one line: 11 pt
                 bbox=dict(facecolor="white", alpha=0.65, edgecolor="none", boxstyle="round,pad=0.35"))
    fig.savefig(f"{OUT}/f_{n:04d}.png", facecolor="white")
    plt.close(fig)
    if n % 50 == 0:
        print(n, name, flush=True)
print(n + 1, "frames")
print("arms turned from their standing direction while the torso tilts, largest (deg):", {k: round(v, 1) for k, v in ARM_LOG.items()})
