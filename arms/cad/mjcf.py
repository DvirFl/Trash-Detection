"""MuJoCo model of the arm as drawn, for the simulation: python3 -m cad.mjcf [needle|tweezer] [file]

Masses, inertias, springs and shapes come from the drawn parts. Joint names match the older models (fl_turret ... fl_roll).
Each part collides as its convex hull; the needle hand's foot and V guide are split so that the V stays open.
The turret stands on the ground plane's z = DECK, with nothing else around it. World in metres, turret at x = y = 0.
"""
import sys
from math import radians

import numpy as np

from . import assembly as A, field as F, hand as H, joints as J, loads as L, needle as N, turret as T, tweezer as Z
from .common import box

STALL = 2.94                                     # N*m, ST3215 at 12 V (30 kg.cm)
KP = 1 / (2.04 * np.pi / 180)                    # N*m/rad, from the measured sag of one servo
PLAY = radians(0.87)                             # full width, measured on one servo; not in the model
LIMITS = {"turret": (F.TURN_MIN, 200), "upper": (-190, 30), "fore": (0, 150), "wrist": (-95, 110), "roll": (-150, 150)}
AXES = {"turret": "0 0 1", "upper": "0 1 0", "fore": "0 1 0", "wrist": "0 1 0", "roll": "1 0 0"}
ORIGIN = {"turret": (0, 0, F.DECK), "upper": (0, 0, T.SHOULDER), "fore": (A.UPPER, 0, 0), "wrist": (A.FORE, 0, 0),
          "roll": (A.WRIST_TO_TOOL, 0, 0)}
SERVOS = {"turret": 1, "upper": 2, "fore": A.ELBOW_SERVOS, "wrist": 1, "roll": 1}
FLOAT_K, FLOAT_F = 150.0, 1.2                    # slide spring, N/m, and its push at rest, N
SPRING_Y = 30.0                                  # the two shoulder springs sit this far left and right (no effect on torque)


def _num(v, scale=1.0) -> str:
    return " ".join(f"{x * scale:.6g}" for x in v)


def _split(name, part) -> list:
    """Convex pieces of a part, where its hull would close an opening that matters."""
    if name != "needle_nose":
        return [part]
    f, far = N.FACE, 200
    cuts = [box(-far, f - 7, -far, far, -far, far), box(f - 7, f, -9.5, 9.5, -far, far)]
    for s in (1, -1):
        y = sorted((s * 9.5, s * 13))
        cuts += [box(f - 7, f, *y, -far, far), box(f, far, *y, 0, far), box(f, far, *y, -far, 0)]
    out = [part.intersect(c) for c in cuts]
    return [p for k in out for p in (k.solids() if not isinstance(k, list) else [s for q in k for s in q.solids()])]


def _hull(part) -> np.ndarray:
    from scipy.spatial import ConvexHull
    v = np.array([tuple(p) for p in part.tessellate(0.2, 0.5)[0]]) / 1000
    return v[ConvexHull(v, qhull_options="QJ").vertices]


def _inertial(parts: dict, extra: float) -> str:
    """Point-symmetric boxes per part, plus the screws and cables at the common centre."""
    m = np.array([L.mass(n, p) for n, p in parts.items()])
    c = np.array([tuple(p.center()) for p in parts.values()]) / 1000
    com = m @ c / m.sum()
    i = np.zeros((3, 3))
    for (_, p), mk, ck in zip(parts.items(), m, c):
        d = ck - com
        s = np.array(tuple(p.bounding_box().size)) / 1000
        i += mk * ((d @ d) * np.eye(3) - np.outer(d, d)) + mk / 12 * np.diag(s @ s - s ** 2)
    i += np.eye(3) * (extra * 1e-4 + 1e-7)
    full = (i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2])
    return f'<inertial mass="{m.sum() + extra:.5g}" pos="{_num(com)}" fullinertia="{_num(full)}"/>'


def build(hand="needle") -> str:
    parts = dict(A.links("none", hand))
    parts["slide"] = parts["slide"] | parts.pop("pinion")
    mesh, bodies = [], {}
    for link, ps in parts.items():
        if link == "deck":
            continue
        rows = [_inertial(ps, L.HARDWARE.get(link, 0))]
        for name, p in ps.items():
            for k, piece in enumerate(_split(name, p)):
                mesh.append(f'<mesh name="{name}_{k}" vertex="{_num(_hull(piece).ravel())}"/>')
                rows.append(f'<geom name="{name}_{k}" mesh="{name}_{k}" class="{"needle" if name in ("needle_l", "needle_r") else "front" if link in ("slide", "cross", "jaw_a", "jaw_b") else "arm"}"/>')
        bodies[link] = rows

    def joint(n):
        lo, hi = LIMITS[n]
        return f'<joint name="fl_{n}" axis="{AXES[n]}" range="{radians(lo):.5f} {radians(hi):.5f}" damping="0.15" armature="0.01" frictionloss="0.05"/>'
    top = (T.SHOULDER + L.SPRING_TOP) / 1000
    for s, y in (("l", SPRING_Y), ("r", -SPRING_Y)):
        bodies["turret"].append(f'<site name="fl_spring_{s}_a" pos="0 {y / 1000} {top}"/>')
        bodies["upper"].append(f'<site name="fl_spring_{s}_b" pos="{J.SPRING_PIN / 1000} {y / 1000} 0"/>')
    bodies["slide"].append(f'<site name="fl_tip" pos="{N.CROSS / 1000 if hand == "needle" else 0.098} 0 0"/>')
    back = np.array(H.LENS) - (Z.BLADE[2] + H.BEYOND, 0, 0)
    up = np.cross(back / np.linalg.norm(back), (0, 1, 0))
    bodies["roll"].append(f'<site name="fl_camera" pos="{_num(H.LENS, 1e-3)}"/><camera name="fl_tip" pos="{_num(H.LENS, 1e-3)}" '
                          f'xyaxes="0 1 0 {_num(up)}" fovy="{2 * np.degrees(np.arctan(270 / 739)):.3f}"/>')
    x = '<joint name="{}" type="slide" axis="{}" range="{}" damping="{}" armature="0.02"/>'
    d = (-N.CO, N.S)
    hands = {"needle": {"cross": ("needle_cross", "-1 0 0", N.STROKE), "jaw_a": ("needle_a", f"{d[0]:.6f} {d[1]:.6f} 0", N.STROKE / N.CO),
                        "jaw_b": ("needle_b", f"{d[0]:.6f} {-d[1]:.6f} 0", N.STROKE / N.CO)},
             "tweezer": {"jaw_a": ("jaw_a", "0 1 0", Z.TRAVEL[1] - Z.TRAVEL[0]), "jaw_b": ("jaw_b", "0 -1 0", Z.TRAVEL[1] - Z.TRAVEL[0])}}[hand]
    inner = ""
    for link, (n, axis, span) in hands.items():
        inner += f'<body name="fl_{link}">{x.format("fl_" + n, axis, f"0 {span / 1000:.5f}", 2)}{"".join(bodies[link])}</body>\n'
    slide = (f'<body name="fl_slide"><joint name="fl_float" type="slide" axis="-1 0 0" range="0 {Z.FLOAT / 1000}" stiffness="{FLOAT_K}" '
             f'springref="{-FLOAT_F / FLOAT_K}" damping="3"/>{"".join(bodies["slide"])}\n{inner}</body>\n')
    for n in reversed(list(ORIGIN)):
        slide = f'<body name="fl_{n}" pos="{_num(ORIGIN[n], 1e-3)}">{joint(n)}{"".join(bodies[n])}\n{slide}</body>\n'
    k = L.SPRING
    rest = k["free"] - k["preload"] / k["k"]                 # length at which the straight line of force reaches zero
    tendon = "".join(f'<spatial name="fl_spring_{s}" stiffness="{k["k"]}" springlength="0 {rest:.5f}" width="0.002"><site site="fl_spring_{s}_a"/>'
                     f'<site site="fl_spring_{s}_b"/></spatial>' for s in "lr")
    act = "".join(f'<position name="fl_{n}" joint="fl_{n}" kp="{KP * c:.4g}" dampratio="1" ctrlrange="{radians(LIMITS[n][0]):.5f} {radians(LIMITS[n][1]):.5f}" '
                  f'forcerange="{-STALL * c} {STALL * c}"/>' for n, c in SERVOS.items())
    main = "needle_cross" if hand == "needle" else "jaw_a"
    span = hands["cross" if hand == "needle" else "jaw_a"][2] / 1000
    act += f'<position name="fl_hand" joint="fl_{main}" kp="4000" dampratio="1" ctrlrange="0 {span:.5f}" forcerange="-60 60"/>'
    ratio = 1 / N.CO if hand == "needle" else 1
    eq = "".join(f'<joint joint1="fl_{n}" joint2="fl_{main}" polycoef="0 {ratio:.6f} 0 0 0"/>' for n, _, _ in hands.values() if n != main)
    links = ["world"] + ["fl_" + b for b in (*ORIGIN, "slide", *hands)]
    pairs = [(a, b) for i, a in enumerate(links) for b in links[i + 1:]]
    near = [(a, b) for a, b in pairs if abs(links.index(a) - links.index(b)) <= 2 and a != "world" or links.index(a) >= 5]
    excl = "".join(f'<exclude body1="{a}" body2="{b}"/>' for a, b in near)
    nl = "\n"
    return f'''<mujoco model="field_arm_{hand}">
<!-- Generated by cad/mjcf.py. Not in the model: servo play ({np.degrees(PLAY):.2f} deg), dead band, rubber cords. Guesses: damping, armature, friction. -->
<compiler angle="radian" inertiafromgeom="false"/>
<option integrator="implicitfast" timestep="0.002"/>
<default><geom type="mesh" friction="0.6 0.005 0.0001"/><site size="0.003"/>
<default class="arm"><geom rgba="0.96 0.45 0.12 1"/></default><default class="front"><geom rgba="0.22 0.22 0.23 1"/></default><default class="needle"><geom rgba="0.1 0.1 0.1 1"/></default></default>
<asset>{nl.join(mesh)}</asset>
<worldbody><light pos="0.3 -1 2" dir="-0.1 0.4 -1"/><geom name="ground" type="plane" size="1 1 0.1" rgba="0.7 0.7 0.7 1"/>
{slide}</worldbody>
<contact>{excl}</contact>
<tendon>{tendon}</tendon>
<equality>{eq}</equality>
<actuator>{act}</actuator>
</mujoco>
'''


if __name__ == "__main__":
    hand = sys.argv[1] if len(sys.argv) > 1 else "needle"
    out = sys.argv[2] if len(sys.argv) > 2 else f"models/field_arm_{hand}.xml"
    open(out, "w").write(build(hand))
    print(out)
