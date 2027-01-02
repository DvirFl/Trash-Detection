"""Write MJCF: arms, grippers, rack and bins on a fixed body or a simplified rolling rover."""
from math import atan2, cos, hypot, pi, sin

from .design import (ARMS, BASE_Z, BINS, BY_NAME, CAM, CAM_TILT, DECK_Z, FACE_X, GRIPPERS, MAIN_STEP, MAST, RACK_Z, SLOTS,
                     START, Arm)
from .grippers import Gripper
from .parts import Geom, Link

RGBA = {"alu": ".75 .77 .8 1", "servo": ".15 .16 .18 1", "steel": ".55 .57 .6 1",
        "rubber": ".9 .35 .1 1", "body": ".55 .35 .2 1", "bin": ".2 .5 .35 .5", "tire": ".1 .1 .1 1"}


def _v(t):
    return " ".join(f"{x:.6g}" for x in t)


def geom_xml(g: Geom) -> str:
    cls = "pad" if g.pad else "arm"
    shape = (f'size="{_v(s / 2 for s in g.size)}" pos="{_v(g.pos)}" euler="0 {g.pitch:.6g} 0"' if g.kind == "box"
             else f'size="{g.size[0]}" fromto="{_v(g.ends)}"')
    return f'<geom class="{cls}" type="{g.kind}" {shape} rgba="{RGBA[g.color]}"/>'


def _bbox(l: Link):
    lo, hi = [1e9] * 3, [-1e9] * 3
    for g in l.geoms:
        if g.kind == "box":
            c, s = abs(cos(g.pitch)), abs(sin(g.pitch))
            dx, dy, dz = g.size
            ext = ((dx * c + dz * s) / 2, dy / 2, (dx * s + dz * c) / 2)
            pts, pad = [tuple(p + k * e for p, e in zip(g.pos, ext)) for k in (-1, 1)], 0
        else:
            pts, pad = [g.ends[:3], g.ends[3:]], g.size[0]
        for p in pts:
            for i in range(3):
                lo[i], hi[i] = min(lo[i], p[i] - pad), max(hi[i], p[i] + pad)
    return lo, hi


def inertial(l: Link):
    """Centre and diagonal inertia of the link's bounding box at its real mass."""
    lo, hi = _bbox(l)
    c = [(a + b) / 2 for a, b in zip(lo, hi)]
    d = [max(b - a, 0.01) for a, b in zip(lo, hi)]
    m = l.mass / 12
    return c, (m * (d[1]**2 + d[2]**2), m * (d[0]**2 + d[2]**2), m * (d[0]**2 + d[1]**2))


def _joint(l: Link) -> str:
    j = f'name="{l.name}" type="{l.joint}" axis="{_v(l.axis)}" range="{_v(l.range)}"'
    if l.spring:
        k, d, f0 = l.spring
        return f'<joint {j} stiffness="{k}" damping="{d}" springref="{-f0 / k:.6g}"/>'
    if l.joint == "slide":
        return f'<joint {j} damping="2" armature="0.05"/>'
    return f'<joint {j} damping="0.15" armature="0.01" frictionloss="0.05"/>'


def body(l: Link, kids: tuple, pos, ind: str, inner=(), attr="", free=False) -> str:
    """One link and everything below it. inner: extra XML lines placed by link name."""
    c, i = inertial(l)
    out = [f'{ind}<body name="{l.name}" pos="{_v(pos)}" {attr}>',
           f'{ind}  <inertial pos="{_v(c)}" mass="{l.mass:.6g}" diaginertia="{_v(i)}"/>']
    if free:
        out.append(f'{ind}  <freejoint name="{l.name}_free"/>')
    elif l.joint != "fixed":
        out.append(f"{ind}  {_joint(l)}")
    out += [f"{ind}  {geom_xml(g)}" for g in l.geoms]
    out += [f"{ind}  {x}" for n, x in inner if n == l.name]
    out += [body(k, kids, k.pos, ind + "  ", inner) for k in kids if k.parent == l.name]
    return "\n".join(out + [f"{ind}</body>"])


def gripper_xml(g: Gripper, pos, ind: str, attr="", free=False) -> str:
    holder = f"{g.name}_float" if g.kind != "tines" else f"{g.name}_base"
    off = 0.010 if g.kind != "tines" else 0.0
    site = f'<site name="{g.name}_grasp" pos="{g.reach - off:.6g} 0 0" size="0.003"/>'
    return body(g.links[0], g.links[1:], pos, ind, ((holder, site),), attr, free)


def arm_xml(a: Arm, tool: Gripper | None) -> str:
    post, grip, _, tilt = a.balance
    n = a.name
    inner = [(f"{n}_turret", f'<site name="{n}_spring_a" pos="{-post * sin(tilt):.6g} 0 {a.h_shoulder + post * cos(tilt):.6g}" size="0.004"/>'),
             (f"{n}_upper", f'<site name="{n}_spring_b" pos="{grip} 0 0" size="0.004"/>'
                            f'<site name="{n}_elbow_a" pos="{a.upper + a.elbow_balance[0]:.6g} 0 0" size="0.004"/>'),
             (f"{n}_fore", f'<site name="{n}_elbow_b" pos="{a.elbow_balance[1]} 0 0" size="0.004"/>'),
             (f"{n}_roll", f'<camera name="{n}_cam" pos="{_v(CAM)}" '
                           f'xyaxes="0 -1 0 {sin(CAM_TILT):.6g} 0 {cos(CAM_TILT):.6g}" fovy="58"/>'),
             (f"{n}_roll", f'<site name="{n}_face" pos="{FACE_X} 0 0" size="0.003"/>')]
    if tool:
        inner.append((f"{n}_roll", gripper_xml(tool, (FACE_X, 0, 0), "").strip()))
    return body(a.links[0], a.links[1:], a.mount, "      ", inner)


def slot_quat(heading: float) -> tuple:
    """Gripper +x straight down, +z along heading: a turn about z, then pi/2 about y."""
    h, k = cos(heading / 2), sin(heading / 2)
    r = 2 ** -0.5
    return r * h, -r * k, r * h, r * k


def main_bin_xml(c, size, mass) -> list[str]:
    """Bin with a front wall that slopes over the rear wheels."""
    x0, x1, z0, z1 = c[0] - size[0] / 2, c[0] + size[0] / 2, c[2] - size[2] / 2, c[2] + size[2] / 2
    (xs, zs), b, t = MAIN_STEP, size[1], 0.002
    slope, angle = hypot(x1 - xs, z1 - zs), atan2(z1 - zs, x1 - xs)
    low, high, n = (xs - x0), (z1 - zs), 5
    walls = [((x0 + low / 2, 0, z0 + .005), (low, b, .010), 0), ((x0, 0, c[2]), (t, b, size[2]), 0),
             ((xs, 0, (z0 + zs) / 2), (t, b, zs - z0), 0),
             (((xs + x1) / 2, 0, (zs + z1) / 2), (slope, b, t), -angle)]
    for y in (-b / 2, b / 2):
        walls.append((((x0 + xs) / 2, y, c[2]), (low, t, size[2]), 0))
        for k in range(n):                       # stepped side above the slope
            xa, xb, za = xs + k * (x1 - xs) / n, xs + (k + 1) * (x1 - xs) / n, zs + (k + 1) * high / n
            walls.append((((xa + xb) / 2, y, (za + z1) / 2 - .001), (xb - xa, t, max(z1 - za, .002)), 0))
    return [f'<geom class="arm" name="main_bin_{k}" type="box" pos="{_v(p)}" size="{_v(d / 2 for d in s)}" '
            f'euler="0 {e:.6g} 0" mass="{mass / len(walls):.5g}" rgba="{RGBA["bin"]}" solref="0.005 1" priority="1"/>'
            for k, (p, s, e) in enumerate(walls)]


def deck_xml() -> str:
    out, t = [], 0.002
    for name, (x, y, z), (a, b, c), mass in BINS:
        if name == "main_bin":
            out += main_bin_xml((x, y, z), (a, b, c), mass)
            continue
        walls = [((0, 0, -c / 2 - 0.004), (a, b, 0.010))]
        walls += [((s * a / 2, 0, 0), (t, b, c)) for s in (-1, 1)]
        walls += [((0, s * b / 2, 0), (a, t, c)) for s in (-1, 1)]
        out += [f'<geom class="arm" name="{name}_{k}" type="box" pos="{_v((x + p[0], y + p[1], z + p[2]))}" '
                f'size="{_v(d / 2 for d in s)}" mass="{mass / 5}" rgba="{RGBA["bin"]}" solref="0.005 1" priority="1"/>'
                for k, (p, s) in enumerate(walls)]
    x, y, z = MAST
    out += [f'<geom class="arm" name="mast" type="capsule" size=".013" fromto="{x} {y} {DECK_Z} {x} {y} {z}" mass=".15"/>',
            f'<geom class="arm" name="mast_head" type="box" size=".02 .05 .02" pos="{x - .022} {y} {z}" mass=".15"/>',
            f'<camera name="mast_cam" pos="{x} {y} {z}" xyaxes="0 -1 0 .766 0 .643" fovy="51.9"/>']
    for s in (-1, 1):            # rack side plates; the pockets themselves are not modelled
        out.append(f'<geom class="arm" name="rack_{"lr"[s < 0]}" type="box" size=".035 .0015 .05" '
                   f'pos="-.025 {s * .084:.4g} {DECK_Z + .05}" mass=".06" rgba="{RGBA["alu"]}"/>')
    return "\n".join("      " + o for o in out)


def rover_xml(free: bool) -> str:
    """Body box plus six wheels at the positions in osr.urdf.xacro. Suspension is rigid."""
    out = [f'    <body name="base_link" pos="0 0 {BASE_Z}">']
    if free:
        out.append('      <freejoint name="rover"/>')
    out.append(f'      <geom class="arm" name="chassis" type="box" size=".178 .127 .0705" pos="0 0 .0115" '
               f'mass="6.5" rgba="{RGBA["body"]}"/>')
    for name, x, y in (("front", .292, .20), ("middle", .0154, .2817), ("rear", -.296, .189)):
        for s, side in ((1, "left"), (-1, "right")):
            out.append(f'''      <body name="{name}_wheel_{side}" pos="{x} {s * y:.4g} {.082 - BASE_Z:.6g}">
        <joint name="{name}_wheel_{side}" axis="0 1 0" damping=".05" armature=".01"/>
        <geom class="wheel" type="cylinder" size=".082 .05" euler="{pi / 2:.6f} 0 0" mass=".9" rgba="{RGBA["tire"]}"/>
      </body>''')
    return "\n".join(out)


def _actuator(l: Link) -> str:
    kp, kv, force = l.gains or (300 * l.servo.count, 5 * l.servo.count, l.servo.stall)
    return (f'    <position name="{l.name}" joint="{l.name}" kp="{kp:.6g}" kv="{kv}" '
            f'ctrlrange="{_v(l.range)}" forcerange="{-force:.4g} {force:.4g}"/>')


def _excludes(a: Arm | None, g: Gripper | None) -> list[tuple]:
    """Neighbouring links overlap at their joints."""
    chain = list(a.links) if a else []
    pairs = [(y.name, x.name) for i, x in enumerate(chain) for y in chain[i + 1:i + 3]]
    if a:
        pairs += [(a.links[0].name, "base_link"), (a.links[1].name, "base_link")]
    if g:
        names = [l.name for l in g.links]
        pairs += [(y, x) for i, x in enumerate(names) for y in names[i + 1:]]
        pairs += [(n, a.links[k].name) for n in names for k in (-1, -2)] if a else []
    return pairs


def build(base: str = "fixed", loadout: dict | None = None, swappable: bool = False,
          extra: str = "", assets: str = "", keys: str = "") -> str:
    """base: 'fixed' or 'free'. loadout: gripper name -> arm name or slot (default design.START).

    swappable=False attaches each gripper rigidly. swappable=True makes every gripper a free body
    held by a weld; switch `weld_<gripper>__<arm or slot>` in data.eq_active to change grippers.
    extra: XML added to the worldbody (terrain, litter).
    """
    place = dict(START if loadout is None else loadout)
    used = list(place.values())
    if len(set(used)) != len(used):
        raise ValueError("two grippers share one place")
    on = {w: GRIPPERS[g] for g, w in place.items()}
    arms = "\n".join(arm_xml(a, None if swappable else on.get(a.name)) for a in ARMS)
    racked, loose, welds = [], [], []
    for g, w in place.items():
        if not swappable and w in SLOTS:
            pos, h = SLOTS[w]
            racked.append(gripper_xml(GRIPPERS[g], pos, "      ", f'quat="{_v(slot_quat(h))}"'))
        if swappable:
            loose.append(gripper_xml(GRIPPERS[g], (0, 0, 1), "    ", free=True))
            for p in [*(a.name for a in ARMS if a.swaps or a.name == w), *SLOTS]:
                b2, rel = ((f"{p}_roll", (FACE_X, 0, 0, 1, 0, 0, 0)) if p in BY_NAME
                           else ("base_link", (*SLOTS[p][0], *slot_quat(SLOTS[p][1]))))
                welds.append(f'    <weld name="weld_{g}__{p}" body1="{b2}" body2="{g}_base" relpose="{_v(rel)}" '
                             f'active="{str(p == w).lower()}" solref="0.004 1" solimp="0.98 0.999 0.0005"/>')
    pairs = [x for a in ARMS for x in _excludes(a, None)]
    for g in place:
        hosts = [a for a in ARMS if a.name == place[g] or (swappable and a.swaps)]
        pairs += _excludes(None, GRIPPERS[g]) + [x for a in hosts for x in _excludes(a, GRIPPERS[g])]
    pairs = list(dict.fromkeys(pairs))
    links = [l for a in ARMS for l in a.links] + [l for g in place for l in GRIPPERS[g].links]
    nl = "\n"
    springs = nl.join(
        f'    <spatial name="{a.name}_spring" stiffness="{a.balance[2] / (a.balance[0] * a.balance[1]):.6g}" '
        f'springlength="0" width="0.003"><site site="{a.name}_spring_a"/><site site="{a.name}_spring_b"/></spatial>\n'
        f'    <spatial name="{a.name}_elbow_spring" '
        f'stiffness="{a.elbow_balance[2] / (a.elbow_balance[0] * a.elbow_balance[1]):.6g}" springlength="0" '
        f'width="0.003"><site site="{a.name}_elbow_a"/><site site="{a.name}_elbow_b"/></spatial>'
        for a in ARMS)
    return f'''<mujoco model="osr_litter_rover">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <default class="arm"><geom friction=".4 .005 .0001" density="0"/></default>
    <default class="pad"><geom friction="1.1 .01 .0005" condim="4" density="0" solref=".004 1"/></default>
    <default class="wheel"><geom friction=".7 .005 .0001"/></default>
  </default>
  <asset>{assets}</asset>
  <worldbody>
    <light pos="1 1 2" dir="-.4 -.4 -1" diffuse=".8 .8 .8"/><light pos="1 -1 2" dir="-.4 .4 -1" diffuse=".4 .4 .4"/>
    <geom name="ground" type="plane" size="3 3 .1" rgba=".6 .6 .58 1" friction=".8 .005 .0001"/>
{rover_xml(base == "free")}
{deck_xml()}
{arms}
{nl.join(racked)}
    </body>
{nl.join(loose)}
{extra}
  </worldbody>
  <contact>
{nl.join(f'    <exclude body1="{x}" body2="{y}"/>' for x, y in pairs)}
  </contact>
  <equality>
{nl.join(f'    <joint joint1="{l.name}" joint2="{l.mimic[0]}" polycoef="0 {l.mimic[1]} 0 0 0"/>' for l in links if l.mimic)}
{nl.join(welds)}
  </equality>
  <tendon>
{springs}
  </tendon>
  <actuator>
{nl.join(_actuator(l) for l in links if l.servo)}
  </actuator>
{keys}
</mujoco>
'''
