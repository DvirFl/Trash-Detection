"""Write MJCF: arms on a fixed body, or on a simplified rolling rover."""
from math import cos, pi, sin

from .design import ARMS, BASE_Z, BINS, BLADE_K, DECK_Z, MAST, WRIST_CAM, WRIST_CAM_TILT, Arm, Geom, Link

RGBA = {"alu": ".75 .77 .8 1", "servo": ".15 .16 .18 1", "steel": ".55 .57 .6 1",
        "rubber": ".9 .35 .1 1", "body": ".55 .35 .2 1", "bin": ".2 .5 .35 .5", "tire": ".1 .1 .1 1"}


def _v(t):
    return " ".join(f"{x:.6g}" for x in t)


def geom_xml(g: Geom, mass_cls="") -> str:
    cls = "pad" if g.pad else "arm"
    shape = (f'size="{_v(s / 2 for s in g.size)}" pos="{_v(g.pos)}"' if g.kind == "box"
             else f'size="{g.size[0]}" fromto="{_v(g.ends)}"')
    return f'<geom class="{cls}" type="{g.kind}" {shape} rgba="{RGBA[g.color]}"/>'


def _bbox(l: Link):
    lo, hi = [1e9] * 3, [-1e9] * 3
    for g in l.geoms:
        pts = ([tuple(p + s * d / 2 for p, d in zip(g.pos, g.size)) for s in (-1, 1)]
               if g.kind == "box" else [g.ends[:3], g.ends[3:]])
        pad = 0 if g.kind == "box" else g.size[0]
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


def link_xml(arm: Arm, l: Link, pos, ind: str) -> str:
    c, i = inertial(l)
    j = f'name="{l.name}" type="{l.joint}" axis="{_v(l.axis)}" range="{_v(l.range)}"'
    if l.spring:
        k, d, f0 = l.spring
        j += f' stiffness="{k}" damping="{d}" springref="{-f0 / k:.6g}"'
    elif l.joint == "slide":
        j += ' damping="2" armature="0.05"'
    else:
        j += ' damping="0.15" armature="0.01" frictionloss="0.05"'
    out = [f'{ind}<body name="{l.name}" pos="{_v(pos)}">',
           f'{ind}  <inertial pos="{_v(c)}" mass="{l.mass}" diaginertia="{_v(i)}"/>',
           f'{ind}  <joint {j}/>']
    out += [f"{ind}  {geom_xml(g)}" for g in l.geoms]
    if l.name in ("picker_roll", "grabber_wrist"):
        cam = WRIST_CAM if arm.name == "picker" else (0.03, 0, 0.045)
        out.append(f'{ind}  <camera name="{arm.name}_cam" pos="{_v(cam)}" '
                   f'xyaxes="0 -1 0 {sin(WRIST_CAM_TILT):.6g} 0 {cos(WRIST_CAM_TILT):.6g}" fovy="58"/>')
    post, grip, _ = arm.balance
    if l.name.endswith("_turret"):
        out.append(f'{ind}  <site name="{arm.name}_spring_a" pos="0 0 {arm.h_shoulder + post:.6g}" size="0.004"/>')
    if l.name.endswith("_upper"):
        out.append(f'{ind}  <site name="{arm.name}_spring_b" pos="{grip} 0 0" size="0.004"/>')
    if l.name in ("picker_float", "grabber_roll"):
        tip = arm.tool - sum(x.pos[0] for x in arm.links
                             if x.name in (f"{arm.name}_roll", "picker_float") and x.name.startswith(arm.name))
        out.append(f'{ind}  <site name="{arm.name}_grasp" pos="{tip:.6g} 0 0" size="0.003"/>')
    out += [link_xml(arm, k, k.pos, ind + "  ") for k in arm.links if k.parent == l.name]
    return "\n".join(out + [f"{ind}</body>"])


def deck_xml(ind="      ") -> str:
    out, t = [], 0.002
    for name, (x, y, z), (a, b, c), mass in BINS:
        walls = [((0, 0, -c / 2), (a, b, t))]
        walls += [((s * a / 2, 0, 0), (t, b, c)) for s in (-1, 1)]
        walls += [((0, s * b / 2, 0), (a, t, c)) for s in (-1, 1)]
        out += [f'<geom class="arm" name="{name}_{k}" type="box" pos="{_v((x+p[0], y+p[1], z+p[2]))}" '
                f'size="{_v(d / 2 for d in s)}" mass="{mass / 5}" rgba="{RGBA["bin"]}"/>'
                for k, (p, s) in enumerate(walls)]
    x, y, z = MAST
    out += [f'<geom class="arm" name="mast" type="capsule" size=".013" fromto="{x} {y} {DECK_Z} {x} {y} {z}" mass=".15"/>',
            f'<geom class="arm" name="mast_head" type="box" size=".02 .05 .02" pos="{x - .022} {y} {z}" mass=".15"/>',
            f'<camera name="mast_cam" pos="{x} {y} {z}" xyaxes="0 -1 0 .766 0 .643" fovy="51.9"/>']
    return "\n".join(ind + o for o in out)


def rover_xml(free: bool) -> str:
    """Body box plus six wheels at the positions in osr.urdf.xacro. Suspension is rigid."""
    out = ['    <body name="base_link" pos="0 0 %g">' % BASE_Z]
    if free:
        out.append('      <freejoint name="rover"/>')
    out.append(f'      <geom class="arm" name="chassis" type="box" size=".178 .127 .0705" pos="0 0 .0115" '
               f'mass="6.5" rgba="{RGBA["body"]}"/>')
    for name, x, y in (("front", .292, .20), ("middle", -.0036 + .019, .2817), ("rear", -.296, .189)):
        for s, side in ((1, "left"), (-1, "right")):
            out.append(f'''      <body name="{name}_wheel_{side}" pos="{x} {s * y:.4g} {.082 - BASE_Z:.6g}">
        <joint name="{name}_wheel_{side}" axis="0 1 0" damping=".05" armature=".01"/>
        <geom class="wheel" type="cylinder" size=".082 .05" euler="{pi / 2:.6f} 0 0" mass=".9" rgba="{RGBA["tire"]}"/>
      </body>''')
    return "\n".join(out)


def actuators() -> str:
    out = []
    for arm in ARMS:
        for l in arm.links:
            if not l.servo:
                continue
            force = l.servo.stall * l.ratio
            if l.joint == "slide":          # blade springs in series with the servo
                kp, kv, force = 2 * BLADE_K, 30, 10.0
            elif "jaw" in l.name:
                kp, kv, force = 20, 0.5, 1.5
            else:
                kp, kv = 300 * l.servo.count, 5 * l.servo.count
            out.append(f'    <position name="{l.name}" joint="{l.name}" kp="{kp}" kv="{kv}" '
                       f'ctrlrange="{_v(l.range)}" forcerange="{-force:.4g} {force:.4g}"/>')
    return "\n".join(out)


def springs() -> str:
    """Shoulder counterbalance. Zero free length gives a torque of peak * cos(shoulder)."""
    return "\n".join(
        f'    <spatial name="{a.name}_spring" stiffness="{a.balance[2] / (a.balance[0] * a.balance[1]):.6g}" '
        f'springlength="0" width="0.003"><site site="{a.name}_spring_a"/><site site="{a.name}_spring_b"/></spatial>'
        for a in ARMS)


def equalities() -> str:
    return "\n".join(f'    <joint joint1="{l.name}" joint2="{l.mimic[0]}" polycoef="0 {l.mimic[1]} 0 0 0"/>'
                     for a in ARMS for l in a.links if l.mimic)


def excludes() -> str:
    """Neighbouring links overlap at their joints."""
    out = []
    for a in ARMS:
        by = {l.name: l for l in a.links}
        for l in a.links:
            p = l.parent
            for _ in range(2):
                out.append(f'    <exclude body1="{l.name}" body2="{p}"/>')
                if p not in by:
                    break
                p = by[p].parent
        jaws = [l.name for l in a.links if "jaw" in l.name]
        if a.name == "grabber":             # tines interleave
            out.append(f'    <exclude body1="{jaws[0]}" body2="{jaws[1]}"/>')
    return "\n".join(out)


def build(base: str = "fixed", extra: str = "", assets: str = "", keys: str = "") -> str:
    """base: 'fixed' or 'free'. extra: XML added to the worldbody (terrain, litter)."""
    arms = "\n".join(link_xml(a, l, tuple(m + p for m, p in zip(a.mount, l.pos)), "      ")
                     for a in ARMS for l in a.links if l.parent == "base_link")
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
    </body>
{extra}
  </worldbody>
  <contact>
{excludes()}
  </contact>
  <equality>
{equalities()}
  </equality>
  <tendon>
{springs()}
  </tendon>
  <actuator>
{actuators()}
  </actuator>
{keys}
</mujoco>
'''
