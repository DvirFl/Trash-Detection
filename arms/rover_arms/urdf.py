"""Write a URDF of the arms and their grippers, rooted at the OSR's base_link, for ROS and Gazebo."""
from math import atan2, hypot

from .design import ARMS, FACE_X, GRIPPERS, SLOTS, START
from .mjcf import RGBA, _v, inertial
from .parts import Geom, Link


def _geom(g: Geom) -> str:
    if g.kind == "box":
        o, s = f'xyz="{_v(g.pos)}" rpy="0 {g.pitch:.6g} 0"', f'<box size="{_v(g.size)}"/>'
    else:
        a, b = g.ends[:3], g.ends[3:]
        d = [q - p for p, q in zip(a, b)]
        mid = [(p + q) / 2 for p, q in zip(a, b)]
        o = f'xyz="{_v(mid)}" rpy="0 {atan2(hypot(d[0], d[1]), d[2]):.6g} {atan2(d[1], d[0]):.6g}"'
        s = f'<cylinder radius="{g.size[0]}" length="{hypot(*d):.6g}"/>'
    shape = f"<origin {o}/><geometry>{s}</geometry>"
    return (f'    <visual>{shape}<material name="{g.color}"/></visual>\n'
            f'    <collision>{shape}</collision>')


def _link(l: Link, parent: str, pos, lead: Link | None, rpy=(0, 0, 0)) -> str:
    c, i = inertial(l)
    kind = {"slide": "prismatic", "hinge": "revolute", "fixed": "fixed"}[l.joint]
    limit = ""
    if kind != "fixed":
        effort = lead.servo.stall * lead.ratio if lead else 10
        speed = lead.servo.speed / (100 if l.joint == "slide" else 1) if lead else 1
        limit = (f'\n    <axis xyz="{_v(l.axis)}"/>\n    <limit lower="{l.range[0]:.6g}" upper="{l.range[1]:.6g}" '
                 f'effort="{effort:.4g}" velocity="{speed:.3g}"/>')
    mimic = f'<mimic joint="{l.mimic[0]}_joint" multiplier="{l.mimic[1]}"/>' if l.mimic else ""
    return f'''  <link name="{l.name}">
    <inertial><origin xyz="{_v(c)}"/><mass value="{l.mass:.6g}"/><inertia ixx="{i[0]:.4g}" iyy="{i[1]:.4g}" izz="{i[2]:.4g}" ixy="0" ixz="0" iyz="0"/></inertial>
''' + "\n".join(_geom(g) for g in l.geoms) + f'''
  </link>
  <joint name="{l.name}_joint" type="{kind}">
    <parent link="{parent}"/><child link="{l.name}"/>
    <origin xyz="{_v(pos)}" rpy="{_v(rpy)}"/>{limit}{mimic}
  </joint>'''


def build(loadout: dict | None = None) -> str:
    out = ['<?xml version="1.0"?>', '<robot name="osr_litter_arms">', '  <link name="base_link"/>']
    out += [f'  <material name="{k}"><color rgba="{v}"/></material>' for k, v in RGBA.items()]
    for a in ARMS:
        for l in a.links:
            pos = a.mount if l.parent == "base_link" else l.pos
            out.append(_link(l, l.parent, pos, l))
    for g, w in (START if loadout is None else loadout).items():
        links = {l.name: l for l in GRIPPERS[g].links}
        for l in links.values():
            lead = l if l.servo else links.get(l.mimic[0]) if l.mimic else None
            if l.parent:
                out.append(_link(l, l.parent, l.pos, lead))
            elif w in SLOTS:
                pos, h = SLOTS[w]
                out.append(_link(l, "base_link", pos, lead, (0, 1.5707963, h)))
            else:
                out.append(_link(l, f"{w}_roll", (FACE_X, 0, 0), lead))
    return "\n".join(out + ["</robot>", ""])
