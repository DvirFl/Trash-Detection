"""Write a URDF of both arms, rooted at the OSR's base_link, for ROS and Gazebo."""
from math import atan2, hypot

from .design import ARMS, Geom
from .mjcf import RGBA, _v, inertial


def _geom(g: Geom) -> str:
    if g.kind == "box":
        o, s = f'xyz="{_v(g.pos)}" rpy="0 0 0"', f'<box size="{_v(g.size)}"/>'
    else:
        a, b = g.ends[:3], g.ends[3:]
        d = [q - p for p, q in zip(a, b)]
        mid = [(p + q) / 2 for p, q in zip(a, b)]
        pitch, yaw = atan2(hypot(d[0], d[1]), d[2]), atan2(d[1], d[0])
        o = f'xyz="{_v(mid)}" rpy="0 {pitch:.6g} {yaw:.6g}"'
        s = f'<cylinder radius="{g.size[0]}" length="{hypot(*d):.6g}"/>'
    col = f'<collision><origin {o}/><geometry>{s}</geometry></collision>'
    return (f'    <visual><origin {o}/><geometry>{s}</geometry>'
            f'<material name="{g.color}"/></visual>\n    {col}')


def build() -> str:
    out = ['<?xml version="1.0"?>', '<robot name="osr_litter_arms">', '  <link name="base_link"/>']
    out += [f'  <material name="{k}"><color rgba="{v}"/></material>' for k, v in RGBA.items()]
    for arm in ARMS:
        for l in arm.links:
            c, i = inertial(l)
            pos = tuple(m + p for m, p in zip(arm.mount, l.pos)) if l.parent == "base_link" else l.pos
            kind = "prismatic" if l.joint == "slide" else "revolute"
            lead = l if l.servo else next((x for x in arm.links if l.mimic and x.name == l.mimic[0]), None)
            effort = lead.servo.stall * lead.ratio if lead else 10
            speed = (lead.servo.speed / (100 if l.joint == "slide" else 1)) if lead else 1
            mimic = f'<mimic joint="{l.mimic[0]}_joint" multiplier="{l.mimic[1]}"/>' if l.mimic else ""
            out.append(f'''  <link name="{l.name}">
    <inertial><origin xyz="{_v(c)}"/><mass value="{l.mass}"/><inertia ixx="{i[0]:.4g}" iyy="{i[1]:.4g}" izz="{i[2]:.4g}" ixy="0" ixz="0" iyz="0"/></inertial>
''' + "\n".join(_geom(g) for g in l.geoms) + f'''
  </link>
  <joint name="{l.name}_joint" type="{kind}">
    <parent link="{l.parent}"/><child link="{l.name}"/>
    <origin xyz="{_v(pos)}"/><axis xyz="{_v(l.axis)}"/>
    <limit lower="{l.range[0]:.6g}" upper="{l.range[1]:.6g}" effort="{effort:.4g}" velocity="{speed:.3g}"/>{mimic}
  </joint>''')
    return "\n".join(out + ["</robot>", ""])
