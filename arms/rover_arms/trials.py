"""Scripted single-item pickups in MuJoCo, used to sanity check the gripper geometry."""
from dataclasses import dataclass
from math import pi, radians

import mujoco
import numpy as np

from . import ik, mjcf
from .design import ARMS, BASE_Z, CARRY

PICKER, GRABBER = ARMS


@dataclass(frozen=True)
class Item:
    name: str
    arm: object
    radius: float
    length: float
    mass: float
    pos: tuple                 # resting centre, world frame
    grasp_z: float             # grasp point height, world frame
    open: float
    close: float
    crack: float = 0.0         # crack width, 0 for flat ground
    pitch: float = pi / 2
    friction: float = 0.6
    squash: float = 0.0        # contact softness time constant
    roll: float = 0.0          # pi/2 turns the jaw stroke by a quarter turn
    axis: str = "y"            # direction the item lies along
    error: tuple = (0.003, 0.003)   # aiming error tested in x and y


def scene(it: Item, offset) -> str:
    x, y, z = it.pos
    x, y = x + offset[0], y + offset[1]
    solref = f'solref="{it.squash} 1"' if it.squash else ""
    rot = f"{pi / 2} 0 0" if it.axis == "y" else f"0 {pi / 2} 0"
    extra = (f'<body name="item" pos="{x} {y} {z}"><freejoint/>'
             f'<geom type="cylinder" size="{it.radius} {it.length / 2}" euler="{rot}" mass="{it.mass}" '
             f'friction="{it.friction} .005 .0005" condim="6" rgba=".95 .75 .4 1" {solref}/></body>')
    xml = mjcf.build("fixed")
    if it.crack:                # raise two slabs so that the crack is 25 mm deep
        cx = x
        slabs = "".join(f'<geom type="box" pos="{cx + s * (it.crack / 2 + .15)} 0 -.0125" size=".15 .5 .0125" '
                        f'friction=".8 .005 .0001" rgba=".7 .7 .68 1"/>' for s in (-1, 1))
        xml = xml.replace('name="ground" type="plane"', 'name="ground" pos="0 0 -.025" type="plane"')
        extra += slabs
    return xml.replace("  </worldbody>", extra + "\n  </worldbody>")


def run(it: Item, offset=(0.0, 0.0), record=None, yaw=0.0, dz=0.0) -> bool:
    """Approach, close, lift 150 mm, hold 1 s. True when the item is still held.

    offset, yaw and dz are aiming errors."""
    m = mujoco.MjModel.from_xml_string(scene(it, offset))
    d = mujoco.MjData(m)
    jaw = "picker_jaw_l" if it.arm is PICKER else "grabber_jaw_u"
    for a in ARMS:
        for k, v in CARRY[a.name].items():
            d.joint(f"{a.name}_{k}").qpos[0] = d.actuator(f"{a.name}_{k}").ctrl[0] = v

    def at(h, back=0.0):
        t = (it.pos[0] - back, it.pos[1], it.grasp_z + dz + h - BASE_Z)
        return ik.solve(it.arm, t, it.pitch, it.roll + yaw)

    low = it.pitch < 1
    above = at(0.0, 0.14) if low else at(0.08)
    for k, v in above.items():
        d.joint(k).qpos[0] = v
    d.joint(jaw).qpos[0] = it.open
    near = at(0.0, 0.03) if low else at(0.032)          # settle just outside, then go in
    plan = [(above, it.open, 0.3), (near, it.open, 0.8), (near, it.open, 0.3), (at(0.0), it.open, 0.7), (at(0.0), it.close, 0.8),
            (at(0.15), it.close, 1.5), (at(0.15), it.close, 1.0)]
    prev, grip0 = above, it.open
    for goal, grip, secs in plan:
        n = int(secs / m.opt.timestep)
        for i in range(n):
            f = min(1.0, i / (0.8 * n))
            for k in goal:
                # Cancel gravity sag, as wrist-camera servoing would. it.error is what remains.
                v = m.joint(k).dofadr[0]
                sag = (d.qfrc_bias[v] - d.qfrc_passive[v]) / m.actuator(k).gainprm[0]
                d.actuator(k).ctrl[0] = prev[k] + f * (goal[k] - prev[k]) + sag
            d.actuator(jaw).ctrl[0] = grip0 + f * (grip - grip0)
            mujoco.mj_step(m, d)
            if record is not None and i % 20 == 0:
                record(m, d)
        prev, grip0 = goal, grip
    return bool(d.body("item").xpos[2] > it.pos[2] + 0.10)


BUTT = dict(arm=PICKER, radius=0.0039, length=0.027, mass=0.0003, squash=0.01)
SHUT = radians(-4)
BIG = (0.010, 0.010)
ACROSS = dict(open=0.0065, close=0.0027, roll=pi / 2)    # closes 1.2 mm past the butt: 1.5 N
ENDS = dict(open=0.019, close=0.0125)                    # closes 1 mm past each end: 1.2 N
ITEMS = (
    Item("butt on flat sidewalk, across", pos=(0.44, 0.05, 0.004), grasp_z=0.001, **{**ACROSS, "open": 0.012}, **BUTT),
    Item("butt on flat sidewalk, by its ends", pos=(0.44, 0.05, 0.004), grasp_z=0.001, **ENDS, **BUTT),
    Item("butt in 15 mm crack, across", pos=(0.44, 0.05, -0.0208), grasp_z=-0.021, crack=0.015, **ACROSS, **BUTT,
         error=(0.0010, 0.003)),
    # In a narrow crack the blades go in edge-on and take the butt by its ends.
    Item("butt in 15 mm crack, by its ends", pos=(0.44, 0.05, -0.0208), grasp_z=-0.021, crack=0.015, **ENDS, **BUTT),
    Item("butt in 10 mm crack, by its ends", pos=(0.44, 0.05, -0.0208), grasp_z=-0.021, crack=0.010, **ENDS,
         **BUTT, error=(0.0015, 0.003)),
    Item("empty 330 ml can", GRABBER, 0.033, 0.115, 0.014, (0.55, -0.1, 0.034), 0.030, radians(45), SHUT, error=BIG),
    Item("full 0.5 L bottle", GRABBER, 0.0325, 0.20, 0.52, (0.42, -0.1, 0.034), 0.030, radians(45), SHUT, error=BIG),
    # Under a shrub the jaws open sideways so that they stay clear of ground and branches.
    Item("can under shrub, arm low", GRABBER, 0.033, 0.115, 0.014, (0.70, -0.1, 0.034), 0.045, radians(45), SHUT,
         pitch=radians(15), roll=pi / 2, axis="x", error=BIG),
)
