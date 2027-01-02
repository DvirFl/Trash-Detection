"""Simulate the OSR suspension climbing a curb: which wheel gearbox, load and approach angle get it up?

The body has no collision shape, so this tests wheels, grip and weight, not clearance. Masses of wheels and links are guesses.
"""
from math import cos, pi, radians, sin
from multiprocessing import Pool

import mujoco
import numpy as np

KGCM = 0.0980665
STALL = {"26.9:1": 38.0, "50.9:1": 68.4, "71.2:1": 93.6, "99.5:1": 133.2}      # kg.cm at 12 V, goBILDA 5203 series
LOADS = {"empty bin": (24, -0.025), "5 kg": (29, -0.112), "6 kg": (30, -0.126)}  # total mass, centre of mass x
WHEELS = ("fl", "fr", "ml", "mr", "rl", "rr")
R, V, REAR, WHEEL_KG, LINK_KG = 0.082, 0.15, -0.296, 0.9, 0.6


def rover_xml(step: float, mu: float, mass: float, com_x: float, yaw: float) -> str:
    grip = f'friction="{mu} .005 .0001"'
    body = mass - 6 * WHEEL_KG - 4 * LINK_KG
    x = (mass * com_x - 2 * WHEEL_KG * (.292 + .0154 + REAR) - 2 * LINK_KG * (REAR / 2 + .15)) / body
    z = (6 * WHEEL_KG * .192 + 4 * LINK_KG * .09) / body

    def wheel(name, x, y, z):
        return (f'<body name="{name}" pos="{x} {y} {z}"><joint name="{name}" axis="0 1 0" damping=".02" armature=".01"/>'
                f'<geom type="cylinder" size="{R} .045" euler="90 0 0" mass="{WHEEL_KG}" condim="4" priority="2" {grip}/></body>')

    def link(span):
        return f'<geom type="capsule" size=".012" fromto="{span}" mass="{LINK_KG}" contype="0" conaffinity="0"/>'
    sides = "".join(
        f'<body name="rocker_{s}" pos=".0163 {y * .18} -.0037">'
        f'<joint name="rocker_{s}" axis="0 1 0" range="-28.6 28.6" damping=".3"/>{link(f"0 0 0 {REAR - .0163} 0 -.03")}'
        f'{wheel("r" + s, REAR - .0163, y * .02, -.1883)}<body name="bogie_{s}" pos=".0996 0 -.0913">'
        f'<joint name="bogie_{s}" axis="0 1 0" range="-28.6 28.6" damping=".3"/>{link("-.1 0 -.05 .176 0 0")}'
        f'{wheel("m" + s, -.1005, y * .10, -.097)}{wheel("f" + s, .1761, y * .02, -.097)}</body></body>'
        for s, y in (("l", 1), ("r", -1)))
    motors = "".join(f'<motor joint="{w}"/>' for w in WHEELS)
    c = cos(yaw)
    return f'''<mujoco><compiler angle="degree" autolimits="true"/>
<option timestep=".001" cone="elliptic" impratio="10" integrator="implicitfast"/>
<worldbody><geom type="plane" size="9 9 .1" {grip}/>
<body pos="{.55 / c + 3 * c} {3 * sin(yaw)} {step / 2}" euler="0 0 {yaw * 180 / pi}"><geom type="box" size="3 5 {step / 2}" {grip}/></body>
<body name="base" pos="0 0 .276"><freejoint/><inertial pos="{x} 0 {z}" mass="{body}" diaginertia=".25 .5 .6"/>{sides}</body></worldbody>
<equality><joint joint1="rocker_l" joint2="rocker_r" polycoef="0 -1 0 0 0" solref=".004 1"/></equality>
<actuator>{motors}</actuator></mujoco>'''


def climb(case) -> tuple[bool, float]:
    """Returns (all six wheels on top, largest lean in deg). Motors are held to 80% of stall."""
    step, mu, load, gear, angle, offset = case
    yaw = radians(angle)
    m = mujoco.MjModel.from_xml_string(rover_xml(step, mu, *LOADS[load], yaw))
    d = mujoco.MjData(m)
    d.qpos[1] = offset
    dof, cap = [m.joint(w).dofadr[0] for w in WHEELS], .8 * STALL[gear] * KGCM
    total, lean = np.zeros(6), 0.0
    while d.time < 1.9 / cos(yaw) / V + 6:
        heading = 2 * np.arctan2(d.qpos[6], d.qpos[3])
        turn = np.array([1, -1] * 3) * np.clip(heading * 3, -.5, .5) * V / R
        error = (V / R if d.time > .5 else 0) + turn - d.qvel[dof]
        total = np.clip(total + error * .012, -cap, cap)
        d.ctrl[:] = np.clip(3 * error + total, -cap, cap)
        mujoco.mj_step(m, d)
        lean = max(lean, np.degrees(np.arccos(np.clip(d.body("base").xmat[8], -1, 1))))
        if lean > 60:
            return False, lean
    return min(d.body(w).xpos[2] for w in WHEELS) > step + .06, lean


if __name__ == "__main__":
    groups = [(h, mu, load, g, a) for load in LOADS for mu in (.8, .6) for h in (.10, .15) for g in STALL for a in (0, 30, 45)]
    with Pool() as pool:
        runs = pool.map(climb, [(*g, y) for g in groups for y in (0, .1, .2)])
    for i, (h, mu, load, gear, angle) in enumerate(groups):
        got = runs[3 * i:3 * i + 3]
        print(f"{load:9s} grip {mu}  step {h * 100:.0f} cm  {gear}  {angle:2d} deg from straight on: "
              f"{sum(ok for ok, _ in got)} of 3, lean up to {max(x for _, x in got):.0f} deg")
