"""Rover + arms. Arms, bins and chassis box come from the arm design thread's MJCF; its rigid wheels
are replaced here with the JPL Open Source Rover's live rocker-bogie suspension.

Offsets and wheel size come from osr-rover-code/ROS/osr_gazebo/urdf/osr.urdf.xacro. Link masses are
estimates: the URDF ones sum to about 42 kg.
"""
from __future__ import annotations

import hashlib
import os
import sys
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np

ARMS_DIR = Path(os.environ.get("ROVER_ARMS_DIR") or Path(__file__).resolve().parents[2] / "arms")
sys.path.insert(0, str(ARMS_DIR))

from rover_arms import design, servos  # noqa: E402  (arm thread's package)

SPRING = 2.0      # N m, peak of the shoulder spring, so that the joints carry what arms-field/models/field_arm_tweezer.xml says
if os.environ.get("ROVER_ARM") == "field":       # the printed arm's link lengths and servos, until the package has it as a model
    _s, _one = design.SIZES["long"], servos.STS3215
    _kg, _spring = ((.25, .355, .13, .08), 4.0) if os.environ.get("ROVER_ARM_MASS") == "v1.1" else ((.311, .401, .239, .023), SPRING)
    design.SIZES["long"] = (_s[0], .27, .25, _s[3], (_one, _one.paired(), _one.paired(), _one), _kg, _spring, *(0. for _ in _s[7:]))
    # from arms v1.3 on: no tilt of the spring's post, and no elbow spring, which the printed arm doesn't have
    design.ARMS = tuple(design.arm(a.name, "long", a.mount[:2], a.swaps) for a in design.ARMS)
    design.BY_NAME = {a.name: a for a in design.ARMS}
    # its butt tin, from arms-field/cad/field.py: straight ahead of the left arm's turret
    _x, _y = design.BY_NAME["fl"].mount[:2]
    _tin = ("front_tin", (_x + .112, _y, design.DECK_Z - .092), (.070, .082, .120), .20)
    design.BINS = tuple(_tin if b[0] == "front_tin" else b for b in design.BINS)
    _drop = design.drop
    design.drop = lambda a, name: (_x + .112, _y, design.DECK_Z - .002) if name == "front_tin" else _drop(a, name)      # 30 mm above its rim

from rover_arms import analysis, grippers, ik, mjcf  # noqa: E402

from . import needle_hand, rake_hand  # noqa: E402

if os.environ.get("ROVER_ARM") == "field" and os.environ.get("ROVER_ARM_MASS") != "v1.1":     # its tweezer, as drawn
    for _n, _g in design.GRIPPERS.items():
        if _g.kind == "tweezer":                 # opens 30 mm in all; blades free over 46 mm, 1.5 N/mm
            _links = tuple(replace(l, range=(grippers.LIP, .0152 + grippers.LIP), gains=(3000., *l.gains[1:])) if "_jaw_" in l.name else l
                           for l in _g.links)
            design.GRIPPERS[_n] = replace(_g, links=_links, open_cmd=.0152 + grippers.LIP)

design.GRIPPERS.setdefault("needle_v", needle_hand.needle_v("needle_v", design, grippers))
design.GRIPPERS.setdefault("rake_v", rake_hand.rake("rake_v", grippers))
BASE_Z = design.BASE_Z
WHEEL_R, WHEEL_HALF_W = 0.082, 0.0505
ROCKER = (0.0163, 0.18, -0.0037)      # pivot in base_link (y mirrored)
BOGIE = (0.0996, 0.0, -0.0913)        # pivot in the rocker frame
FRONT_STEER = (0.1701, 0.0, 0.0767)   # in the bogie frame
REAR_STEER = (-0.3118, 0.0, -0.0304)  # in the rocker frame
MIDDLE = (-0.0948, 0.100, -0.0949)    # wheel centre in the bogie frame
MASS = dict(rocker=0.8, bogie=0.6, steer=0.35, wheel=0.5)

CAPSULE, CYL = mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_CYLINDER
_GREY, _BLACK = (.7, .7, .72, 1), (.08, .08, .08, 1)


def _link(body, a, b, mass):
    body.add_geom(type=CAPSULE, fromto=[*a, *b], size=[0.012, 0, 0], mass=mass, contype=0, conaffinity=0, rgba=_GREY)


def _actuator(spec, name, force):
    return spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                             forcelimited=True, forcerange=[-force, force])


def _wheel(spec, parent, name, pos):
    w = parent.add_body(name=f"wheel_{name}", pos=pos)
    w.add_joint(name=f"drive_{name}", axis=[0, 1, 0], armature=0.01, damping=0.05)
    w.add_geom(type=CYL, size=[WHEEL_R, WHEEL_HALF_W, 0], quat=[0.7071068, 0.7071068, 0, 0],
               mass=MASS["wheel"], friction=[0.7, 0.01, 0.001], rgba=_BLACK)
    _actuator(spec, f"drive_{name}", 5).set_to_velocity(kv=5.0)


def _steered(spec, parent, name, pos, drop):
    s = parent.add_body(name=f"steer_{name}", pos=pos)
    s.add_joint(name=f"steer_{name}", axis=[0, 0, 1], range=[-1.15, 1.15], armature=0.01, damping=0.3)
    _link(s, (0, 0, 0), (0, 0, drop + WHEEL_R + 0.01), MASS["steer"])
    _actuator(spec, f"steer_{name}", 5).set_to_position(kp=60.0, kv=3.0)
    _wheel(spec, s, name, (0, 0, drop))


def _suspension(spec, base):
    for side, sgn in (("l", 1), ("r", -1)):
        rocker = base.add_body(name=f"rocker_{side}", pos=[ROCKER[0], sgn * ROCKER[1], ROCKER[2]])
        rocker.add_joint(name=f"rocker_{side}", axis=[0, 1, 0], range=[-.5, .5], armature=.01, damping=1.0)
        _link(rocker, BOGIE, REAR_STEER, MASS["rocker"])
        _steered(spec, rocker, f"rear_{side}", REAR_STEER, -0.1607)
        bogie = rocker.add_body(name=f"bogie_{side}", pos=BOGIE)
        bogie.add_joint(name=f"bogie_{side}", axis=[0, 1, 0], range=[-.5, .5], armature=.01, damping=1.0)
        _link(bogie, (-.1, 0, -.02), FRONT_STEER, MASS["bogie"])
        _steered(spec, bogie, f"front_{side}", FRONT_STEER, -0.1700)
        _wheel(spec, bogie, f"middle_{side}", (MIDDLE[0], sgn * MIDDLE[1], MIDDLE[2]))
    eq = spec.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, objtype=mujoco.mjtObj.mjOBJ_JOINT,
                           name1="rocker_l", name2="rocker_r")   # differential
    data = np.zeros(mujoco.mjNEQDATA)
    data[1] = -1
    eq.data = data


def load_rover(loadout: dict[str, str] | None = None, swappable: bool = False, arms=None) -> mujoco.MjSpec:
    """Spec holding the rover (facing +x, origin under base_link) and no ground.

    loadout: gripper name -> arm or rack slot. swappable: grippers are held by welds that can be switched.
    arms: names of the arms to fit, default all."""
    spec = mujoco.MjSpec.from_string(mjcf.build("fixed", loadout, swappable))
    for key in list(spec.keys):
        spec.delete(key)
    for g in list(spec.worldbody.geoms):
        spec.delete(g)
    for light in list(spec.worldbody.lights):
        spec.delete(light)
    base = spec.body("base_link")
    for b in list(base.bodies):
        if "_wheel_" in b.name:
            spec.delete(b)
    base.pos[2] = BASE_Z + .003
    base.add_freejoint(name="rover")
    for a in design.BY_NAME:
        if arms is not None and a not in arms:
            spec.delete(spec.body(f"{a}_turret"))
    _suspension(spec, base)
    return spec


def load_stand(loadout: dict[str, str], arms: list[str]) -> mujoco.MjSpec:
    """The same arms on a fixed stand of the same height: no wheels, nothing moves but the arms."""
    spec = load_rover(loadout, arms=arms)
    for e in list(spec.equalities):
        if e.name1 == "rocker_l":
            spec.delete(e)
    for name in ("rocker_l", "rocker_r"):
        spec.delete(spec.body(name))
    spec.delete(spec.joint("rover"))
    return spec


def arms_version() -> str:
    """Short hash of the arm model, stored with results because the design is still moving."""
    return hashlib.sha256(mjcf.build("fixed").encode()).hexdigest()[:10]


def place_gripper(model, data, gripper: str, place: str) -> None:
    """Put a swappable gripper's free body where its arm or rack slot holds it. Needs fresh kinematics."""
    joint = f"{gripper}_base_free"
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint) < 0:
        return                                            # rigidly attached
    if place in design.SLOTS:
        body, (rel, heading) = data.body("base_link"), design.SLOTS[place]
        quat = np.array(mjcf.slot_quat(heading))
    else:
        body, rel, quat = data.body(f"{place}_roll"), (design.FACE_X, 0, 0), np.array([1.0, 0, 0, 0])
    q = np.zeros(4)
    mujoco.mju_mulQuat(q, body.xquat, quat)
    data.joint(joint).qpos[:] = [*(body.xpos + body.xmat.reshape(3, 3) @ rel), *q]


def drive_command(v: float, omega: float) -> dict[str, float]:
    """Ackermann commands (actuator -> ctrl) for body speed v [m/s] and yaw rate omega [rad/s]."""
    wheels = {"front": (ROCKER[0] + BOGIE[0] + FRONT_STEER[0], ROCKER[1]),
              "middle": (ROCKER[0] + BOGIE[0] + MIDDLE[0], ROCKER[1] + MIDDLE[1]),
              "rear": (ROCKER[0] + REAR_STEER[0], ROCKER[1])}
    out, sign = {}, -1.0 if v < 0 else 1.0
    for where, (x, y) in wheels.items():
        for side, s in (("l", 1), ("r", -1)):
            vx, vy = v - omega * s * y, omega * (x - wheels["middle"][0])
            out[f"drive_{where}_{side}"] = (vx if where == "middle" else sign * np.hypot(vx, vy)) / WHEEL_R
            if where != "middle":
                angle, speed = float(np.arctan2(sign * vy, sign * vx)), out[f"drive_{where}_{side}"]
                if abs(angle) > np.pi / 2:                  # turning on the spot: steer the short way, roll backwards
                    angle, speed = angle - np.copysign(np.pi, angle), -speed
                out[f"steer_{where}_{side}"], out[f"drive_{where}_{side}"] = angle, speed
    return out
