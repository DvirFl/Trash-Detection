"""Building blocks shared by arms and grippers."""
from dataclasses import dataclass

from .servos import Servo


@dataclass(frozen=True)
class Geom:
    kind: str                # box | capsule | cylinder
    size: tuple              # box: full lengths; capsule/cylinder: (radius,)
    pos: tuple = (0, 0, 0)   # box centre
    ends: tuple = ()         # capsule/cylinder: (x0, y0, z0, x1, y1, z1)
    color: str = "alu"
    pad: bool = False        # rubber contact surface
    pitch: float = 0.0       # box only: turn about +y, rad


@dataclass(frozen=True)
class Link:
    name: str
    parent: str              # "" attaches a gripper link to its coupling face
    pos: tuple
    mass: float
    geoms: tuple
    joint: str = "hinge"     # hinge | slide | fixed
    axis: tuple = (0, 1, 0)
    range: tuple = (0.0, 0.0)
    servo: Servo | None = None
    ratio: float = 1.0       # output per servo torque (N per N*m for slides)
    gains: tuple = ()        # (kp, kv, force limit); empty uses the arm-joint defaults
    mimic: tuple = ()        # (joint name, multiplier)
    spring: tuple = ()       # (stiffness, damping, preload force)
