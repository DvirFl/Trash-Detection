"""Single source of truth for both arms. SI units, radians.

Frames follow osr.urdf.xacro: x forward, y left, z up, base_link 0.273745 m above ground.
Every pitch joint turns about +y, so positive pitch moves the tool down. At q = 0 the arm
points straight ahead. Each link's +x axis runs along the link.
"""
from dataclasses import dataclass, field
from math import radians as rad

from .servos import STS3215, STS3250, Servo

BASE_Z = 0.273745            # base_link height above ground (osr.urdf.xacro)
DECK_Z = 0.082               # deck above base_link (body.stl bounds)


@dataclass(frozen=True)
class Geom:
    kind: str                # box | capsule | cylinder
    size: tuple              # box: full lengths; capsule/cylinder: (radius,)
    pos: tuple = (0, 0, 0)   # box centre
    ends: tuple = ()         # capsule/cylinder: (x0, y0, z0, x1, y1, z1)
    color: str = "alu"
    pad: bool = False        # rubber contact surface


@dataclass(frozen=True)
class Link:
    name: str
    parent: str
    pos: tuple
    mass: float
    geoms: tuple
    joint: str = "hinge"     # hinge | slide
    axis: tuple = (0, 1, 0)
    range: tuple = (0.0, 0.0)
    servo: Servo | None = None
    ratio: float = 1.0       # output torque per servo torque (N per N*m for slides)
    mimic: tuple = ()        # (joint name, multiplier)
    spring: tuple = ()       # (stiffness, damping, preload force)
    drop_speed: float = 0.0


@dataclass(frozen=True)
class Arm:
    name: str
    mount: tuple             # on base_link
    h_shoulder: float        # shoulder pitch axis above deck
    upper: float
    fore: float
    tool: float              # wrist pitch axis to grasp point
    payload: float           # design payload, kg
    side: int                # +1 left, -1 right
    balance: tuple           # shoulder spring: (post height, arm attachment, peak N*m)
    links: tuple = field(default_factory=tuple)


# Wrist camera (RealSense D405, 42 x 42 x 23 mm, 60 g): lens position on picker_roll and inward tilt.
# It turns with the jaws, so the sprung hand never hides the tips.
WRIST_CAM, WRIST_CAM_TILT, WRIST_CAM_MASS = (-0.015, 0.0, 0.045), rad(19), 0.060

BLADE_W, BLADE_T, BLADE_L = 0.004, 0.0009, 0.050
LIP = 0.0008                 # inward lip at the blade tip, which hooks under a butt
BLADE_K = 3 * 200e9 * BLADE_W * BLADE_T**3 / 12 / BLADE_L**3   # N/m at each picker tip


def _serial(n, side, h, upper, fore, dims, servos, masses) -> list[Link]:
    """Yaw, shoulder, elbow, wrist pitch and wrist roll shared by both arms."""
    w, r = dims
    yaw = (rad(-60), rad(205)) if side > 0 else (rad(-205), rad(60))
    sv = servos
    return [
        Link(f"{n}_turret", "base_link", (0, 0, 0), masses[0], (
            Geom("cylinder", (0.032,), ends=(0, 0, 0.002, 0, 0, 0.03)),
            Geom("box", (0.045, 0.07, h - 0.01), (0, 0, 0.03 + (h - 0.03) / 2), color="servo")),
            axis=(0, 0, 1), range=yaw, servo=sv[0]),
        Link(f"{n}_upper", f"{n}_turret", (0, 0, h), masses[1], (
            Geom("capsule", (r,), ends=(0.03, 0, 0, upper - 0.03, 0, 0)),
            Geom("box", (0.05, w, 0.035), (upper - 0.01, 0, 0), color="servo")),
            range=(rad(-190), rad(40)), servo=sv[1]),
        Link(f"{n}_fore", f"{n}_upper", (upper, 0, 0), masses[2], (
            Geom("capsule", (r * 0.85,), ends=(0.03, 0, 0, fore - 0.035, 0, 0)),),
            range=(rad(0), rad(155)), servo=sv[2]),
        Link(f"{n}_wrist", f"{n}_fore", (fore, 0, 0), masses[3], (
            Geom("box", (0.05, 0.03, 0.036), (0.012, 0, 0), color="servo"),),
            range=(rad(-125), rad(125)), servo=sv[3]),
    ]


def picker() -> Arm:
    """Fine arm: cigarette butts, bottle caps, foil, items in cracks."""
    n, h, up, fo = "picker", 0.065, 0.24, 0.24
    links = _serial(n, +1, h, up, fo, (0.045, 0.011),
                    (STS3215, STS3250, STS3215, STS3215), (0.20, 0.17, 0.10, 0.08))
    x, y, z = WRIST_CAM
    links += [
        Link("picker_roll", "picker_wrist", (0.045, 0, 0), 0.045 + WRIST_CAM_MASS, (
            Geom("cylinder", (0.014,), ends=(0, 0, 0, 0.018, 0, 0)),
            Geom("box", (0.023, 0.042, 0.042), (x - 0.0125, y, z + 0.003), color="servo")),
            axis=(1, 0, 0), range=(rad(-100), rad(100)), servo=STS3215),
        # Sprung float: the tips can land on a surface whose height is 15 mm uncertain.
        Link("picker_float", "picker_roll", (0.022, 0, 0), 0.085, (
            Geom("box", (0.036, 0.046, 0.026), (0.018, 0, 0), color="servo"),),
            joint="slide", axis=(-1, 0, 0), range=(0.0, 0.015), spring=(150.0, 3.0, 1.2)),
    ]
    for s, side in ((1, "l"), (-1, "r")):
        links.append(Link(
            f"picker_jaw_{side}", "picker_float", (0.036, 0, 0), 0.010, (
                Geom("box", (0.010, 0.008, 0.014), (0.005, s * 0.005, 0)),
                # Spring-steel blade, 50 mm free length. It bends about 1.2 N/mm, and that
                # bend sets the grip force, because the servo cannot resolve 1 N at the rack.
                Geom("box", (0.050, BLADE_T, BLADE_W), (0.033, s * (0.0005 + BLADE_T / 2), 0), color="steel"),
                # Silicone pad at the tip.
                Geom("box", (0.014, 0.0005, BLADE_W), (0.051, s * 0.00025, 0), color="rubber", pad=True),
                Geom("box", (0.0008, LIP + 0.0005, BLADE_W), (0.0576, s * (0.0005 - LIP) / 2, 0), color="rubber", pad=True)),
            joint="slide", axis=(0, s, 0), range=(LIP, 0.020),
            # Pinion r = 10 mm, two racks: 1 N*m gives 100 N total, 50 N per jaw.
            servo=STS3215 if s > 0 else None, ratio=100.0,
            mimic=() if s > 0 else ("picker_jaw_l", 1.0)))
    return Arm(n, (0.130, 0.075, DECK_Z), h, up, fo, 0.155, 0.05, +1, (0.05, 0.10, 1.0), tuple(links))


def _tine(y, s):
    """Curved tine in the x-z plane. s = +1 upper jaw, -1 lower jaw."""
    pts = [(0.0, 0.010), (0.045, 0.030), (0.090, 0.026), (0.125, 0.004)]
    return tuple(Geom("capsule", (0.003,), ends=(x0, y, s * z0, x1, y, s * z1),
                      color="rubber" if i == 2 else "steel", pad=i > 0)
                 for i, ((x0, z0), (x1, z1)) in enumerate(zip(pts, pts[1:])))


def grabber() -> Arm:
    """Long arm: cans, bottles, wrappers, and litter in or under shrubs."""
    n, h, up, fo = "grabber", 0.075, 0.32, 0.30
    links = _serial(n, -1, h, up, fo, (0.05, 0.0125),
                    (STS3250, STS3250.paired(), STS3250, STS3215), (0.25, 0.28, 0.13, 0.08))
    links += [
        Link("grabber_roll", "grabber_wrist", (0.045, 0, 0), 0.15, (
            Geom("box", (0.050, 0.046, 0.026), (0.025, 0, 0), color="servo"),),
            axis=(1, 0, 0), range=(rad(-180), rad(180)), servo=STS3215),
    ]
    # Interleaved tines: 3 above, 2 below. Grass and twigs pass between them.
    for s, side, ys in ((1, "u", (-0.03, 0.0, 0.03)), (-1, "d", (-0.015, 0.015))):
        geoms = (Geom("box", (0.010, 0.070, 0.008), (0, 0, s * 0.008)),) + sum(
            (_tine(y, s) for y in ys), ())
        links.append(Link(
            f"grabber_jaw_{side}", "grabber_roll", (0.055, 0, s * 0.006), 0.045, geoms,
            axis=(0, -s, 0), range=(rad(-4), rad(55)),
            servo=STS3215 if s > 0 else None,
            mimic=() if s > 0 else ("grabber_jaw_u", 1.0)))
    return Arm(n, (0.130, -0.075, DECK_Z), h, up, fo, 0.205, 0.50, -1, (0.05, 0.10, 4.0), tuple(links))


ARMS = (picker(), grabber())

# Bins on the deck behind the arms, in base_link: (name, centre, inner size, mass)
BINS = (
    ("butt_tin", (-0.010, 0.075, DECK_Z + 0.061), (0.09, 0.09, 0.12), 0.25),
    ("main_bin", (-0.165, 0.0, DECK_Z + 0.101), (0.20, 0.24, 0.20), 0.45),
)

# Release points above the bins, in base_link. The grabber stays 80 mm off-centre to clear the mast.
DROPS = {"picker": (-0.010, 0.075, DECK_Z + 0.16), "grabber": (-0.150, -0.080, DECK_Z + 0.25)}

HOVER = {"picker": 0.12, "grabber": 0.0}    # come in this far above the release point

# Camera mast from the vision design: (x, y, camera height) in base_link.
MAST = (0.05, 0.0, 0.50)

# Carry pose per arm: folded out to the side, clear of mast_cam's view.
CARRY = {a.name: {"turret": a.side * rad(120), "upper": rad(-45), "fore": rad(150), "wrist": rad(-60)}
         for a in ARMS}

# Old carry pose, which blocks mast_cam. Kept only until garbage_sim uses CARRY.
READY = {"upper": rad(-100), "fore": rad(150), "wrist": rad(40)}

# Raised pose for turning between the ground and the bins: clears wheels, bins and the other arm.
TRANSIT = {"upper": rad(-85), "fore": rad(60), "wrist": rad(95)}
