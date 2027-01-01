"""Arms, coupling, tool rack and bins. SI units, radians.

Frames follow osr.urdf.xacro: x forward, y left, z up, base_link 0.273745 m above ground.
Every pitch joint turns about +y, so positive pitch moves the tool down. At q = 0 the arm
points straight ahead. Each link's +x axis runs along the link.
"""
from dataclasses import dataclass, field
from math import radians as rad

from .grippers import MAKERS, Gripper
from .parts import Geom, Link
from .servos import STS3215, STS3250

BASE_Z = 0.273745            # base_link height above ground (osr.urdf.xacro)
DECK_Z = 0.082               # deck above base_link (body.stl bounds)
JOINTS = ("turret", "upper", "fore", "wrist", "roll")

ROLL_X = 0.045               # wrist axis to roll frame
FACE_X = 0.030               # roll frame to coupling face
# Wrist camera (RealSense D405, 42 x 42 x 23 mm, 60 g): lens position on <arm>_roll and inward tilt.
# It turns with the jaws, so the hand never hides the tips.
CAM, CAM_TILT, CAM_MASS = (-0.015, 0.0, 0.045), rad(19), 0.060


@dataclass(frozen=True)
class Arm:
    name: str
    size: str                # long | short
    mount: tuple             # on base_link
    h_shoulder: float        # shoulder pitch axis above deck
    upper: float
    fore: float
    side: int                # +1 left, -1 right
    balance: tuple           # shoulder spring: (post height, arm attachment, peak N*m)
    swaps: bool              # can reach the tool rack
    links: tuple = field(default_factory=tuple)

    def tool(self, g: Gripper | None) -> float:
        """Wrist pitch axis to grasp point, or to the bare coupling face."""
        return ROLL_X + FACE_X + (g.reach if g else 0.0)


SIZES = {  # shoulder height, upper, fore, (elbow width, tube radius), servos, link masses, spring, roll range
    "long": (0.075, 0.32, 0.30, (0.05, 0.0125), (STS3250, STS3250.paired(), STS3250, STS3215),
             (0.25, 0.28, 0.13, 0.08), 4.0),
    "short": (0.065, 0.24, 0.24, (0.045, 0.011), (STS3215, STS3250, STS3215, STS3215),
              (0.20, 0.17, 0.10, 0.08), 1.0),
}


def arm(n: str, size: str, xy: tuple, swaps: bool) -> Arm:
    h, up, fo, (w, r), sv, kg, spring = SIZES[size]
    side = 1 if xy[1] > 0 else -1
    links = (
        Link(f"{n}_turret", "base_link", (0, 0, 0), kg[0], (
            Geom("cylinder", (0.032,), ends=(0, 0, 0.002, 0, 0, 0.03)),
            Geom("box", (0.045, 0.07, h - 0.01), (0, 0, 0.03 + (h - 0.03) / 2), color="servo")),
            axis=(0, 0, 1), range=tuple(sorted((-side * rad(35 if swaps else 60), side * rad(225 if swaps else 205)))), servo=sv[0]),
        Link(f"{n}_upper", f"{n}_turret", (0, 0, h), kg[1], (
            Geom("capsule", (r,), ends=(0.03, 0, 0, up - 0.03, 0, 0)),
            Geom("box", (0.05, w, 0.035), (up - 0.01, 0, 0), color="servo")),
            range=(rad(-190), rad(40)), servo=sv[1]),
        Link(f"{n}_fore", f"{n}_upper", (up, 0, 0), kg[2], (
            Geom("capsule", (r * 0.85,), ends=(0.03, 0, 0, fo - 0.035, 0, 0)),),
            range=(0.0, rad(155)), servo=sv[2]),
        Link(f"{n}_wrist", f"{n}_fore", (fo, 0, 0), kg[3], (
            Geom("box", (0.05, 0.03, 0.036), (0.012, 0, 0), color="servo"),),
            range=(rad(-125), rad(125)), servo=sv[3]),
        # Carries the camera and the arm half of the coupling.
        Link(f"{n}_roll", f"{n}_wrist", (ROLL_X, 0, 0), 0.045 + 0.025 + CAM_MASS, (
            Geom("cylinder", (0.014,), ends=(0, 0, 0, 0.018, 0, 0)),
            Geom("box", (0.012, 0.034, 0.018), (FACE_X - 0.006, 0, 0), color="steel"),
            Geom("box", (0.023, 0.042, 0.042), (CAM[0] - 0.0125, 0, CAM[2] + 0.003), color="servo")),
            axis=(1, 0, 0), range=(rad(-150), rad(150)), servo=STS3215),
    )
    return Arm(n, size, (*xy, DECK_Z), h, up, fo, side, (0.05, 0.10, spring), swaps, links)


ARMS = (
    arm("fl", "long", (0.130, 0.090), True),
    arm("fr", "long", (0.130, -0.090), True),
    arm("rl", "short", (-0.135, 0.090), False),
    arm("rr", "short", (-0.135, -0.090), False),
)
BY_NAME = {a.name: a for a in ARMS}

# Every gripper, and where it starts: an arm name or a rack slot. needle_1 is a trial gripper, so it
# is not fitted by default; give it a place in a loadout to use it.
GRIPPERS = {k: MAKERS[k.split("_")[0]](k) for k in
            ("tweezer_fl", "tweezer_fr", "tweezer_rl", "tweezer_rr", "tines_1", "flat_1", "needle_1")}
START = {"tweezer_fl": "fl", "tweezer_fr": "fr", "tweezer_rl": "rl", "tweezer_rr": "rr",
         "tines_1": "slot_2", "flat_1": "slot_3"}

# Rack on the deck. Grippers hang tips down in open pockets and lift straight out.
# Slot: coupling face (x, y, z) in base_link, and the heading of the gripper's +z axis.
# The outer slots start empty, to receive each front arm's tweezer.
RACK_Z = DECK_Z + 0.205
SLOTS = {"slot_1": ((0.035, 0.134, RACK_Z), rad(90)), "slot_2": ((-0.025, 0.042, RACK_Z), rad(90)),
         "slot_3": ((-0.025, -0.042, RACK_Z), rad(90)), "slot_4": ((0.035, -0.134, RACK_Z), rad(-90))}
LATCH_TWIST = rad(45)        # bayonet: push in, then twist with the roll joint
LATCH_TIME, UNLATCH_TIME = 1.0, 0.8   # estimates, s

# Bins hang behind the body, in base_link: (name, centre, inner size, mass)
BINS = (
    ("butt_tin", (-0.220, 0.0, 0.045), (0.060, 0.240, 0.150), 0.35),
    ("main_bin", (-0.345, 0.0, 0.045), (0.180, 0.240, 0.200), 0.45),
)

# Release points (x, y, z) of the jaw tips above each bin, per arm.
def drop(a: Arm, bin_name: str) -> tuple:
    (x, _, z), (_, _, h) = next((c, d) for n, c, d, _ in BINS if n == bin_name)
    return x, a.side * 0.070, z + h / 2 + 0.03


# Camera mast (x, y, camera height) in base_link. In front of the rack, so that the arms can turn back to it.
MAST = (0.165, 0.0, 0.50)

# Carry pose per arm, and the raised pose for turning between the ground, rack and bins.
CARRY = {a.name: {"turret": a.side * rad(120),
                  "upper": rad(-60 if a.swaps else -45), "fore": rad(150), "wrist": rad(-60), "roll": 0.0}
         for a in ARMS}
TRANSIT = {a.name: {"upper": rad(-85), "fore": rad(45 if a.swaps else 60),
                    "wrist": rad(110 if a.swaps else 95), "roll": 0.0} for a in ARMS}
# After using the bins, turn back to the CARRY turret angle before waiting, or front and rear arms block each other.

# Ground areas each arm serves with each gripper kind, in base_link: ((x0, x1), (y0, y1)).
# Right-hand arms mirror these in y. No two areas overlap, so all four arms can pick at once.
# The centre strip, |y| < 0.06, belongs to fl or fr, one at a time.
_LEFT = {("fl", "tweezer"): ((0.40, 0.60), (0.06, 0.40)), ("fl", "needle"): ((0.40, 0.60), (0.06, 0.40)),
         ("fl", "tines"): ((0.45, 0.60), (0.06, 0.40)), ("fl", "flat"): ((0.45, 0.60), (0.06, 0.40)),
         ("rl", "tweezer"): ((-0.30, -0.10), (0.32, 0.45)), ("rl", "needle"): ((-0.30, -0.10), (0.32, 0.45))}
AREAS = _LEFT | {(a[0] + "r", k): (x, (-y[1], -y[0])) for (a, k), (x, y) in _LEFT.items()}

# Extra ground ahead of the front tweezer area, tool down. Only near the centre, where the arm still reaches.
FAR = {("fl", "tweezer"): ((0.60, 0.67), (0.06, 0.22)), ("fr", "tweezer"): ((0.60, 0.67), (-0.22, -0.06))}
