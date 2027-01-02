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
    size: str                # key of SIZES
    mount: tuple             # on base_link
    h_shoulder: float        # shoulder pitch axis above deck
    upper: float
    fore: float
    side: int                # +1 left, -1 right
    balance: tuple           # shoulder spring: (post length, arm attachment, peak N*m, backward tilt of the post)
    elbow_balance: tuple     # elbow spring: (bracket ahead of the elbow, forearm attachment, peak N*m at 90 deg)
    swaps: bool              # can reach the tool rack
    links: tuple = field(default_factory=tuple)

    def tool(self, g: Gripper | None) -> float:
        """Wrist pitch axis to grasp point, or to the bare coupling face."""
        return ROLL_X + FACE_X + (g.reach if g else 0.0)


SIZES = {  # shoulder height, upper, fore, (elbow width, tube radius), servos, link masses, spring, roll range
    "long": (0.075, 0.32, 0.30, (0.05, 0.0125), (STS3250, STS3250.paired(), STS3250.paired(), STS3215),
             (0.25, 0.355, 0.13, 0.08), 4.0, 13, 1.0),
}


def arm(n: str, size: str, xy: tuple, swaps: bool) -> Arm:
    h, up, fo, (w, r), sv, kg, spring, tilt, elbow = SIZES[size]
    side = 1 if xy[1] > 0 else -1
    links = (
        Link(f"{n}_turret", "base_link", (0, 0, 0), kg[0], (
            Geom("cylinder", (0.032,), ends=(0, 0, 0.002, 0, 0, 0.03)),
            Geom("box", (0.045, 0.07, h - 0.01), (0, 0, 0.03 + (h - 0.03) / 2), color="servo")),
            axis=(0, 0, 1),
            range=tuple(sorted((-side * rad(35), side * rad(225)))), servo=sv[0]),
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
    return Arm(n, size, (*xy, DECK_Z), h, up, fo, side, (0.05, 0.10, spring, rad(tilt)), (0.05, 0.06, elbow), swaps, links)


ARMS = (
    arm("fl", "long", (0.130, 0.090), True),
    arm("fr", "long", (0.130, -0.090), True),
    arm("rl", "long", (-0.135, 0.090), True),
    arm("rr", "long", (-0.135, -0.090), True),
)
BY_NAME = {a.name: a for a in ARMS}

# Every gripper, and where it starts: an arm name or a rack slot. Each side carries a tweezer and tines for
# both of its arms. flat_1 and needle_1 are trial grippers: give them a place in a loadout to use them.
GRIPPERS = {k: MAKERS[k.split("_")[0]](k) for k in
            (*(f"tweezer_{a.name}" for a in ARMS), *(f"tines_{a.name}" for a in ARMS), "flat_1", "needle_1")}
START = {"tweezer_fl": "fl", "tweezer_fr": "fr", "tines_rl": "rl", "tines_rr": "rr",
         "tines_fl": "slot_2", "tines_fr": "slot_3", "tweezer_rl": "slot_5", "tweezer_rr": "slot_6"}

# Rack on the deck. Grippers hang tips down in open pockets and lift straight out.
# Slot: coupling face (x, y, z) in base_link, and the heading of the gripper's +z axis.
# Left: 1, 2, 5. Right: 4, 3, 6. One slot per side starts empty, so that an arm can put its gripper down first.
RACK_Z = DECK_Z + 0.205
_RACK = {1: ((0.045, 0.134), 90), 5: ((-0.055, 0.134), 90)}
SLOTS = {f"slot_{k}": ((x, y, RACK_Z), rad(h)) for k, ((x, y), h) in _RACK.items()} | \
        {f"slot_{k}": ((x, -y, RACK_Z), rad(-h)) for k, ((x, y), h) in zip((4, 6), _RACK.values())} | \
        {"slot_2": ((-0.025, 0.042, RACK_Z), rad(180)), "slot_3": ((-0.025, -0.042, RACK_Z), rad(80))}
LATCH_TWIST = rad(45)        # bayonet: push in, then twist with the roll joint
LATCH_TIME, UNLATCH_TIME = 1.0, 0.8   # estimates, s

# Bins, in base_link: (name, centre, inner size, mass). The front tin hangs between the front wheels, so that
# front arms with a tweezer need not turn round and stay clear of the rear arms. The others hang behind the body.
BINS = (
    ("front_tin", (0.228, 0.0, -0.010), (0.090, 0.082, 0.120), 0.20),
    ("butt_tin", (-0.220, 0.0, 0.045), (0.060, 0.130, 0.150), 0.30),
    ("main_bin", (-0.470, 0.0, 0.0575), (0.340, 0.560, 0.315), 1.60),
)
# Lower half of the main bin, between the rear wheels: (centre, size, mass). One bag lines both halves.
# Side profile of the main bin: its front wall is upright up to MAIN_STEP, then slopes forward over the rear wheels, which
# sweep up to there at full steering and suspension travel (checked with 10 mm clearance). The box in BINS bounds it.
MAIN_STEP = (-0.495, 0.095)                       # (x, z) where the slope starts


def bin_for(a: Arm, g: Gripper) -> str:
    if g.kind not in ("tweezer", "needle"):
        return "main_bin"
    return "front_tin" if a.name[0] == "f" else "butt_tin"


def drop(a: Arm, bin_name: str) -> tuple:
    """Release point (x, y, z) of the jaw tips above a bin."""
    (x, _, z), (_, _, h) = next((c, d) for n, c, d, _ in BINS if n == bin_name)
    if bin_name == "main_bin":
        return -0.345, a.side * 0.070, 0.245          # near the front edge, which the front arms can reach
    return x, a.side * (0.032 if bin_name == "front_tin" else 0.035), z + h / 2 + (0.06 if bin_name == "front_tin" else 0.03)


# Camera mast (x, y, camera height) in base_link. In front of the rack, so that the arms can turn back to it.
MAST = (0.165, 0.0, 0.50)

# Carry pose per arm, and the raised pose for turning between the ground, rack and bins. The folded carry pose is
# nearly balanced by the springs, so it takes little holding current, and front arms can carry bottles past rear ones.
_PARK = {"f": (100, -80, 155, 30), "r": (50, -80, 155, 0)}
CARRY = {a.name: dict(zip(JOINTS, (a.side * rad(t), rad(u), rad(f), rad(w), 0.0)))
         for a in ARMS for t, u, f, w in [_PARK[a.name[0]]]}
TRANSIT = {a.name: {"upper": rad(-85), "fore": rad(45),
                    "wrist": rad(110), "roll": 0.0} for a in ARMS}
# Pose in which the other arm on the same side waits during a gripper change (v1.1 gave only the turret angle).
ASIDE = {a.name: (CARRY[a.name] | {"turret": 0.0}) if a.name[0] == "f" else
         (TRANSIT[a.name] | {"turret": a.side * rad(190)}) for a in ARMS}
# After using the bins, turn back to the CARRY turret angle before waiting, or front and rear arms block each other.

# Default ground area per arm and gripper kind, in base_link: ((x0, x1), (y0, y1)). Right-hand arms mirror these in y.
# No two areas overlap, so all four arms can pick at once: front arms work the inner lanes, rear arms the outer
# ones, 1.2 m wide in all. The true reach is larger; use ik and analysis for it. The centre strip, |y| < 0.06,
# belongs to fl or fr, one at a time.
_KIND = {"tweezer": ((0.40, 0.60), (0.06, 0.40)), "needle": ((0.40, 0.60), (0.06, 0.40)),
         "tines": ((0.45, 0.60), (0.06, 0.40)), "flat": ((0.45, 0.60), (0.06, 0.40))}
_LEFT = {("fl", k): v for k, v in _KIND.items()} | {("rl", k): ((-0.30, 0.00), (0.40, 0.60)) for k in _KIND}
AREAS = _LEFT | {(a[0] + "r", k): (x, (-y[1], -y[0])) for (a, k), (x, y) in _LEFT.items()}

# Extra ground ahead of the front tweezer area, tool down. Only near the centre, where the arm still reaches.
FAR = {("fl", "tweezer"): ((0.60, 0.67), (0.06, 0.22)), ("fr", "tweezer"): ((0.60, 0.67), (-0.22, -0.06))}

# Room kept free for soft, dirty waste such as dog poop. Not modelled yet. A scoop or bagging gripper fits the same
# coupling, docks on the lid of its own sealed bin, away from the clean rack, and is used by the rear arms only.
WASTE_BIN = ((-0.700, 0.0, 0.045), (0.090, 0.240, 0.150), 0.40)      # centre, inner size, empty mass
WASTE_GRIPPER = {"reach": 0.20, "mass": 0.25, "payload": 0.15}       # upper limits for its design
