"""Writes the print files: python3 -m cad.build [folder]. STL files are turned the way they should be printed."""
import sys
from pathlib import Path

from build123d import export_step, export_stl

from . import joints as J, stand, turret as T, tweezer as Z, wrist as W
from .assembly import MAST_TOP, TUBE_F, TUBE_U
from .common import Pos, Rot
from .loads import ASA, FILL

UP = Rot(0, 0, 0)
BASE = T.SHOULDER - T.TOP
# name: (part, how many, print orientation, supports)
PARTS = {
    "turret_plate": (T.plate, 1, UP, "servo pocket"),
    "turret_ring": (T.ring, 1, Rot(180, 0, 0), "no"),
    "bearing_spacer": (T.spacer, 1, UP, "no"),
    "turret_rotor": (T.rotor, 1, Rot(180, 0, 0), "no"),
    "turret_clamp": (T.clamp, 1, Rot(180, 0, 0), "no"),
    "shoulder_housing": (lambda: J.pair_housing(base=BASE), 1, Rot(90, 0, 0), "lower pocket, foot"),
    "elbow_housing": (lambda: J.pair_housing(tube=TUBE_U), 1, Rot(90, 0, 0), "lower pocket, clamp"),
    "servo_plate": (J.retainer, 4, Rot(0, 0, 0), "no"),
    "cheek": (J.cheek, 4, Rot(-90, 0, 0), "no"),
    "cross_block_25": (lambda: J.cross_block(TUBE_U), 1, Rot(0, -90, 0), "no"),
    "cross_block_20": (lambda: J.cross_block(TUBE_F), 1, Rot(0, -90, 0), "no"),
    "spring_mast": (lambda: J.spring_mast(BASE, MAST_TOP), 2, Rot(90, 0, 0), "no"),
    "wrist_housing": (lambda: W.servo_in_forearm(TUBE_F), 1, Rot(90, 0, 0), "yes"),
    "wrist_plate": (W.retainer, 1, Rot(90, 0, 0), "no"),
    "wrist_puck": (W.puck, 1, Rot(90, 0, 0), "no"),
    "wrist_yoke": (W.yoke, 1, Rot(0, 90, 0), "yes"),
    "roll_plate": (W.roll_retainer, 1, Rot(0, -90, 0), "no"),
    "tweezer_base": (Z.base, 1, Rot(0, -90, 0), "no"),
    "tweezer_carriage": (Z.carriage, 1, UP, "yes"),
    "jaw_left": (Z.jaw, 1, Rot(180, 0, 0), "yes"),
    "jaw_right": (Z.jaw_right, 1, Rot(180, 0, 0), "yes"),
    "blade_cover": (Z.cover, 2, Rot(-90, 0, 0), "no"),
    "pinion": (Z.pinion, 1, Rot(180, 0, 0), "no"),
    "butt_tin": (stand.tin, 1, UP, "no"),
}


def main(out="cad_files"):
    out = Path(out)
    for d in ("stl", "step"):
        (out / d).mkdir(parents=True, exist_ok=True)
    total = 0.0
    print("| Part | Count | Size as printed, mm | Plastic, g each | Supports |\n|---|---|---|---|---|")
    for name, (make, n, turn, sup) in PARTS.items():
        p = make()
        assert p.is_valid and len(p.solids()) == 1, name
        export_step(p, str(out / "step" / f"{name}.step"))
        q = turn * p
        b = q.bounding_box()
        q = Pos(-b.center().X, -b.center().Y, -b.min.Z) * q
        export_stl(q, str(out / "stl" / f"{name}_x{n}.stl"), tolerance=0.03, angular_tolerance=0.2)
        g = p.volume * ASA * FILL * 1000
        total += n * g
        print(f"| {name} | {n} | {b.size.X:.0f} x {b.size.Y:.0f} x {b.size.Z:.0f} | {g:.0f} | {sup} |")
    print(f"\nTotal plastic about {total / 1000:.2f} kg, without supports.")


if __name__ == "__main__":
    main(*sys.argv[1:])
