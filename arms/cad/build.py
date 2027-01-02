"""Writes the print files: python3 -m cad.build [folder]. STL files are turned the way they should be printed."""
import sys
from pathlib import Path

from build123d import export_step, export_stl

from . import field as F, hand as H, joints as J, needle as N, rake as R, turret as T, tweezer as Z, wrist as W
from .assembly import MAST_TOP, TUBE_F, TUBE_U
from .common import Pos, Rot
from .loads import ASA, FILL

UP = Rot(0, 0, 0)
BASE = T.SHOULDER - T.TOP
# name: (part, how many, print orientation, supports)
ARM = {
    "turret_plate": (T.plate, 1, UP, "servo pocket"),
    "turret_ring": (T.ring, 1, Rot(180, 0, 0), "no"),
    "bearing_spacer": (T.spacer, 1, UP, "no"),
    "turret_rotor": (T.rotor, 1, Rot(180, 0, 0), "no"),
    "turret_clamp": (T.clamp, 1, Rot(180, 0, 0), "no"),
    "shoulder_housing": (lambda: J.pair_housing(base=BASE), 1, Rot(90, 0, 0), "lower pocket, foot"),
    "elbow_housing": (lambda: J.pair_housing(tube=TUBE_U), 1, Rot(90, 0, 0), "lower pocket, clamp"),
    "elbow_blank": (J.blank, 1, UP, "bearing seat"),
    "elbow_blank_rotor": (J.blank_rotor, 1, Rot(180, 0, 0), "no"),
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
    "butt_tin": (F.tin, 1, UP, "no"),
}
NEEDLE = {
    "hand_base": (Z.base, 1, Rot(0, -90, 0), "camera frame"),
    "camera_frame": (H.camera_frame, 1, Rot(0, -90, 0), "no"),
    "hand_carriage": (Z.carriage, 1, UP, "yes"),
    "pinion": (Z.pinion, 1, Rot(180, 0, 0), "no"),
    "magnet_ring": (Z.magnet_ring, 1, Rot(0, 90, 0), "no"),
    "needle_nose": (N.nose, 1, Rot(180, 0, 0), "yes"),
    "needle_cover": (N.cover, 1, Rot(180, 0, 0), "no"),
    "needle_crosshead": (N.crosshead, 1, Rot(180, 0, 0), "rack"),
    "needle_holder_l": (lambda: N.holder(1), 1, UP, "no"),
    "needle_holder_r": (lambda: N.holder(-1), 1, UP, "no"),
}
RAKE = {
    "rake_frame": (R.frame, 1, Rot(0, -90, 0), "yes"),
    "rake_left": (R.jaw_left, 1, Rot(0, 0, 0), "yes"),
    "rake_right": (R.jaw_right, 1, Rot(0, 0, 0), "yes"),
    "rake_puck": (R.puck, 1, UP, "no"),
}
TWEEZER = {                                                 # replaces the needle nose, cover, crosshead and holders
    "jaw_left": (Z.jaw, 1, Rot(180, 0, 0), "yes"),
    "jaw_right": (Z.jaw_right, 1, Rot(180, 0, 0), "yes"),
    "blade_cover": (Z.cover, 2, Rot(-90, 0, 0), "no"),
}
GROUPS = {"arm": ARM, "needle hand": NEEDLE, "rake hand": RAKE, "tweezer front parts": TWEEZER}
PARTS = ARM | NEEDLE | RAKE | TWEEZER


def main(out="cad_files"):
    out = Path(out)
    for group, parts in GROUPS.items():
        folder = group.split(",")[0].replace(" ", "_")
        for d in ("stl", "step"):
            (out / d / folder).mkdir(parents=True, exist_ok=True)
        total = 0.0
        print(f"\n**{group.capitalize()}**\n\n| Part | Count | Size as printed, mm | Plastic, g each | Supports |\n|---|---|---|---|---|")
        for name, (make, n, turn, sup) in parts.items():
            p = make()
            assert p.is_valid and len(p.solids()) == 1, name
            export_step(p, str(out / "step" / folder / f"{name}.step"))
            q = turn * p
            b = q.bounding_box()
            q = Pos(-b.center().X, -b.center().Y, -b.min.Z) * q
            export_stl(q, str(out / "stl" / folder / f"{name}_x{n}.stl"), tolerance=0.03, angular_tolerance=0.2)
            g = p.volume * ASA * FILL * 1000
            total += n * g
            print(f"| {name} | {n} | {b.size.X:.0f} x {b.size.Y:.0f} x {b.size.Z:.0f} | {g:.1f} | {sup} |")
        print(f"\nTogether about {total:.0f} g, without supports.")


if __name__ == "__main__":
    main(*sys.argv[1:])
