"""Puts the parts together, and checks fit: parts inside a link must not overlap, and links must not hit each other."""
from functools import lru_cache
from itertools import combinations

import numpy as np

from . import joints as J, stand, turret as T, tweezer as Z, wrist as W
from .common import *

UPPER, FORE, WRIST_TO_TOOL = 320.0, 300.0, 75.0
MAST_TOP = 70.0                          # upper of the three spring holes
TUBE_U, TUBE_F, WALL = 25.0, 20.0, 1.5
# Cut lengths: from 3 mm inside the cross block to the far end of the other clamp.
TUBE_U_X = (J.BLOCK[0] + 3.2, UPPER - J.HX + 5)
TUBE_F_X = (J.BLOCK[0] + 3.2, FORE + SX0 - GAP - 3.2)
FLIP = Rot(180, 0, 0)


def tube(d, x) -> Part:
    return rod(d, (x[0], 0, 0), x[1] - x[0], "x") - rod(d - 2 * WALL, (x[0] - 1, 0, 0), x[1] - x[0] + 2, "x")


@lru_cache
def links(with_stand=True) -> dict:
    """{link: {part: solid in link frame}}"""
    sh, el = J.pair_servos(), [Pos(UPPER, 0, 0) * FLIP * s for s in J.pair_servos()]
    ret = J.retainer()
    ck = J.cheek()
    mast = J.spring_mast(T.SHOULDER - T.TOP, MAST_TOP)
    up = Pos(0, 0, T.SHOULDER)
    out = {
        "deck": {"turret_plate": T.plate(), "turret_ring": T.ring(), "bearing_spacer": T.spacer(), "servo_turret": T.SERVO * servo()}
                | ({"board": stand.assembly() - stand.assembly(False), "stand": stand.assembly(False), "butt_tin": stand.tin()} if with_stand else {}),
        "turret": {"turret_rotor": T.rotor(), "turret_clamp": T.clamp(),
                   "shoulder_housing": up * J.pair_housing(base=T.SHOULDER - T.TOP),
                   "spring_mast_l": up * mast, "spring_mast_r": up * Rot(0, 0, 180) * mast}
                  | {f"servo_shoulder_{i}": up * s for i, s in enumerate(sh)}
                  | {f"servo_plate_{i}": up * p * ret for i, p in enumerate(J.PAIR)},
        "upper": {"cheek_0": ck, "cheek_1": FLIP * ck, "cross_block_25": J.cross_block(TUBE_U), "tube_25": tube(TUBE_U, TUBE_U_X),
                  "elbow_housing": Pos(UPPER, 0, 0) * FLIP * J.pair_housing(tube=TUBE_U)}
                 | {f"servo_elbow_{i}": s for i, s in enumerate(el)}
                 | {f"servo_plate_{i+2}": Pos(UPPER, 0, 0) * FLIP * p * ret for i, p in enumerate(J.PAIR)},
        "fore": {"cheek_2": ck, "cheek_3": FLIP * ck, "cross_block_20": J.cross_block(TUBE_F), "tube_20": tube(TUBE_F, TUBE_F_X),
                 "wrist_housing": Pos(FORE, 0, 0) * W.servo_in_forearm(TUBE_F), "wrist_plate": Pos(FORE, 0, 0) * W.retainer(),
                 "servo_wrist": Pos(FORE, 0, 0) * W.SERVO * servo()},
        "wrist": {"wrist_yoke": W.yoke(), "wrist_puck": W.puck(), "roll_plate": W.roll_retainer(), "servo_roll": W.ROLL * servo()},
        "roll": {"tweezer_base": Z.base(), "slide_screws": Z.slide_screws()},
        "slide": {"tweezer_carriage": Z.carriage(), "guide_rods": Z.guide_rods(), "servo_tweezer": Z.SERVO * servo()},
        "jaw_a": {"jaw_left": Z.jaw(), "blade_cover_l": Z.cover(), "blade_l": Z.blade()},
        "jaw_b": {"jaw_right": Z.jaw_right(), "blade_cover_r": Z.cover(False), "blade_r": Z.blade(False)},
        "pinion": {"pinion": Z.pinion()},
    }
    return out




def overlaps(min_mm3=0.5):
    """Parts of one link that occupy the same space (servo and steel included)."""
    bad = []
    for name, parts in links().items():
        for (a, p), (b, q) in combinations(parts.items(), 2):
            x = p.intersect(q)
            solids = [s for k in (x if isinstance(x, list) else [x] if x else []) for s in k.solids()]
            v = sum(s.volume for s in solids)
            if v > min_mm3:
                c = max(solids, key=lambda s: s.volume).bounding_box().center()
                bad.append((name, a, b, round(v, 1), tuple(round(k) for k in (c.X, c.Y, c.Z))))
    return bad


def _ry(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot(axis, t):
    if axis == "y":
        return _ry(t)
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) if axis == "z" else np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def poses(q: dict, opening=Z.TRAVEL[0], squash=0.0) -> dict:
    """Transform of each link in the turret frame, mm. q: turret, upper, fore, wrist, roll in rad."""
    def mul(a, r, p):
        m = np.eye(4); m[:3, :3] = r; m[:3, 3] = p
        return a @ m
    out = {"deck": np.eye(4)}
    out["turret"] = mul(np.eye(4), _rot("z", q["turret"]), (0, 0, 0))
    out["upper"] = mul(out["turret"], _ry(q["upper"]), (0, 0, T.SHOULDER))
    out["fore"] = mul(out["upper"], _ry(q["fore"]), (UPPER, 0, 0))
    out["wrist"] = mul(out["fore"], _ry(q["wrist"]), (FORE, 0, 0))
    out["roll"] = mul(out["wrist"], _rot("x", q["roll"]), (WRIST_TO_TOOL, 0, 0))
    out["slide"] = mul(out["roll"], np.eye(3), (-squash, 0, 0))
    d = opening - Z.TRAVEL[0]
    out["jaw_a"] = mul(out["slide"], np.eye(3), (0, d, 0))
    out["jaw_b"] = mul(out["slide"], np.eye(3), (0, -d, 0))
    turn = np.eye(4); turn[:3, 3] = (Z.XP, 0, 0)
    back = np.eye(4); back[:3, 3] = (-Z.XP, 0, 0)
    r = np.eye(4); r[:3, :3] = _rot("z", d / Z.RP)
    out["pinion"] = out["slide"] @ turn @ r @ back
    return out


class Clash:
    """Exact mesh collision between links."""
    # Bolted together, sliding on each other, or gears: these meshes are coarser than the 0.06 mm tooth play, so
    # tests/test_cad.py checks the teeth with exact solids instead.
    TOUCHING = {("slide", "pinion"), ("roll", "slide"), ("jaw_a", "pinion"), ("jaw_b", "pinion")}
    BOLTED = {("board", "blade_l"), ("board", "blade_r"),            # the tips may touch the ground: the slide gives way
              ("servo_turret", "turret_rotor"), ("servo_wrist", "wrist_yoke"), ("servo_wrist", "wrist_puck"), ("servo_roll", "tweezer_base"),
              *((f"servo_{j}_{i}", f"cheek_{c}") for j, a in (("shoulder", 0), ("elbow", 2)) for i in (0, 1) for c in (a, a + 1))}

    def __init__(self, tol=0.05):
        import fcl
        self.fcl, self.obj = fcl, {}
        for link, parts in links().items():
            for name, p in parts.items():
                v, f = p.tessellate(tol)
                v, f = np.array([tuple(x) for x in v]), np.array(f)
                m = fcl.BVHModel(); m.beginModel(len(v), len(f)); m.addSubModel(v, f); m.endModel()
                self.obj[link, name] = fcl.CollisionObject(m)

    def hits(self, q, opening=Z.TRAVEL[0], squash=0.0, skip=()) -> set:
        f, tf = self.fcl, poses(q, opening, squash)
        for (link, _), o in self.obj.items():
            o.setTransform(f.Transform(tf[link][:3, :3], tf[link][:3, 3]))
        bad = set()
        for (a, oa), (b, ob) in combinations(self.obj.items(), 2):
            if a[0] == b[0] or (a[0], b[0]) in self.TOUCHING or (a[1], b[1]) in self.BOLTED or (a[1], b[1]) in skip:
                continue
            if f.collide(oa, ob, f.CollisionRequest(), f.CollisionResult()):
                bad.add((a[1], b[1]))
        return bad
