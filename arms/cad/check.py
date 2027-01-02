"""Fit, collision and load check of the field arm on the cart, with both hands: python3 -m cad.check"""
from functools import lru_cache
from multiprocessing import Pool

import numpy as np

from . import assembly as A, field as F, hand as H, loads as L, needle as N, rake as R, tweezer as Z

CASES = (("empty can or butt", 0.020, L.SPRING, L.RATED), ("same, no springs", 0.020, None, L.RATED),
         ("0.25 kg", 0.250, L.SPRING, L.RATED), ("full 0.5 L bottle, STS3250, strong springs", 0.520, L.STRONG_SPRING, L.RATED_STRONG))


HANDS, ROLLS = ("needle", "rake", "tweezer"), (-np.pi / 2, -np.pi / 4, 0.0, np.pi / 4, np.pi / 2)    # half a turn: every heading of a butt


def _sweep(job) -> tuple:
    hand, roll = job
    clash, hits, load = A.Clash(hand), {}, {}
    for t, q in F.field_paths(roll=roll, hand=hand, step=0.1):
        for o in (0.8, F.OPEN[hand]):
            for h in clash.hits(q, o):
                hits.setdefault(h, (t, {k: round(np.degrees(v)) for k, v in q.items()}))
        if roll == 0:
            for label, item, spring, rated in CASES:
                for j, v in L.torques(q, item, spring, hand).items():
                    load.setdefault((label, j), []).append(abs(v) / rated[j])
    return hand, hits, load


@lru_cache
def reports() -> dict:
    """{hand: results}, swept in parallel."""
    out = {h: {"hits": {}, "peak": {}, "rms": {}} for h in HANDS}
    with Pool() as pool:
        for hand, hits, load in pool.imap_unordered(_sweep, [(h, r) for h in HANDS for r in ROLLS], chunksize=1):
            out[hand]["hits"] |= hits
            out[hand]["peak"] |= {k: max(v) for k, v in load.items()}
            out[hand]["rms"] |= {k: float(np.sqrt(np.mean(np.square(v)))) for k, v in load.items()}
        rest = pool.map(_static, HANDS, chunksize=1)
    for hand, r in zip(HANDS, rest):
        out[hand] |= r
    return out


def _static(hand) -> dict:
    return {"overlaps": A.overlaps(hand), "moving_kg": sum(m for m, _ in L.link_masses(hand).values()), "view": blocked(hand)}


def blocked(hand) -> set:
    """Parts between the camera and the tips, for closed, half open and open jaws."""
    target = {"needle": (N.CROSS + 30, 0, 0), "tweezer": (Z.BLADE[2], 0, 0), "rake": R.TIP}[hand]
    ray, bad = H.view(target), set()
    q = dict(turret=0, upper=0, fore=0, wrist=0, roll=0)
    for o in np.linspace(0.8, F.OPEN[hand], 3):
        tf = A.poses(q, o, hand=hand)
        for link in ("roll", "slide", "cross", "jaw_a", "jaw_b"):
            for name, p in A.links("cart", hand).get(link, {}).items():
                if name == "camera":
                    continue
                m = np.linalg.inv(tf[link]) @ tf["roll"]
                turn = np.degrees(np.arctan2(m[1, 0], m[0, 0]))
                x = (A.Pos(*m[:3, 3]) * A.Rot(0, 0, turn) * ray).intersect(p)
                if x and sum(s.volume for k in (x if isinstance(x, list) else [x]) for s in k.solids()) > 0.1:
                    bad.add(name)
    return bad


def limits() -> dict:
    """Free range of each joint, deg, for the arm stretched out, without cart or boxes."""
    clash, out = A.Clash(), {}
    for k in [k for k in clash.obj if k[1].startswith(("cart", "butt", "can_"))]:
        del clash.obj[k]
    start = dict(turret=0.0, upper=-0.9, fore=0.9, wrist=0.5, roll=0.0)
    for j, (lo, hi) in dict(upper=(-190, 40), fore=(0, 155), wrist=(-125, 125), roll=(-150, 150)).items():
        ok = [d for d in range(lo, hi + 1, 5) if not clash.hits(start | {j: np.radians(d)}, F.OPEN["needle"])]
        out[j] = (min(ok), max(ok), len(ok) == (max(ok) - min(ok)) // 5 + 1)
    return out


if __name__ == "__main__":
    for hand, r in reports().items():
        print(f"\n{hand}: overlapping parts:", r["overlaps"] or "none")
        print("collisions on the field paths:", r["hits"] or "none")
        print("camera view blocked by:", r["view"] or "nothing")
        print(f"moving mass {r['moving_kg']:.2f} kg")
        for (s, j), v in r["peak"].items():
            print(f"{s:44s} {j:6s} {100 * v:4.0f} % of rated torque at worst, {100 * r["rms"][s, j]:3.0f} % on average")
    print("free joint ranges (lo, hi, no gaps):", limits())
