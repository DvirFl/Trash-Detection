"""Fit and load check of the drawn arm: python3 -m cad.check"""
import numpy as np

from . import assembly as A, loads as L


def report() -> dict:
    clash, hits, peak = A.Clash(), set(), {}
    for _, q in L.field_paths():
        for o in (0.8, 16.0):
            hits |= clash.hits(q, o)
        for label, spring, rated in (("springs", L.SPRING, L.RATED), ("no springs", None, L.RATED), ("springs, small elbow servos", L.SPRING, L.SMALL)):
            for j, v in L.torques(q, spring=spring).items():
                peak[label, j] = max(peak.get((label, j), 0), abs(v) / rated[j])
    return {"overlaps": A.overlaps(), "hits": hits, "peak": peak,
            "moving_kg": sum(m for m, _ in L.link_masses().values())}


def limits() -> dict:
    """Free range of each joint, deg, with the arm stretched out and no stand."""
    clash, out = A.Clash(), {}
    clash.obj = {k: o for k, o in clash.obj.items() if k[1] not in ("stand", "board", "butt_tin")}
    start = dict(turret=0.0, upper=-0.9, fore=0.9, wrist=0.5, roll=0.0)
    for j, (lo, hi) in dict(upper=(-190, 40), fore=(0, 155), wrist=(-125, 125), roll=(-150, 150)).items():
        ok = [d for d in range(lo, hi + 1, 5) if not clash.hits(start | {j: np.radians(d)}, 16.0)]
        out[j] = (min(ok), max(ok), len(ok) == (max(ok) - min(ok)) // 5 + 1)
    return out


if __name__ == "__main__":
    r = report()
    print("overlapping parts:", r["overlaps"] or "none")
    print("collisions on the field test paths:", r["hits"] or "none")
    print(f"moving mass {r['moving_kg']:.2f} kg")
    for (s, j), v in r["peak"].items():
        print(f"{s:28s} {j:6s} {100 * v:4.0f} % of rated torque")
    print("free joint ranges (lo, hi, no gaps):", limits())
