"""python scripts/scaling.py OUT.csv [PARKS]: block size for 8 rovers, and when the drop point is the limit."""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))
from rover_comms.sim.world import Setup, run  # noqa: E402

CASES = {}
for block in (10.0, 7.5, 5.0, 4.0):
    for margin in (0, 1):
        for radio in (True, False):
            CASES[f"8 rovers, block {block} m, margin {margin} sigma, {'radio' if radio else 'fixed shares'}"] = Setup(
                rovers=8, patchy=True, anchored=True, block=block, margin=margin, link="radio" if radio else "none", fixed=not radio)
for density, size in ((.3, (60.0, 40.0)), (5.0, (30.0, 20.0))):
    for per_min, load in ((8, 95), (12, 95), (12, 70)):
        for drops in (1, 2):
            for n in (1, 2, 3, 4, 6, 8):
                CASES[f"{density} items/m2, {per_min}/min, {load} items, {drops} drop, {n} rovers"] = Setup(
                    rovers=n, size=size, density=density, block=5.0, anchored=True, pick=60 / per_min, bin=load, drops=drops)


def job(a):
    s, r = CASES[a[0]], run(CASES[a[0]], a[1])
    items = s.density * s.size[0] * s.size[1] * r.collected
    return dict(case=a[0], seed=a[1], per_minute=items / r.covered * 60, waiting=r.wait / (s.rovers * r.covered), **asdict(r))


if __name__ == "__main__":
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(job, [(c, k) for c in CASES for k in range(n)]))
    with open(sys.argv[1], "w", newline="") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
    for c in CASES:
        r = [x for x in rows if x["case"] == c]
        g = lambda k: np.mean([float(x[k]) for x in r])  # noqa: E731
        t = [x["covered"] / 60 for x in r]
        print(f"{c:62} {g('covered') / 60:6.1f} min ({min(t):.0f}-{max(t):.0f}) collected {g('collected'):6.1%} items/min {g('per_minute'):5.1f}"
              f" waiting {g('waiting'):5.1%} drop clash {g('drop_clash'):4.0f} s block clash {g('clash'):3.0f} s air {g('airtime'):.2%}")
