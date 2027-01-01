"""python scripts/study.py OUT.csv: run every case on the same parks. About 5 min on 4 cores for 8 parks."""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))
from rover_comms.sim.world import Setup, Trouble, run  # noqa: E402

CUT = ((1000.0, 2200.0, frozenset({1, 2})),)
B = dict(patchy=True)
CASES = {
    "1 rover": Setup(rovers=1, **B),
    "4, no radio, fixed shares": Setup(link="none", fixed=True, **B),
    "4, radio, clean link": Setup(**B),
    "4, 30 % lost": Setup(trouble=Trouble(.3), **B),
    "4, 60 % lost, 5 s late, 10 % repeated": Setup(trouble=Trouble(.6, 5, .1), **B),
    "4, 90 % lost": Setup(trouble=Trouble(.9), **B),
    "4, split in two pairs for 20 min": Setup(trouble=Trouble(cuts=CUT), **B),
    "4, 1 % airtime limit": Setup(profile="duty1", **B),
    "4, one network node restarts": Setup(reboot=(2, 1500), **B),
    "4, one rover disappears": Setup(dead=(2, 1500), **B),
    "4, one disappears, no radio, fixed shares": Setup(link="none", fixed=True, dead=(2, 1500), limit=12000, **B),
    "8, no radio, fixed shares": Setup(rovers=8, link="none", fixed=True, **B),
    "8, radio, clean link": Setup(rovers=8, **B),
    "8, 30 % lost": Setup(rovers=8, trouble=Trouble(.3), **B),
}
for name, sigma in (("RTK 0.03 m", .03), ("marker 0.5 m", .5), ("GPS 1.5 m", 1.5), ("GPS near buildings 4 m", 4.0)):
    for margin in (0, 1, 2):
        for block in (10.0, 20.0):
            for anchored in (False, True):
                CASES[f"{name}, margin {margin} sigma, block {block:.0f} m, {'anchored' if anchored else 'wandering'}"] = \
                    Setup(sigma=sigma, margin=margin, block=block, anchored=anchored, rovers=3, **B)


def job(a):
    return dict(case=a[0], seed=a[1], **asdict(run(CASES[a[0]], a[1])))


if __name__ == "__main__":
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 8
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(job, [(c, k) for c in CASES for k in range(n)]))
    with open(sys.argv[1], "w", newline="") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
    print(f"{'case':66} cover min (range)     collected swept clash s (longest) drop s wait min air max  chan  arrive agreed")
    for c in CASES:
        r = [x for x in rows if x["case"] == c]
        g = lambda k: np.array([float(x[k]) for x in r])  # noqa: E731
        t = g("covered") / 60
        print(f"{c:66} {np.mean(t):6.1f} ({t.min():.0f}-{t.max():.0f})".ljust(90), f"{g('collected').mean():6.1%} {g('swept').mean() / g('blocks').mean():5.2f}"
              f" {g('clash').mean():6.0f} ({g('clash_longest').max():4.0f}) {g('drop_clash').mean():6.0f} {g('wait').mean() / 60:5.1f}"
              f"  {g('airtime').max():6.2%} {g('channel').mean():5.1%} {g('arrived').mean():6.1%} {g('agreed').mean():.0%}")
