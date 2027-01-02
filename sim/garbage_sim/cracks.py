"""python -m garbage_sim.cracks: the printed arm picks butts out of pavement cracks with the tweezer, with the real arm's code.

The camera sees the butt and the crack perfectly here, apart from small errors. How well it knows the crack's depth is in real_run.CRACK.
"""
from __future__ import annotations

import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ.setdefault("ROVER_ARM", "field")                       # before the arm model is loaded
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

ARM = "no cords, one elbow"


def one(job) -> dict:
    from . import budget, real_run
    from .origin import origin
    depth, seed = job
    r, sim = real_run.run(seed, "crack", budget.CASES[ARM], "tweezer", budget.MAST, depth=depth)
    return dict(depth=depth, seed=seed, kind=sim.p.item.kind, width_mm=round(1000 * sim.info["crack_width"], 1), deep_mm=round(1000 * sim.info["crack_depth"], 1),
                binned=bool(sim.p.in_bin()), tries=r.tries, reasons=r.reasons, stopped=r.stopped,
                time=round(sum(r.seconds.values()), 1)) | origin(budget.CASES[ARM], "crack")


def main() -> None:
    from .real_run import CRACK
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--depth", nargs="+", default=list(CRACK), choices=list(CRACK))
    p.add_argument("-n", type=int, default=60)
    p.add_argument("--first", type=int, default=6000, help="first seed: 6000 and up for tuning")
    p.add_argument("-o", type=Path)
    a = p.parse_args()
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(one, [(d, k) for d in a.depth for k in range(a.first, a.first + a.n)]))
    for d in a.depth:
        for lo, hi in ((0, 15), (15, 20), (20, 99)):
            x = [r for r in rows if r["depth"] == d and lo <= r["width_mm"] < hi]
            print(f"{d:12} {lo:2}-{hi} mm: first try {sum(r['binned'] and r['tries'] == 1 for r in x)}, within 3 {sum(r['binned'] for r in x)} of {len(x)}")
    if a.o:
        a.o.write_text("".join(json.dumps(r) + "\n" for r in rows))


if __name__ == "__main__":
    main()
