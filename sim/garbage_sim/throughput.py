"""Collection rate of each crew on the same random areas of litter."""
from __future__ import annotations

import csv
import os
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

from . import field
from .collect import SETUPS, Crew
from .rover import arms_version

SIZE = {1.: (6., 3.6), 5.: (4., 3.6), 15.: (2., 3.6)}     # m, area driven per density [items/m2]
BIN_L, PACKING, EMPTYING = 30., .55, 180.                 # container [l], filled share, s per trip to empty it
COLUMNS = ("mix", "density", "setup", "seed", "items", "binned", "time", "litres", "driving", "turning", "stops", "swapping",
           "waiting", "at_bin", "busy", "collected", "looks_found", "looks", "stuck", "touches", "bumps", "left", "arms", "planner")
PLANNER = "dispatch-1"


def make_crew(f: field.Field, setup, **kw) -> Crew:
    if setup.roam:
        from .roam import Roamer                          # needs the vision package
        return Roamer(f, setup, **kw)
    return Crew(f, setup, **kw)


def run_one(mix: str, density: float, setup: str, seed: int) -> dict:
    s = SETUPS[setup]
    f = field.make(seed, mix, density, SIZE[density], loadout=s.loadout, swappable=len(s.loadout) > len(s.arms), arms=s.arms)
    r = make_crew(f, s).run()
    each = lambda d, n: " ".join(f"{k}:{v:.{n}f}" for k, v in d.items())  # noqa: E731
    return dict(mix=mix, density=density, setup=setup, seed=seed, items=r.items, binned=r.binned, time=round(r.time, 1),
                litres=round(r.litres, 2), driving=round(r.driving, 1), turning=round(r.turning, 1), stops=r.stops,
                swapping=round(r.swapping, 1), waiting=each(r.waiting, 1), at_bin=round(r.at_bin, 1), busy=each(r.busy, 2),
                collected=each(r.collected, 0), looks_found=r.looks[0], looks=r.looks[1], stuck=r.stuck, touches=r.touches,
                bumps=r.bumps, left="; ".join(sorted(r.left.values())), arms=arms_version(), planner=PLANNER)


def run(mixes, densities, setups, seeds, out: Path, workers: int | None = None) -> list[dict]:
    """Append each finished run to out, and skip runs already there for this arm model and planner."""
    rows = list(csv.DictReader(out.open())) if out.exists() else []
    rows = [r for r in rows if (r["arms"], r["planner"]) == (arms_version(), PLANNER)]
    done = {(r["mix"], float(r["density"]), r["setup"], int(r["seed"])) for r in rows}
    todo = [t for t in ((m, d, s, k) for k in seeds for m in mixes for d in densities for s in setups) if t not in done]
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    with out.open("w", newline="") as f, ProcessPoolExecutor(workers or os.cpu_count()) as pool:
        w = csv.DictWriter(f, COLUMNS)
        w.writeheader()
        w.writerows(rows)
        for job in as_completed([pool.submit(run_one, *t) for t in todo]):
            rows.append(job.result())
            w.writerow(rows[-1])
            f.flush()
    return rows


def rates(x: np.ndarray, bin_l: float = BIN_L) -> tuple[np.ndarray, np.ndarray]:
    """Items per minute, without and with trips to empty the container. x: (..., runs, [binned, time, litres])."""
    n, t, v = np.moveaxis(x.sum(-2), -1, 0)
    return 60 * n / t, 60 * n / (t + EMPTYING * v / (PACKING * bin_l))


def summary(rows: list[dict], reference: str = "two_passes", bin_l: float = BIN_L, seed: int = 0) -> list[dict]:
    """Per mix, density and setup: totals, and net speed relative to the reference with a 95 % bootstrap interval over areas."""
    rng, out = np.random.default_rng(seed), []
    case = lambda r: (r["mix"], float(r["density"]))  # noqa: E731
    get = lambda c, s: {int(r["seed"]): [float(r[k]) for k in ("binned", "time", "litres", "items", "touches")]  # noqa: E731
                        for r in rows if case(r) == c and r["setup"] == s}
    for c in sorted({case(r) for r in rows}):
        ref = get(c, reference)
        for s in SETUPS:
            got = get(c, s)
            seeds = sorted(set(got) & set(ref))
            if not seeds:
                continue
            a, b = (np.array([x[k] for k in seeds]) for x in (got, ref))
            pick = rng.integers(len(seeds), size=(4000, len(seeds)))
            ratio = rates(a[pick][..., :3], bin_l)[1] / rates(b[pick][..., :3], bin_l)[1]
            gross, net = rates(a[:, :3], bin_l)
            out.append(dict(mix=c[0], density=c[1], setup=s, areas=len(seeds), gross=gross, net=net,
                            speedup=net / rates(b[:, :3], bin_l)[1], lo=np.percentile(ratio, 2.5), hi=np.percentile(ratio, 97.5),
                            binned=a[:, 0].sum() / a[:, 3].sum(), touches=int(a[:, 4].sum())))
    return out
