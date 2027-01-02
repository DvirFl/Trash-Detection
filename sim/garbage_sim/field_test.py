"""python -m garbage_sim.field_test: the first field test. One arm with the tweezer on a cart, pushed by hand and stopped for each pick,
on an Israeli pavement of 3 x 8.3 m with 50 butts and 100 look-alikes.

Real here: every pick, with the tip camera in rendered pictures. Not rendered: the body camera. What it misses and mistakes is drawn from
the detector's measured rates, once per thing, because it sees the same thing again from the next stop.
"""
from __future__ import annotations

import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

os.environ.setdefault("ROVER_ARM", "field")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MUJOCO_GL", "egl")

ARM = "no cords, one elbow"
SIZE, BUTTS, DEBRIS = np.array([25 / 3, 3.0]), 50, 100      # m, and how many: 2 butts and 4 look-alikes per m2. The second is a guess
ZONE = np.array([[.36, -.02], [.49, .26]])                  # where the arm works when the cart stands: x forward, y to the left
WALK, PARK = .5, 6.0                                        # m/s, and s to place the cart, stop it and take a picture. Guesses
TILT, STEP = np.radians(.5), .003                           # rad and m, standard deviation of the cart's tilt and height from stop to stop. Guesses
# Share of each kind that the body camera takes for a butt. "street": vision's detector at confidence .25 on rendered frames of this pavement.
# "photos": real photos, 54% found and 44% of the alarms right, with the same mix of mistakes.
STREET = dict(butt_round=33 / 41, butt_crushed=22 / 33, butt_bent=16 / 46, twig_piece=29 / 78, eucalyptus_bark=3 / 89, olive_stone=3 / 94,
              sunflower_shell=1 / 201, nothing=3 / (24 * .56))        # nothing: false alarms per m2 of bare ground
CASES = ("perfect", "street", "photos")


def layout(run: int) -> list[tuple[str, np.ndarray]]:
    from . import litter, street
    rng = np.random.default_rng([3, run])
    kinds = [str(k) for k in rng.choice(litter.BUTTS, BUTTS, p=[.5, .3, .2])] + [str(k) for k in rng.choice(street.LOOKALIKES, DEBRIS, p=street.OFTEN)]
    return [(k, rng.uniform(0, SIZE)) for k in kinds]


def seen(things, case: str, run: int) -> list[tuple[str, np.ndarray]]:
    """What the body camera reports as butts."""
    rng = np.random.default_rng([4, run])
    butts, rest = [t for t in things if t[0].startswith("butt")], [t for t in things if not t[0].startswith("butt")]
    if case == "perfect":
        return butts
    area = float(np.prod(SIZE))
    if case == "street":
        bare = [("nothing", rng.uniform(0, SIZE)) for _ in range(rng.poisson(STREET["nothing"] * area))]
        return [t for t in butts + rest if rng.random() < STREET.get(t[0], 0)] + bare
    found = [t for t in butts if rng.random() < .54]
    weight = np.array([STREET.get(k, 0) for k, _ in rest])
    wrong = min(round(len(found) * .56 / .44), np.count_nonzero(weight))
    return found + [rest[i] for i in rng.choice(len(rest), wrong, replace=False, p=weight / weight.sum())]


def stops(targets) -> list[tuple[np.ndarray, list]]:
    """Greedy: at the nearest thing, stand so that the zone covers as many as possible. The cart always looks along +x."""
    left, at, out = list(targets), np.zeros(2), []
    while left:
        near = min(left, key=lambda t: np.hypot(*(t[1] - at)))[1]
        places = [near - z for z in np.stack(np.meshgrid(*[np.linspace(a, b, 5) for a, b in ZONE.T]), -1).reshape(-1, 2)]
        inside = lambda o: [t for t in left if np.all(t[1] - o >= ZONE[0] - 1e-9) and np.all(t[1] - o <= ZONE[1] + 1e-9)]  # noqa: E731
        best = max(places, key=lambda o: (len(inside(o)), -np.hypot(*(o + ZONE.mean(0) - near))))
        take = inside(best)
        out.append((best, take))
        left = [t for t in left if not any(t is u for u in take)]
        at = best + ZONE.mean(0)
    return out


def stop(job) -> list[dict]:
    """All picks at one stop, in physics."""
    import cv2

    from rover_control.eye import looking
    from rover_control.ground import Ground
    from rover_control.pick import FAST, Settings

    from . import budget, real_run
    from .origin import origin
    cv2.setNumThreads(1)
    run, case, number, place, take, slow = job
    rng, fx, ground, out = np.random.default_rng([5, run, number]), budget.CASES[ARM], Ground(), []       # a new Ground: the cart has moved
    step, tilt = rng.normal(0, STEP), rng.normal(0, TILT, 2)
    base = fx.plane * np.random.default_rng([6, run]).choice([-1, 1])
    for k, (kind, xy) in enumerate(take):
        at = xy - place
        real = kind.startswith("butt")
        r, sim = real_run.run(100_000 * (run + 1) + 100 * number + k, "street", fx, "tweezer", budget.MAST, looking(Settings() if slow else FAST), rendered=True,
                              who=run, ground=ground, decoy=None if real else kind, kind=kind if real else None, area=(at, at), debris=3,
                              height=base + step + float(tilt @ (at - ZONE.mean(0))), visits=2)
        out.append(dict(run=run, case=case, stop=number, kind=kind, binned=bool(real and sim.p.in_bin()), wrong=sim.wrong(), tries=r.tries, reasons=r.reasons,
                        stopped=r.stopped, time=round(sum(r.seconds.values()), 1), slow=slow) | origin(fx, "street"))
    return out


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--case", nargs="+", default=CASES, choices=CASES)
    p.add_argument("--run", nargs="+", type=int, default=[0], help="number of the layout. 0 and 1 are for trying things out")
    p.add_argument("--fast", action="store_true", help="only the joint limits count, instead of 0.25 m/s at the hand")
    p.add_argument("-o", type=Path)
    a = p.parse_args()
    with ProcessPoolExecutor(4, max_tasks_per_child=6) as pool:
        for run in a.run:
            things = layout(run)
            for case in a.case:
                plan = stops(seen(things, case, run))
                rows = [r for rs in pool.map(stop, [(run, case, i, o, t, not a.fast) for i, (o, t) in enumerate(plan)]) for r in rs]
                way = float(sum(np.hypot(*(b[0] - c[0])) for b, c in zip(plan[1:], plan)))
                drive = way / WALK + PARK * len(plan)
                sent = sum(r["kind"].startswith("butt") for r in rows)
                print(f"run {run} {case}: {sum(r['binned'] for r in rows)} of {BUTTS} butts in the tin, {BUTTS - sent} not seen, {sent - sum(r['binned'] for r in rows)} missed, "
                      f"{sum(len(r['wrong']) for r in rows)} wrong things in the tin of {len(rows) - sent} false alarms, {len(plan)} stops, "
                      f"{sum(r['time'] for r in rows) / 60:.1f} min of picking and {drive / 60:.1f} min of moving", flush=True)
                if a.o:
                    with a.o.open("a") as f:
                        for r in rows:
                            f.write(json.dumps(r | dict(stops=len(plan), way_m=round(way, 1), drive_s=round(drive, 1))) + "\n")


if __name__ == "__main__":
    main()
