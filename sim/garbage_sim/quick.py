"""Fast timing model of an area, without physics, to choose lanes, stops and grippers before running MuJoCo."""
from __future__ import annotations

import numpy as np

from .dispatch import SIGHT, SPEED, Dispatcher, Lanes, drive_time, last_lane

LEAD = .9                     # the rover starts and ends each lane this far outside the area
TURN = 10.0                   # s to turn round and shift to the next lane, without the drive out


def seen(here: np.ndarray, kinds: np.ndarray) -> np.ndarray:
    """Does the detector find these items (base_link)? Ranges measured by the vision thread, angle from DESIGN.md."""
    x, y = here[:, 0], np.abs(here[:, 1])
    far, wide = (np.where(kinds == "tweezer", *pair) for pair in ((.95, 1.5), (SIGHT["tweezer"], SIGHT["tines"])))
    return (x > .36) & (x < far) & (y < np.minimum(.47 + .42 * (x - .36), wide))


def ahead(here: np.ndarray, kinds: np.ndarray) -> np.ndarray:
    """Items known from a scan that may still come into view further along this lane."""
    return (here[:, 0] >= np.where(kinds == "tweezer", .95, 1.5)) & (np.abs(here[:, 1]) < np.vectorize(SIGHT.get)(kinds, 0.))


def safe_drive(d: Dispatcher, here: np.ndarray, kinds: np.ndarray, which: np.ndarray) -> float:
    """How far the rover may drive on before one of these items is out of reach for good."""
    last = d.view(here[which], kinds[which]).last
    return float(last[last >= 0].min()) if (last >= 0).any() else np.inf


def lane(d: Dispatcher, xy: np.ndarray, kinds: np.ndarray, length: float, open_: np.ndarray, known: np.ndarray,
         must: np.ndarray) -> dict:
    """Sweep one lane along x with litter at xy (lane frame). Clears open_ and sets known in place."""
    x, t = -LEAD, 0.0
    fresh = np.zeros(len(xy), bool)                       # seen from this lane: only those may be grabbed
    until = {a: 0.0 for a in d.names}                     # when each arm is free again
    bins, busy, still, stops = {}, {a: 0.0 for a in d.names}, 0.0, 0
    while True:
        here = xy - [x, 0]
        fresh |= seen(here, kinds)
        known |= fresh
        plan = known & (fresh | ahead(here, kinds))
        v = d.view(here, kinds)
        working = True
        while working:                                     # hand out work at this stop, in order of time
            go = d.go_on(v, open_ & plan, must)
            for a in sorted(d.names, key=until.get):
                i = d.choose(v, a, open_ & fresh, must) if go == 0 or until[a] <= t else None
                if i is None:
                    continue
                start = max(until[a], t)
                open_[i] = False
                still = max(still, start + d.cycle.ground)
                bin_ = (a[1], "front" if a[0] == "f" and d.arms[a] == "tweezer" else "rear")
                end = max(start + d.cycle.ground, bins.get(bin_, 0)) + d.cycle.bin
                bins[bin_] = end
                busy[a] += end - start
                until[a] = end
                break
            else:
                working = False
        t, s = max(t, still), d.best_drive(v, open_ & plan, must)
        stops += 1
        if s is None or s <= 0:                            # nothing known ahead: drive on until something is seen
            while x < length + LEAD and not (open_ & must & ~fresh & seen(xy - [x, 0], kinds)).any():
                x, t = x + .05, t + .05 / SPEED
            if x >= length + LEAD:
                break
            s = .05
        gone = 0.0                                         # the camera keeps looking, which can shorten the drive
        while gone < s - 1e-9:
            gone = min(gone + .08, s)
            here = xy - [x + gone, 0]
            new = seen(here, kinds) & ~fresh
            fresh |= seen(here, kinds)
            known |= fresh
            if (new & must & open_).any():
                s = min(s, gone + safe_drive(d, here, kinds, new & must & open_))
        x, t = x + s, t + drive_time(s)
    return dict(time=max([t, *until.values()]), busy=busy, stops=stops)


def area(d: Dispatcher, xy: np.ndarray, kinds: np.ndarray, size: tuple[float, float], lanes: Lanes,
         open_: np.ndarray | None = None, known: np.ndarray | None = None) -> dict:
    """Whole area, lane by lane."""
    rows = lanes.rows(size[1])
    final = last_lane(d.arms, rows, xy[:, 1], kinds)
    open_ = np.ones(len(xy), bool) if open_ is None else open_
    known = np.zeros(len(xy), bool) if known is None else known
    time, busy, stops, lost = TURN * (len(rows) - 1), {a: 0.0 for a in d.names}, 0, 0
    had = open_.sum()
    for k, (y0, h) in enumerate(rows):
        p = (xy - [0, y0]) if h == 0 else np.c_[size[0] - xy[:, 0], y0 - xy[:, 1]]
        r = lane(d, p, kinds, size[0], open_, known, final == k)
        lost += (gone := open_ & (np.abs(xy[:, 1] - y0) < .30)).sum()     # the wheels have moved or crushed it
        open_ &= ~gone
        time += r["time"]
        stops += r["stops"]
        for a in busy:
            busy[a] += r["busy"][a]
    return dict(time=time, busy=busy, stops=stops, done=int(had - open_.sum() - lost))


def litter(seed: int, density: float, small: float, size=(6.0, 4.8)) -> tuple[np.ndarray, np.ndarray]:
    r = np.random.default_rng([4242, seed, int(density * 10), int(small * 100)])
    n = round(density * size[0] * size[1])
    return np.c_[r.uniform(0, size[0], n), r.uniform(-size[1] / 2, size[1] / 2, n)], np.where(r.random(n) < small, "tweezer", "tines")


def crew(passes, patience: int, lanes: Lanes, layout, size=(6.0, 4.8), change: float = 14.0,
         scan: bool = False) -> dict:
    """Time and number of items for a crew that sweeps the area once per entry of passes. scan: drive all lanes once
    first, to plan the stops with everything known."""
    xy, kinds = layout
    open_ = np.ones(len(xy), bool)
    time, busy, stops, done = change * (len(passes) - 1), {a: 0.0 for a in passes[0]}, 0, 0
    known = np.zeros(len(xy), bool)
    if scan:
        known[:] = True
        time += lanes.n * ((size[0] + 2 * LEAD) / SPEED + TURN)
    for k, arms in enumerate(passes):
        mine = np.isin(kinds, list(arms.values()))
        o = open_ & mine
        r = area(Dispatcher(arms, patience), xy, np.where(mine, kinds, ""), size, lanes, o, known)
        # Litter for a later pass survives being driven over in this one. That is an assumption.
        time, stops, done = time + r["time"], stops + r["stops"], done + r["done"]
        for a in busy:
            busy[a] += r["busy"][a]
    return dict(time=time, busy=busy, stops=stops, n=len(xy), done=done)
