"""Stop-and-go collection rate for one, two or four arms. Timing model, not physics: no missed grasps, no swaps."""
from dataclasses import dataclass

import numpy as np

STEP = 0.20          # m per stop: the length of the front pick areas
LOOK, DRIVE = 2.0, 1.7      # s per stop: settle and look; 0.2 m at 0.3 m/s with soft starts
PICK, DROP = {"f": 4.0, "r": 3.6}, {"f": 4.0, "r": 3.6}     # s, from scripts/run_trials.py (8.0 and 7.2 s)
CENTRE, EDGE, REAR = 0.06, 0.40, (0.32, 0.45)


@dataclass(frozen=True)
class Rate:
    per_minute: float
    speed: float     # m/s
    width: float     # m swept
    share: float     # of butts in the 0.9 m strip that are collected


def _side(front: int, rear: int) -> float:
    """Time for one side. The two arms may not turn or drop at once, so the DROP phases queue."""
    t, free, left = {"f": 0.0, "r": 0.0}, 0.0, {"f": front, "r": rear}
    while any(left.values()):
        k = min((k for k in left if left[k]), key=lambda k: t[k] + PICK[k])
        start = max(t[k] + PICK[k], free)
        t[k] = free = start + DROP[k]
        left[k] -= 1
    return max(t.values())


def rate(arms: int, density: float, stops=4000, seed=0) -> Rate:
    """density: butts per m2. Random positions; each rear arm takes what its strip holds, if that is quicker."""
    rng = np.random.default_rng(seed)
    total = picked = time = 0.0
    for _ in range(stops):
        y = rng.uniform(-0.45, 0.45, rng.poisson(density * STEP * 0.9))
        total += len(y)
        mid = int((abs(y) < CENTRE).sum())
        out = [(s * y >= CENTRE) & (s * y <= EDGE) for s in (1, -1)]
        if arms == 1:
            n = mid + int(out[0].sum())
            busy = n * (PICK["f"] + DROP["f"])
        else:
            give = [0, 0]
            for _ in range(mid):        # only one arm at a time works the centre strip: give it to the idler side
                give[int(out[0].sum() + give[0] > out[1].sum() + give[1])] += 1
            busy, n = 0.0, 0
            for s, o, g in zip((1, -1), out, give):
                f = int(o.sum()) + g
                both = int((o & (s * y >= REAR[0])).sum())
                only = int((s * y > EDGE).sum())
                if arms == 4:
                    busy = max(busy, min(_side(f - k, only + k) for k in range(both + 1)))
                    n += f + only
                else:
                    busy = max(busy, _side(f, 0))
                    n += f
        picked += n
        time += LOOK + DRIVE + busy
    width = {1: CENTRE + EDGE, 2: 2 * EDGE, 4: 2 * REAR[1]}[arms]
    return Rate(60 * picked / time, stops * STEP / time, width, picked / total)
