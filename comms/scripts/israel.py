"""python scripts/israel.py: does the protocol work inside the Israeli 915-917 MHz limits?"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))
from rover_comms.sim.world import Setup, Trouble, run  # noqa: E402

B = dict(patchy=True, anchored=True, profile="israel")
CASES = {"2 rovers": Setup(rovers=2, **B), "4 rovers": Setup(**B), "4 rovers, 30 % lost": Setup(trouble=Trouble(.3), **B),
         "4 rovers, 60 % lost, 5 s late, 10 % repeated": Setup(trouble=Trouble(.6, 5, .1), **B),
         "4 rovers, one disappears": Setup(dead=(2, 1500), **B),
         "8 rovers, 5 m blocks": Setup(rovers=8, block=5.0, **B),
         "8 rovers, 5 m blocks, 30 % lost": Setup(rovers=8, block=5.0, trouble=Trouble(.3), **B)}


def job(a):
    return run(CASES[a[0]], a[1])


if __name__ == "__main__":
    n = 6
    todo = [(c, k) for c in CASES for k in range(n)]
    with ProcessPoolExecutor() as pool:
        out = dict(zip(todo, pool.map(job, todo)))
    for c in CASES:
        r = [out[c, k] for k in range(n)]
        m = lambda k: np.mean([getattr(x, k) for x in r])  # noqa: E731
        print(f"{c:46} {m('covered') / 60:6.1f} min  collected {m('collected'):.1%}  same block {m('clash'):4.0f} s (longest {max(x.clash_longest for x in r):.0f})"
              f"  drop clash {m('drop_clash'):3.0f} s  busiest hour {max(x.worst_hour for x in r):.2%}  channel {m('channel'):.1%}"
              f"  arrive {m('arrived'):.0%}  agreed {m('agreed'):.0%}")
