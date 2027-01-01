"""Pick each test item 9 times, with the target off by 0 or +/- item.error in x and y."""
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_arms.trials import ITEMS, run  # noqa: E402


def one(job):
    i, off = job
    return i, run(ITEMS[i], off)


if __name__ == "__main__":
    jobs = [(i, (sx * it.error[0], sy * it.error[1])) for i, it in enumerate(ITEMS) for sx, sy in product((-1, 0, 1), repeat=2)]
    res = {}
    with ProcessPoolExecutor() as ex:
        for i, ok in ex.map(one, jobs):
            res.setdefault(i, []).append(ok)
    for i, r in res.items():
        print(f"{ITEMS[i].name:34s} {sum(r)}/{len(r)}  {''.join('.x'[not k] for k in r)}")
