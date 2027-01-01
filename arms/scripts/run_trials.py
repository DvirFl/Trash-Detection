"""Pickups with each gripper, gripper swaps, cycle time and servo current."""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_arms.trials import CASES, swap  # noqa: E402

SWAPS = (("fl", "tweezer_fl", "slot_1", "tines_fl"), ("fr", "tweezer_fr", "slot_4", "tines_fr"),
         ("rl", "tines_rl", "slot_1", "tweezer_rl"), ("rr", "tines_rr", "slot_4", "tweezer_rr"))


def case(name):
    ok, rig, t = CASES[name]()
    a = np.array(rig.amps)
    return f"{name:28s} {'in bin' if ok else 'FAILED'}  {t:.1f} s  current of all arms: mean {a.mean():.1f} A, peak {a.max():.1f} A"


def change(s):
    t, err, gap = swap(*s)
    return f"{s[0]}: {s[1]} -> {s[3]:10s} {t:.1f} s, {err * 1000:.1f} mm off at the latch, {gap * 1000:.2f} mm gap after"


if __name__ == "__main__":
    with ProcessPoolExecutor() as ex:
        a, b = ex.map(case, CASES), ex.map(change, SWAPS)
        print(*a, *b, sep="\n")
