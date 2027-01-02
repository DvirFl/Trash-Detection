"""Batches of random pickups, run in parallel, and one-parameter sweeps."""
from __future__ import annotations

import csv
import os
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from functools import partial
from math import sqrt
from pathlib import Path

import mujoco

from . import scenes
from .control import CLOSE_LOOK, Noise, Picker
from .rover import arms_version


def one(seed: int, scene: str, noise: Noise = Noise(), close: Noise | None = CLOSE_LOOK, know_halves: bool = False,
        attempts: int = 3, **params) -> dict:
    s = scenes.make(scene, seed, **params)
    p = Picker(s, noise, close, know_halves)
    r = p.run(attempts)
    diverged = bool(s.data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number)
    return dict(scene=scene, seed=seed, kind=s.item.kind, mass=s.item.mass, friction=s.item.friction, **asdict(r),
                noise_xy=noise.xy,
                close_xy=close.xy if close else None, close_looks=p.looks, know_halves=know_halves, **s.info,
                diverged=diverged, arms=arms_version())


def batch(scene: str, n: int, workers: int | None = None, first_seed: int = 0, **kw) -> list[dict]:
    with ProcessPoolExecutor(workers or os.cpu_count()) as ex:
        return list(ex.map(partial(one, scene=scene, **kw), range(first_seed, first_seed + n), chunksize=2))


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    p, d = k / n, 1 + z * z / n
    c, h = p + z * z / (2 * n), z * sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (c - h) / d, (c + h) / d


def summary(rows: list[dict]) -> dict:
    n, ok = len(rows), sum(r["success"] for r in rows)
    first = sum(r["success"] and r["attempts"] == 1 for r in rows)
    times = sorted(r["time"] for r in rows if r["success"])
    return dict(n=n, success=ok / n, ci=wilson(ok, n), first_try=first / n,
                median_time=times[len(times) // 2] if times else None,
                failures=dict(Counter(r["reason"] for r in rows if not r["success"])))


def show(label: str, rows: list[dict]) -> None:
    s = summary(rows)
    t = f"{s['median_time']:.1f} s" if s["median_time"] else "-"
    print(f"{label:<28} {s['success']:>5.0%}  [{s['ci'][0]:.0%}, {s['ci'][1]:.0%}]  first try {s['first_try']:.0%}  "
          f"{t}  n={s['n']}  {s['failures'] or ''}", flush=True)


def save(path: str | Path, rows: list[dict]) -> None:
    keys = list(dict.fromkeys(k for r in rows for k in r))
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def sweep_aim(scene: str, n: int, sigmas_mm=(0, 1, 2, 3, 4, 6, 8)) -> list[dict]:
    """First-try success against x-y aim error (standard deviation per axis), without the close look."""
    rows = []
    for s in sigmas_mm:
        part = batch(scene, n, noise=replace(Noise(), xy=s / 1000), close=None, attempts=1)
        show(f"{scene} aim sd {s} mm", part)
        rows += part
    return rows


def sweep_crack(n: int, kind="butt_round", know_halves=False, widths_mm=(8, 9, 10, 12, 15, 20, 25),
                depth=.02) -> list[dict]:
    """First-try success against crack width at a fixed depth."""
    rows = []
    for w in widths_mm:
        part = batch("crack", n, attempts=1, know_halves=know_halves, crack_width=w / 1000, crack_depth=depth, kind=kind)
        show(f"{kind}, crack {w} mm wide", part)
        rows += [r | {"nominal_width": w / 1000} for r in part]
    return rows
