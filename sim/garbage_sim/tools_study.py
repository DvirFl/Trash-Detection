"""Needles against tweezers on four surfaces, and how far off each tool may be."""
from __future__ import annotations

import json
import os
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import needle, real_arm
from .control import Noise
from .real_arm import Effects, field_arm
from .rover import arms_version
from .trials import wilson

SURFACES = {"flat": ("sidewalk", {}), "brick": ("pavers", {}), "across a joint": ("pavers", dict(on_joint="across")),
            "in a joint": ("pavers", dict(on_joint="along")), "crack": ("rough_crack", {})}
SHUT = (0., 0., 0., 0., .87)          # play taken up by cords and by servo pairs that push against each other; the roll keeps its play
ONE = replace(field_arm(), play=SHUT)
GLIDE = replace(ONE, glide=True, add_up=False)      # Glide adds up what the arm does not follow itself. Both together overshoot
ARMS = {"ideal": Effects(), "shut, 1 look": ONE, "open, 1 look": field_arm(), "shut, glide": GLIDE,
        "glide, blind < 10": replace(GLIDE, blind=.01)}
OFF = (0, 2, 4, 6, 8, 10)              # mm
TOOLS = {"tweezer": None, "needles": dict(guide=False), "needles + V": dict(guide=True)}
STILL = Noise(xy=0, z=0, yaw=np.radians(3), size=0)


def one(job) -> dict:
    part, tool, surface, label, fx, seed, kw = job
    scene, more = SURFACES[surface]
    kw = dict(kw) | more
    run = real_arm.trial if TOOLS[tool] is None else needle.trial
    r = run(seed, scene, fx, **kw, **(TOOLS[tool] or {}))
    return dict(part=part, tool=tool, surface=surface, case=label) | r | dict(arms=arms_version())


def jobs(part: str, n: int, first: int = 0):
    """arm: whole pickups, up to 3 tries. off: one try at a fixed aim error, with an ideal arm."""
    for k in range(first, first + n):
        for t in TOOLS:
            if part == "arm":
                for s in SURFACES:
                    for a, fx in ARMS.items():
                        if s == "crack" and fx.glide:
                            continue
                        yield part, t, s, a, fx, k, {}
            else:
                for s in ("brick", "in a joint"):
                    for way in ("across", "along"):
                        for mm in OFF if way == "across" else OFF[1:]:
                            yield part, t, s, f"{way} {mm}", Effects(**{way: mm / 1000}), k, dict(noise=STILL, attempts=1)


def run(part: str, n: int, out: Path, first: int = 0) -> list[dict]:
    """Writes each result as it comes, so that a stopped run keeps what it has."""
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    rows = []
    with ProcessPoolExecutor() as pool, out.open("a") as f:
        for r in pool.map(one, jobs(part, n, first), chunksize=2):
            rows.append(r)
            f.write(json.dumps(r, default=float) + "\n")
            f.flush()
    return rows


def load(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.open()]


def show(rows: list[dict]) -> None:
    rows = [r for r in rows if r["surface"] != "in a joint" or r.get("off_joint_mm", 0) <= 4]      # the rest rolled out of their joint
    for key in dict.fromkeys((r["surface"], r["case"]) for r in rows):
        text = f"{key[0]:<16}{key[1]:<22}"
        for t in TOOLS:
            x = [r for r in rows if (r["surface"], r["case"]) == key and r["tool"] == t]
            k = sum(r["success"] and r["attempts"] == 1 for r in x)
            lo, hi = wilson(k, len(x))
            text += f"  {t} {k / len(x):4.0%} [{lo:.0%}, {hi:.0%}] {np.mean([r['success'] for r in x]):4.0%}"
        print(text)
