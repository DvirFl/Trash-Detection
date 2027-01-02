"""Which error of the arm matters? Starts from the field arm and changes one thing at a time, on the same butts."""
from __future__ import annotations

import json
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from math import inf
from pathlib import Path

import numpy as np

from . import real_arm
from .control import Noise
from .real_arm import Effects
from .tools_study import ONE, SURFACES

NONE = (0.,) * 5
PLAY = .87
ONE_ELBOW = dict(stiff=(47., 94., 47., 47., 47.), play=(0., 0., PLAY, 0., PLAY))
SIMPLE = replace(ONE, stiff=ONE_ELBOW["stiff"], play=(PLAY, 0., PLAY, PLAY, PLAY), preload=0., tip_camera=False, settle=.5, touch=False, press=.006)
BASE = replace(ONE, settle=.5)
PLAIN = replace(BASE, stiff=ONE_ELBOW["stiff"], play=(PLAY, 0., PLAY, PLAY, PLAY), preload=0.)      # the arm thread's next version
PARTS = {
    "field arm": BASE,
    "one elbow servo": replace(BASE, **ONE_ELBOW),
    "no cords": replace(BASE, play=(PLAY, 0., 0., PLAY, PLAY), preload=0.),
    "no cords, one elbow": PLAIN,
    "no cords, one elbow, shoulder play open": replace(PLAIN, play=(PLAY,) * 5),
    "no tip camera": replace(BASE, tip_camera=False),
    "no foot: feel by load": replace(BASE, by_load=True),
    "no foot: 6 mm deeper": replace(BASE, touch=False, press=.006),
    "simplest": SIMPLE,
    "simplest, feels by load": replace(SIMPLE, press=0., touch=True, by_load=True),
    "simplest, small dead band": replace(SIMPLE, band=(.2,) * 5),
}
CASES = {
    "no sag": replace(BASE, stiff=(inf,) * 5, band=NONE),
    "no dead band": replace(BASE, band=NONE),
    "dead band 0.2 deg": replace(BASE, band=(.2,) * 5),
    "play open": replace(BASE, play=(PLAY,) * 5),
    "stiff structure": replace(BASE, bend=inf),
    "no reading error": replace(BASE, read=0.),
    "no calibration error": replace(BASE, calib=0.),
    "right ground height": replace(BASE, plane=0.),
    "sag not corrected": replace(BASE, add_up=False),
    "sag from arm weight": replace(BASE, add_up=False, comp=1.),
    "camera waits 0.2 s": replace(ONE, settle=.2),
    "perfect arm, camera": Effects(tip_camera=True, near=False, touch=True),
} | PARTS
MAST = Noise(xy=.0045 / 2.45, z=.0035, yaw=np.radians(7.5), size=.0005)      # vision's figure: 4.5 mm in 95% of cases


def one(job) -> dict:
    case, surface, seed = job
    scene, more = SURFACES[surface]
    return dict(case=case, surface=surface) | real_arm.trial(seed, scene, CASES[case], 1, MAST, **more)


def run(n: int, out: Path, first: int = 0, cases=tuple(CASES)) -> None:
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    jobs = [(c, s, k) for k in range(first, first + n) for s in ("brick", "in a joint") for c in cases]
    with ProcessPoolExecutor() as pool, out.open("a") as f:
        for r in pool.map(one, jobs, chunksize=4):
            f.write(json.dumps(r, default=float) + "\n")
            f.flush()


def show(path: Path) -> None:
    rows = [r for r in map(json.loads, path.open()) if r.get("off_joint_mm", 0) <= 4]
    print(f"{'95% errors in mm':26}{'brick':>9}{'joint':>9}{'at 25 mm':>10}{'landed':>8}{'across':>8}{'along':>7}")
    for c in dict.fromkeys(r["case"] for r in rows):
        x = [r for r in rows if r["case"] == c]
        aimed = [r for r in x if r["across_mm"] is not None]
        p = lambda v: np.percentile(np.abs(v), 95)  # noqa: E731
        hit = [f"{sum(r['success'] for r in y)}/{len(y)}" for y in ([r for r in x if r["surface"] == s] for s in ("brick", "in a joint"))]
        print(f"{c:26}{hit[0]:>9}{hit[1]:>9}{p([r['hover_mm'] for r in aimed]):10.1f}{p([np.hypot(r['across_mm'], r['along_mm']) for r in aimed]):8.1f}"
              f"{p([r['across_mm'] for r in aimed]):8.1f}{p([r['along_mm'] for r in aimed]):7.1f}")


if __name__ == "__main__":
    import sys
    run(int(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 0)
    show(Path(sys.argv[2]))
