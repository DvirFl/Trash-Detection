"""python -m garbage_sim.camera_loop: whole picks in which the vision thread's picker finds the butt in rendered pictures.

    export PYTHONPATH=../vision ROVER_HANDS_DIR=.../arms-field/models      # rover_vision with pick.py, and the drawn hands
    python -m garbage_sim.camera_loop --hand tweezer --look 0.025 0.04 0.06 -n 40
    python -m garbage_sim.camera_loop --hand needles --lens 0.017 0 0.055 --misses out_dir      # another camera place, and pictures of the misses

Use --first 6000 and up for tuning, and seeds that nobody has used (see the README) only to test the final choice.
"""
from __future__ import annotations

import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path

os.environ.setdefault("ROVER_ARM", "field")                       # before the arm model is loaded
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MUJOCO_GL", "egl")

ARM = "no cords, one elbow"          # the arm to build
SMALL = ("twig_piece", "olive_stone", "sunflower_shell", "white_pebble", "eucalyptus_bark", "nothing")      # what --decoy sends the arm to


def series(job: dict) -> list[dict]:
    """Several butts in a row with the same arm, which remembers the ground height if job["remember"]."""
    from rover_control.ground import Ground
    ground = Ground() if job["remember"] else None
    return [one(job | dict(seed=k), ground) for k in job["seeds"]]


def one(job: dict, ground=None) -> dict:
    import cv2

    from rover_control.eye import looking
    from rover_control.pick import FAST

    from . import budget, real_run
    from .origin import origin
    from .tip_camera import Mount
    cv2.setNumThreads(1)
    look, mount = job["look"], Mount(lens=tuple(job["lens"]), grey=job["grey"], ahead=job["ahead"])
    settings = looking(FAST, look)
    missed = []

    def watch(eye):
        aim = eye.aim

        def spy(*at):
            got = aim(*at)
            if got is None:
                missed.append((eye.why, eye.take()[0]))
            return got
        eye.aim = spy
    r, sim = real_run.run(job["seed"], job["ground"], budget.CASES[ARM], job["hand"], budget.MAST, settings, rendered=True, mount=mount, on_eye=watch,
                          eye=dict(search=job["search"]), who=job["who"], ground=ground, decoy=SMALL[job["seed"] % len(SMALL)] if job["decoy"] else None, check=job["check"])
    if job["misses"]:
        for k, (why, image) in enumerate(missed):
            cv2.imwrite(str(Path(job["misses"]) / f"{job['hand']}_{job['ground']}_{job['seed']}_{k}_{why.replace(' ', '_')}.png"), image)
    return {k: job[k] for k in ("hand", "ground", "look", "search", "seed", "who", "remember")} | dict(
        kind=sim.p.item.kind, debris=len(sim.debris), wrong=sim.wrong(), sent=sim.sent, check=job["check"], binned=bool(sim.p.in_bin()), tries=r.tries, reasons=r.reasons, stopped=r.stopped, unseen=[w for w, _ in missed],
        time=round(sum(r.seconds.values()), 1), mount=asdict(mount)) | origin(budget.CASES[ARM], job["ground"])


def show(rows: list[dict]) -> None:
    wrong = sum(len(r.get("wrong", [])) for r in rows)
    if wrong:
        print(f"{wrong} things in the tin that are not butts")
    for key in dict.fromkeys((r["hand"], r["ground"], r["look"], r["search"]) for r in rows):
        x = [r for r in rows if (r["hand"], r["ground"], r["look"], r["search"]) == key]
        print(f"{key[0]:8} {key[1]:9} look {1000 * key[2]:3.0f} mm, search {1000 * key[3]:2.0f} mm: first try {sum(r['binned'] and r['tries'] == 1 for r in x)}, "
              f"within 3 {sum(r['binned'] for r in x)} of {len(x)}, first look found nothing {sum(r['reasons'][:1] == ['butt not seen from above'] for r in x)}, "
              f"{sum(r['time'] for r in x) / len(x):.1f} s", flush=True)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--hand", nargs="+", default=["tweezer"], choices=["tweezer", "needles"])
    p.add_argument("--ground", nargs="+", default=["pavers", "sidewalk"])
    p.add_argument("--look", nargs="+", type=float, default=[.04], help="m above the ground")
    p.add_argument("--search", nargs="+", type=float, default=[.02], help="m around the expected place in which the butt may be")
    p.add_argument("--lens", nargs=3, type=float, default=[.017, 0., .045], help="m in the drawn hand's frame: along the tool, sideways, off the tool")
    p.add_argument("--ahead", type=float, default=.045, help="m beyond the tips at which the lens points")
    p.add_argument("--light", action="store_true", help="the hand's printed parts light instead of matt dark grey")
    p.add_argument("--forget", action="store_true", help="don't carry the felt ground height over to the next butt")
    p.add_argument("--decoy", action="store_true", help="street only: send the arm to a small look-alike, as if the body camera had mistaken it for a butt")
    p.add_argument("--check", action="store_true", help="the tip camera checks that the thing is a butt")
    p.add_argument("--per-arm", type=int, default=5, help="butts in a row with the same arm")
    p.add_argument("-n", type=int, default=40)
    p.add_argument("--first", type=int, default=6000, help="first seed")
    p.add_argument("-o", type=Path, help="add the rows to this .jsonl file")
    p.add_argument("--misses", type=Path, help="folder for pictures in which the butt was not found")
    p.add_argument("--workers", type=int, default=4)
    a = p.parse_args()
    if a.misses:
        a.misses.mkdir(parents=True, exist_ok=True)
    jobs = [dict(hand=h, ground=g, look=z, search=w, who=k, remember=not a.forget, decoy=a.decoy, check=a.check, seeds=list(range(k, min(k + a.per_arm, a.first + a.n))), lens=a.lens, grey=not a.light, ahead=a.ahead, misses=str(a.misses) if a.misses else "")
            for h in a.hand for g in a.ground for z in a.look for w in a.search for k in range(a.first, a.first + a.n, a.per_arm)]
    rows = []
    with ProcessPoolExecutor(a.workers, max_tasks_per_child=2) as pool:
        for r in (r for rs in pool.map(series, jobs) for r in rs):
            rows.append(r)
            if a.o:
                with a.o.open("a") as f:
                    f.write(json.dumps(r) + "\n")
            if len(rows) % a.n == 0:
                show(rows[-a.n:])


if __name__ == "__main__":
    main()
