"""python -m garbage_sim.trash: the printed arm with its rake picks up cans, cups, bags and bottles, with the real arm's code.

The camera sees the item perfectly here: its true place and heading, with a small error. Items are rigid, bags too.
"""
from __future__ import annotations

import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault("ROVER_ARM", "field")                       # before the arm model is loaded
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np

from rover_control.follow import Follower
from rover_control.hand import Rake
from rover_control.pick import FAST, Arm, Report, Settings, pick

from . import budget, rake_hand as H, scenes
from .origin import origin
from .planner import ARMS
from .real_arm import RealPicker, soften
from .real_run import SimArm
from .rover import design, ik

KINDS = ("can", "cup", "bag", "bottle")
ARM = "no cords"                                                  # the arm to build, with the second elbow servo that the rake needs
SETTINGS = replace(FAST, above=.12, aim_at=.10, pause=.03, lift=.06)
RATED = np.array([.98, 1.96, 1.96, .98, .98])                     # N m that the joints' servos hold all day: one or two ST3215
OVER = dict(upper=np.radians(-90), fore=np.radians(90), wrist=np.radians(90), roll=0.)      # clears deck and box, from arms-field/cad/field.py
FOLD = dict(upper=np.radians(-75), fore=np.radians(125), wrist=np.radians(20), roll=0.)     # close in, to spare the shoulder


class Trash(SimArm):
    """The arm with the rake. Also records what each joint's servos have to give."""

    def __init__(self, picker):
        super().__init__(picker)
        self.load: dict[str, list] = {}
        self.follow = None

    def jaw(self, share: float) -> None:
        g = self.p.tool.gripper
        self.p.d.ctrl[self.p.jaw] = g.close_cmd + share * (g.open_cmd - g.close_cmd)

    def holds(self):
        p = self.p
        return bool(np.linalg.norm(p.d.body(p.body).xpos - p.d.site(p.tool.site).xpos) < .09)

    def wait(self, seconds: float) -> None:
        super().wait(seconds)
        if self.follow:
            self.load.setdefault(self.follow.phase, []).append(np.abs(self.p.d.actuator_force[self.p.act]))

    def boxed(self) -> bool:
        p, base = self.p, self.p.d.body("base_link")
        return H.in_box(base.xmat.reshape(3, 3).T @ (p.d.body(p.body).xpos - base.xpos), self.arm.mount)


def spot(seed: int, mount) -> tuple:
    """A place on the ground that the arm works on."""
    rng = np.random.default_rng([11, seed])
    while True:
        x, y = rng.uniform(*H.AREA[0]), rng.uniform(*H.AREA[1])
        if np.hypot(x, y) < H.FAR:
            return x + mount[0], y + mount[1]


def run(seed: int, ground: str, kind: str, settings: Settings = SETTINGS, height: float = .006, shut_time: float = 1.0, arm: str = ARM,
        on_step=None, on_start=None) -> tuple[Report, Trash]:
    fx, mount = replace(budget.CASES[arm], add_up=False), ARMS["fl"].mount

    def modify(spec):
        soften(spec, fx)
        H.fit_cart(spec, mount)
    at = spot(seed, mount)
    s = scenes.make(ground, seed, kind=kind, stand=True, tool="rake_v", modify=modify, area=(at, at))
    sim = Trash(RealPicker(s, fx, budget.MAST, on_step))
    if on_start:
        on_start(sim)
    p = sim.p
    g, q = p.tool.gripper, lambda pose, turret: np.array([turret, *(pose[k] for k in ("upper", "fore", "wrist", "roll"))])
    x, y, z = np.array(H.DROP) + mount
    drop = ik.solve(sim.arm, (x, y, z), tool=g)
    drop = np.array([drop[n] for n in p.names])
    pos, yaw = sim.spot()
    there = np.arctan2(*(pos - mount[:2])[::-1])
    hand = Rake(SimpleNamespace(write=sim.jaw), lambda share: H.below(H.SHUT + share * (H.OPEN - H.SHUT)), height, shut_time)
    p.q = sim.goal = q(OVER, there)                           # start ready. The parked pose differs between arm packages and can touch the deck
    p.d.qpos[p.adr], p.d.qvel[p.dof] = p.q, 0
    f = Follower(sim, sim.wait)
    sim.follow = None
    a = Arm(f, sim, hand, None, sim.aim, sim.holds, [q(OVER, there), q(OVER, drop[0]), drop])
    f.go(a.drop[0])
    sim.follow = f
    return pick(a, *(pos + p.calib + p.rng.normal(0, budget.MAST.xy, 2)), yaw + p.rng.normal(0, budget.MAST.yaw), settings), sim


def one(job) -> dict:
    kind, ground, seed, more = job
    r, sim = run(seed, ground, kind, **more)
    load = np.vstack([v for v in sim.load.values()])
    worst = {k: np.round(np.max(v, axis=0), 2).tolist() for k, v in sim.load.items()}
    item = sim.p.item
    return dict(kind=kind, seed=seed, eye="perfect", mass_g=round(1000 * item.mass, 1), size_mm=[round(1000 * v) for v in (item.length, item.width, item.height)],
                picked=sim.boxed(), tries=r.tries, reasons=r.reasons, stopped=r.stopped, time=round(sum(r.seconds.values()), 1),
                peak=np.round(load.max(0), 2).tolist(), mean=np.round(load.mean(0), 2).tolist(), worst=worst,
                seconds={k: round(v, 2) for k, v in r.seconds.items()}, settings=more) | origin(budget.CASES[ARM], ground)


def film(path: Path, kinds=KINDS, ground="pavers", seed=7000, speed: float = 2.0, fps: int = 25) -> None:
    """One pick of each kind, `speed` times as fast as real."""
    import imageio
    import mujoco
    with imageio.get_writer(path, fps=fps, macro_block_size=None) as out:
        for k, kind in enumerate(kinds):
            seen = {}

            def shoot(d):
                if "r" not in seen:
                    seen["m"] = seen["sim"].p.m
                    seen["r"], seen["n"], seen["cam"] = mujoco.Renderer(seen["m"], 720, 960), 0, mujoco.MjvCamera()
                    seen["cam"].lookat[:], seen["cam"].distance, seen["cam"].azimuth, seen["cam"].elevation = (.12, .12, .2), 1.55, 125, -18
                seen["n"] += 1
                if seen["sim"].follow and seen["n"] % round(speed / fps / seen["m"].opt.timestep) == 0:
                    seen["r"].update_scene(d, seen["cam"])
                    out.append_data(seen["r"].render())
            run(seed + k, ground, kind, on_step=shoot, on_start=lambda sim, seen=seen: seen.update(sim=sim))
            seen["r"].close()


def show(rows: list[dict]) -> None:
    for k, g in dict.fromkeys((r["kind"], r["ground"]) for r in rows):
        x = [r for r in rows if (r["kind"], r["ground"]) == (k, g)]
        peak = np.max([r["peak"] for r in x], axis=0) / RATED
        print(f"{k:7} {g:9} first try {sum(r['picked'] and r['tries'] == 1 for r in x)}, within 3 {sum(r['picked'] for r in x)} of {len(x)}, "
              f"{np.mean([r['time'] for r in x]):.1f} s, peak % of rating {np.round(100 * peak).astype(int)}", flush=True)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--kind", nargs="+", default=KINDS)
    p.add_argument("--ground", nargs="+", default=["pavers", "sidewalk"])
    p.add_argument("-n", type=int, default=30)
    p.add_argument("--first", type=int, default=6000, help="first seed: 6000 and up for tuning, 7000 and up for the final test")
    p.add_argument("--height", type=float, default=.006, help="m, of the open wires against the expected ground")
    p.add_argument("--shut-time", type=float, default=1.0)
    p.add_argument("-o", type=Path)
    p.add_argument("--film", type=Path, help="instead, write a video of one pick per kind")
    a = p.parse_args()
    if a.film:
        os.environ.setdefault("MUJOCO_GL", "egl")
        return film(a.film, a.kind, a.ground[0], a.first)
    jobs = [(k, g, s, dict(height=a.height, shut_time=a.shut_time)) for k in a.kind for g in a.ground for s in range(a.first, a.first + a.n)]
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(one, jobs))
    show(rows)
    if a.o:
        a.o.write_text("".join(json.dumps(r) + "\n" for r in rows))


if __name__ == "__main__":
    main()
