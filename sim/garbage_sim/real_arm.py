"""One arm as it would be built: play, bending, servos that give way, wrong joint readings and wrong calibration.

Every error is fixed for a trial, as it is for a real arm on one day, and the controller does not know it.
"""
from __future__ import annotations

import csv
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from math import inf, radians
from pathlib import Path

import mujoco
import numpy as np

from . import scenes
from .control import HOVER, Noise, Picker
from .planner import ARMS, Planner, joints
from .rover import arms_version, design, ik
from .trials import wilson

LAG = .1                    # s, how late a servo follows; the vision thread's estimate
WINDOW = radians(2)         # add_up works only this close to the target, or once the target has stood still
NEAR, TOUCH = .004, .002       # m: height of the second look; how far the ground must push the sprung tip in
AXES = {"turret": (0, 0, 1), "upper": (0, 1, 0), "fore": (0, 1, 0), "wrist": (0, 1, 0), "roll": (1, 0, 0)}


@dataclass(frozen=True)
class Servo:
    """Published single-sample measurements with default settings, collected by the arm thread."""
    play: float                # deg, total free movement of the output shaft
    stiff: float               # N m/rad
    band: float                # deg off target before the servo pushes back
    repeat: float              # deg, standard deviation of where it stops


# ST3215: 2.0 deg at 0.98 N m and 2.6 deg at 1.47 N m give a 0.8 deg dead band and 47 N m/rad.
# STS3250: 1.23 deg at 1.96 N m; its dead band is not published, so it is taken as part of that figure.
ST3215, STS3250 = Servo(.87, 47., .8, .17), Servo(.43, 91., 0., .012)
KITS = {"ST3215": (ST3215,) * 5, "mixed": (ST3215, STS3250, STS3250, ST3215, ST3215),
        "STS3250": (STS3250,) * 5}      # mixed: the strong servos in shoulder and elbow
COUNT = (1, 2, 2, 1, 1)        # servos per joint


@dataclass(frozen=True)
class Effects:
    """play, stiff and band hold one value per joint: turret, shoulder, elbow, wrist, roll."""
    play: tuple = (0.,) * 5    # deg of free movement after the gears, which the servo does not see
    stiff: tuple = (inf,) * 5  # N m/rad, how stiffly the servos hold. inf: weight fully compensated
    band: tuple = (0.,) * 5    # deg
    repeat: tuple = (0.,) * 5  # deg
    bend: float = inf          # N m/rad: stiffness of the structure at each joint
    read: float = 0.0          # deg: amplitude of each joint's reading error, which varies once per turn
    calib: float = 0.0         # m: horizontal error between camera and arm, direction random
    plane: float = 0.0         # m: height error of the flat ground plane, up or down. > 0: the planner sees no stones
    high: float = 0.0          # m: the tip is this much too high, or too low if negative
    across: float = 0.0        # m: fixed aim error across the item's long axis
    along: float = 0.0         # m: and along it
    # Fixes
    tip_camera: bool = False   # measure and correct the aim HOVER above the item
    tip_error: float = .001    # m: standard deviation of that measurement per axis
    settle: float = .5         # s the arm rests before each picture
    near: bool = True          # do so again just above the ground
    glide: bool = False        # instead, correct all the way down with the vision thread's Glide
    feel: bool = True          # glide: stop all correction once the sprung tip feels the ground
    blind: float = 0.0         # m: below this height the hand hides the item from the camera
    touch: bool = False        # lower until a switch on the sprung tip feels the ground
    by_load: bool = False      # feel it from the shoulder servos' load instead, without a switch
    press: float = 0.0         # m: aim this much lower than planned; the tweezer's spring takes up to 12 mm
    comp: float = 0.0          # share of the sag under the arm's known weight that the controller adds to its command
    preload: float = 0.0       # N m: elastic cord that always pulls the turret one way
    gain: float = .08          # add_up: share of the remaining error that is added, 50 times a second
    add_up: bool = False       # keep raising the command until the joint sensor shows that the joint has moved


def real(kit: str, **kw) -> Effects:
    k = KITS[kit]
    return Effects(tuple(s.play for s in k), tuple(s.stiff * n for s, n in zip(k, COUNT)), tuple(s.band for s in k),
                   tuple(s.repeat for s in k), **kw)


def soften(spec: mujoco.MjSpec, fx: Effects, arm: str = "fl") -> None:
    """Extra passive joints behind each servo for play and bending."""
    for (j, axis), play in zip(AXES.items(), fx.play):
        body = spec.body(f"{arm}_{j}")
        if play:
            half = radians(play) / 2
            body.add_joint(name=f"{arm}_{j}_play", axis=axis, range=[-half, half], limited=True, armature=.003,
                           damping=.05, frictionloss=.02, solref_limit=[.004, 1])
        if fx.bend < inf:
            body.add_joint(name=f"{arm}_{j}_bend", axis=axis, stiffness=fx.bend, armature=.003, damping=.002 * fx.bend)


class FlatPlanner(Planner):
    """Sees only a flat plane: nothing on the ground can change its choice of grasp."""

    def _penetration(self, arm, tool) -> float:
        return 0.0


class RealPicker(Picker):
    def __init__(self, scene, fx: Effects, noise: Noise = Noise(), on_step=None, who: int | None = None):
        """who: number of the arm, for several butts with the same one. None: a new arm for every scene."""
        super().__init__(scene, replace(noise, z=0.0), None, on_step=on_step)
        rng = np.random.default_rng([scene.seed if who is None else who, 99])
        self.fx = fx
        self.phase = rng.uniform(0, 2 * np.pi, len(self.names))
        a = rng.uniform(0, 2 * np.pi)
        self.calib = fx.calib * np.array([np.cos(a), np.sin(a)])
        self.plane = fx.plane * rng.choice([-1, 1])
        if fx.plane:
            self.planner = FlatPlanner(scene.model)
        self.stiff, self.band = np.array(fx.stiff), np.radians(fx.band)
        self.soft = np.isfinite(self.stiff)
        self.kp = np.where(self.soft, self.stiff, self.kp)
        self.m.actuator_gainprm[self.act, 0], self.m.actuator_biasprm[self.act, 1] = self.kp, -self.kp
        self.m.actuator_biasprm[self.act, 2] = np.where(self.soft, -LAG * self.kp, self.m.actuator_biasprm[self.act, 2])
        self.adr = np.array([self.m.joint(n).qposadr[0] for n in self.names])
        self.stop = np.zeros(len(self.names))   # rad, where the servos happen to stop
        self.asked, self.rest = self.q.copy(), 0.0             # last target, and s since it changed
        self.extra, self.tick = np.zeros(len(self.names)), 0   # rad, added up by fx.add_up
        self.push = np.array([1., 0, 0, 0, 0]) * fx.preload
        self.tip: list[tuple] = []              # mm, tip error along and across the item's first position
        self.hover: list[float] = []            # mm, sideways error at HOVER, before the descent
        self.push_mm: list[float] = []          # mm, how far the descent pushed the item
        self.aim: list[float] = []              # m, sideways error of the tip when the jaws start to close
        self.high: list[float] = []             # m, how much higher than planned the tip stops. Meaningless once it touches

    def apply(self) -> None:
        super().apply()
        ideal, self.d.qfrc_applied[self.dof] = self.d.ctrl[self.act].copy(), self.push
        load = (ideal - self.q) * self.kp - self.push       # torque the servos must give, from the arm's known weight
        sign = np.where(np.abs(load) > .1, np.sign(load), 0)
        fix = self.fx.comp * (load / self.kp + sign * self.band) + (sign * np.radians(self.fx.play) / 2 if self.fx.comp else 0)
        goal = self.q + np.where(self.soft, fix, ideal - self.q) + self.stop + radians(self.fx.read) * np.sin(self.q + self.phase)
        at = self.d.qpos[self.adr]
        if self.fx.add_up:
            self.tick += 1
            if self.tick % 20 == 0:                        # 50 Hz, as a servo bus allows
                seen = at - radians(self.fx.read) * np.sin(self.q + self.phase)
                off = self.q - seen
                self.rest = self.rest + .02 if np.allclose(self.q, self.asked, atol=1e-5) else 0.0
                self.asked = self.q.copy()
                # not while the joint lags behind a move, or the sum runs away
                still = (np.abs(off) < WINDOW) | (self.rest > 3 * LAG)
                self.extra = np.clip(self.extra + self.fx.gain * off * still, -.05, .05)
            goal = goal + self.extra
        off = goal - at
        self.d.ctrl[self.act] = at + np.sign(off) * np.maximum(np.abs(off) - self.band, 0)

    def attempt(self):
        self.stop = self.rng.normal(0, np.radians(self.fx.repeat))
        return (yield from super().attempt())

    def perceive(self, noise: Noise):
        pos, yaw, pos_b, yaw_b = super().perceive(noise)
        c, s = np.cos(self.item_pose()[1]), np.sin(self.item_pose()[1])
        e = self.calib + [c * self.fx.along - s * self.fx.across, s * self.fx.along + c * self.fx.across]
        pos[:2] += e
        pos_b = pos_b + [*e, 0]
        if self.fx.plane:
            pos_b[2] = -self.d.body("base_link").xpos[2] + self.plane
        return pos, yaw, pos_b, yaw_b

    def _miss(self, g, rel, back: float) -> np.ndarray:
        """Where the tip will touch down, minus where it should, if it goes straight on from `back`."""
        site, tool = self.d.site(self.tool.site), self.tool
        touch = site.xpos + site.xmat.reshape(3, 3)[:, 0] * (tool.extension(g.jaw) - tool.press + back)
        pos = self.item_pose()[0]
        level = pos[2] + self.item.height * (.5 if tool.gripper.datum == "top" else -.5)
        return np.array([*((touch - pos)[:2] - rel), touch[2] - (level - tool.press)])

    def _arrive(self, most=1.5):
        """Wait until the joint sensors show that the arm has stopped. A real arm must do so too, because it lags."""
        last = self.d.qpos[self.adr].copy()
        for _ in range(int(most / .1)):
            yield from self.hold(.1)
            now = self.d.qpos[self.adr].copy()
            if np.abs(now - last).max() < radians(.05):
                return
            last = now

    def _centre(self, g, back: float):
        """Move the tip over the spot where it should touch down, as seen by the camera at the tip. Steps smaller than
        the dead band do nothing, so they add up until the arm moves."""
        for _ in range(8):
            yield from self.hold(self.fx.settle)
            e = self._miss(g, self.rel, back)[:2] + self.rng.normal(0, self.fx.tip_error, 2)
            if np.hypot(*e) < .002:
                break
            better = replace(g, pos=g.pos - [*e, 0])
            try:
                q = joints(better, back)
                joints(better)
            except ik.Unreachable:
                break
            g = better
            yield from self.move(q, speed=.3)
        yield from self._arrive()
        return g

    def refine(self, g, pos_b, yaw_b):
        self.rel = (g.pos - pos_b)[:2]
        yield from self._arrive()
        g = replace(g, pos=g.pos + [0, 0, self.fx.high - self.fx.press])
        if self.fx.tip_camera:
            turn = self.item_pose()[1] + self.rng.normal(0, radians(3)) - yaw_b
            turn = (turn + np.pi / 2) % np.pi - np.pi / 2
            c, s = np.cos(turn), np.sin(turn)
            self.rel = np.array([[c, -s], [s, c]]) @ self.rel
            g = yield from self._centre(replace(g, heading=g.heading + turn), HOVER)
        return g

    def land(self, g, pos_b, yaw_b):
        before = self.item_pose()
        self.free = np.mean([self._load() for _ in range(5)])        # with the hand in the air
        self.hover.append(1000 * float(np.hypot(*self._miss(g, self.rel, HOVER)[:2])))
        if self.fx.glide:
            g = yield from self._glide(g, yaw_b)
        elif self.fx.tip_camera and self.fx.near:
            yield from self.slide(g, HOVER, NEAR, .04)
            g = yield from self._centre(g, NEAR)
            yield from self.slide(g, NEAR, 0.0, .04)
        else:
            yield from self.slide(g, HOVER, 0.0, .04)
        yield from self._arrive()
        if self.fx.touch:
            g = yield from self._touch(g)
        x, y, z = self._miss(g, self.rel, 0.0)
        moved, yaw = self.item_pose()[0][:2] - before[0][:2], before[1]     # the hand may have pushed the item
        self.push_mm.append(1000 * float(np.hypot(*moved)))
        e, c, s = np.array([x, y]) + moved, np.cos(yaw), np.sin(yaw)        # against where the item lay before
        self.tip.append((1000 * float(c * e[0] + s * e[1]), 1000 * float(c * e[1] - s * e[0])))
        self.aim.append(float(np.hypot(x, y)))
        self.high.append(float(z))
        return g

    def _glide(self, g, yaw_b, fps=15, delay=.12, lag=.1, land=.002):
        """Runs rover_vision.servo.Glide against the simulated arm. Needs the vision package: set ROVER_VISION_DIR.

        The detector's box is off by the same amount in every picture, the tracker adds a little noise to each."""
        from rover_vision.servo import Glide, Look
        site, dt = self.d.site(self.tool.site), 1 / fps
        bias, turn = self.rng.normal(0, [.001, .00085]), g.heading - yaw_b
        # the tool's axis that lies across the item, to read the hand's true heading from
        across = 1 + int(np.argmax([abs(site.xmat.reshape(3, 3)[:2, k] @ [-np.sin(yaw_b), np.cos(yaw_b)]) for k in (1, 2)]))
        ctl, late = Glide(g.pos[:2], yaw_b, HOVER, speed=.03, gate=land), []
        now, down, tries = 0.0, 0, 0
        goal = np.array(self.q)
        while now < 8:
            x, y = site.xmat.reshape(3, 3)[:2, across]
            hand, seen = np.arctan2(y, x) - np.pi / 2, None
            hand = yaw_b + (hand - yaw_b + np.pi / 2) % np.pi - np.pi / 2
            if self.rng.random() > .1 and ctl.h >= self.fx.blind:
                e = -self._miss(g, self.rel, max(ctl.h, 0))[:2]
                c, s = np.cos(hand), np.sin(hand)
                off = np.array([c * e[0] + s * e[1], c * e[1] - s * e[0]]) + bias + self.rng.normal(0, .0003, 2)
                seen = Look(off, (self.item_pose()[1] - hand + np.pi / 2) % np.pi - np.pi / 2 + self.rng.normal(0, radians(4)))
            late.append((now, seen))
            taken, seen = now, None
            while late and late[0][0] <= now - delay:
                taken, seen = late.pop(0)
            xy, yaw, h, ground = ctl.step(now, dt, seen, taken)
            better = replace(g, pos=np.array([*xy, g.pos[2]]), heading=yaw + turn)
            try:
                goal = np.array([joints(better, h)[k] for k in self.names])
                joints(better)
                g = better
            except ik.Unreachable:
                break
            for _ in range(round(dt / self.m.opt.timestep)):
                self.q = self.q + (goal - self.q) * self.m.opt.timestep / lag
                yield
            now += dt
            if self.fx.feel and self.d.joint(f"{self.tool.name}_float").qpos[0] > TOUCH:
                return replace(g, pos=g.pos + [0, 0, max(ctl.h, 0)])      # felt the ground: stop, or the hand drags the item along
            down = down + 1 if ground else 0
            if down * dt > delay + 3 * lag + dt:
                tries += 1
                if abs(np.median(ctl.off)) < land or tries == 4:
                    break
                down, ctl.h, ctl.off = 0, .003, []
        if ctl.h > 0:                                     # never good enough: go down anyway
            yield from self.slide(g, ctl.h, 0.0, .04)
        return g

    def _load(self) -> float:
        """Shoulder torque as an ST3215 reports it [N m]: nothing inside its dead band, and 1% of stall per servo of noise."""
        return float(self.kp[1] * (self.d.ctrl[self.act[1]] - self.d.qpos[self.adr[1]]) + self.rng.normal(0, .04))

    def _touch_by_load(self, g):
        """Go down until the shoulder's load has changed by what about 2.5 N at the tip gives."""
        reach = np.hypot(*(g.pos[:2] - ARMS[self.arm].mount[:2]))
        for _ in range(60):
            now = np.mean([self._load() for _ in range(5)])
            if abs(now - self.free) > 2.5 * reach:
                break
            lower = replace(g, pos=g.pos - [0, 0, .0005])
            try:
                self.q = np.array([joints(lower)[k] for k in self.names])
            except ik.Unreachable:
                break
            g = lower
            yield from self.hold(.04)
        return g

    def _touch(self, g):
        """Go on down until the ground pushes the sprung tip in by TOUCH, or up if it is pushed in too far."""
        if self.fx.by_load:
            return (yield from self._touch_by_load(g))
        slide = self.d.joint(f"{self.tool.name}_float")
        for _ in range(80):
            pushed = slide.qpos[0]
            if TOUCH <= pushed <= 2.5 * TOUCH:
                break
            lower = replace(g, pos=g.pos - [0, 0, .0005 if pushed < TOUCH else -.0005])
            try:
                self.q = np.array([joints(lower)[k] for k in self.names])
            except ik.Unreachable:
                break
            g = lower
            yield from self.hold(.02)
        yield from self.hold(.1)
        return g


def trial(seed: int, scene: str, fx: Effects, attempts: int = 3, noise: Noise = Noise(), **params) -> dict:
    s = scenes.make(scene, seed, stand=True, modify=lambda spec: soften(spec, fx), **params)
    return report(s, RealPicker(s, fx, noise), attempts)


def report(s: scenes.Scene, p: RealPicker, attempts: int) -> dict:
    r = p.run(attempts)
    bad = bool(s.data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number)
    return dict(scene=s.name, seed=s.seed, kind=s.item.kind, success=r.success, attempts=r.attempts, reason=r.reason,
                time=round(r.time, 2), aim_mm=round(1000 * p.aim[0], 2) if p.aim else None,
                high_mm=round(1000 * p.high[0], 2) if p.high else None, diverged=bad,
                along_mm=round(p.tip[0][0], 2) if p.tip else None, across_mm=round(p.tip[0][1], 2) if p.tip else None,
                hover_mm=round(p.hover[0], 2) if p.hover else None,
                pushed_mm=round(p.push_mm[0], 2) if p.push_mm else None, **s.info)


OTHER = dict(bend=500., read=.25, calib=.004, plane=.004)       # my guesses for a first printed arm
FIXES = {"tip camera": dict(tip_camera=True), "touch": dict(touch=True), "press": dict(press=.006), "comp": dict(comp=.8), "cord": dict(preload=.08), "add up": dict(add_up=True)}


def field_arm(kit: str = "ST3215") -> Effects:
    """The arm thread's plan: one look from HOVER, then a straight descent on joint sensors until the ground is felt."""
    return real(kit, **OTHER, tip_camera=True, near=False, touch=True, add_up=True, preload=.08)


def cases() -> dict[str, Effects]:
    five = lambda v: (float(v),) * 5  # noqa: E731
    out = {"none": Effects()}
    out |= {f"play {v:g} deg": Effects(play=five(v)) for v in (.3, .5, .9)}
    for name in KITS:
        k = real(name)
        out |= {f"{name} play": Effects(play=k.play), f"{name} sag": Effects(stiff=k.stiff, band=k.band),
                f"{name} play+sag": k}
    out |= {f"bend {v:g}": Effects(bend=v) for v in (1000., 500., 300.)}
    out |= {f"read {v:g} deg": Effects(read=v) for v in (.25, .5)}
    out |= {f"calib {v:g} mm": Effects(calib=v / 1000) for v in (2, 4, 6)}
    out |= {f"plane {v:g} mm": Effects(plane=v / 1000) for v in (3, 5)}
    sets = [(), *((f,) for f in FIXES), ("tip camera", "touch"), ("touch", "add up", "cord"),
            ("tip camera", "touch", "add up", "cord")]
    for name in KITS:
        for s in sets:
            kw = {k: v for f in s for k, v in FIXES[f].items()}
            out[" + ".join((f"all {name}", *s))] = real(name, **OTHER, **kw)
        out[f"all {name} + one look + touch"] = real(name, **OTHER, tip_camera=True, near=False, touch=True)
        out[f"all {name} + one look + touch + add up + cord"] = field_arm(name)
    return out


def _job(a) -> dict:
    case, scene, seed = a
    return dict(case=case, **trial(seed, scene, cases()[case]), arms=arms_version())


def run(n: int, out: Path, scenes_=("sidewalk", "pavers"), first_seed: int = 0) -> list[dict]:
    """n seeds per case and scene, the same seeds for every case."""
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    jobs = [(c, s, k) for c in cases() for s in scenes_ for k in range(first_seed, first_seed + n)]
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(_job, jobs, chunksize=8))
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)
    return rows


def show(rows: list[dict]) -> None:
    print(f"{'case':<48}{'scene':<10}{'first try':>18}{'after 3':>9}{'aim mm':>8}{'high mm':>9}")
    for c, s in dict.fromkeys((r["case"], r["scene"]) for r in rows):
        x = [r for r in rows if (r["case"], r["scene"]) == (c, s)]
        k = sum(r["success"] and r["attempts"] == 1 for r in x)
        lo, hi = wilson(k, len(x))
        aim, high = (np.median([r[q] for r in x if r[q] is not None]) for q in ("aim_mm", "high_mm"))
        print(f"{c:<48}{s:<10}{k / len(x):>6.0%} [{lo:>3.0%}, {hi:>4.0%}]{np.mean([r['success'] for r in x]):>8.0%}{aim:>8.1f}{high:>9.1f}")
