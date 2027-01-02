"""Pickup sequence: look, plan, approach, close, lift, check, drop in the bin, retry. Also gripper changes."""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Callable

import mujoco
import numpy as np

from .guard import Stuck, aside, rest
from .planner import ARMS, COLLISION_COST, STANDOFF, Grasp, Planner, camera_sees, joints
from .rover import analysis, design, ik
from .scenes import Scene
from .tools import BINS, TOOLS

# A front arm turned further inwards than this, with its forearm up, would hit the camera mast.
INWARD = np.radians(35)
HOVER = .025              # height of the last stop before the grasp
SQUEEZE = .0015           # tweezer: 1.2 N/mm blades, so about 1.8 N


@dataclass
class Noise:
    """Standard deviations of the perceived item pose. Defaults: half the 95 % errors in vision/INTERFACE.md."""
    xy: float = .0025
    z: float = .0035
    yaw: float = np.radians(7.5)
    size: float = .0005


CLOSE_LOOK = Noise(xy=.001, z=.0015, yaw=np.radians(3))   # wrist camera; assumed, to be confirmed by vision


@dataclass
class Result:
    success: bool
    grasped: bool
    attempts: int
    time: float
    reason: str           # ok | blocked | unreachable | missed | dropped


class Arm:
    """One arm's pickup behaviour, written as generators: each `yield` is one physics step.

    Whoever steps the world calls next() on every arm's generator, then `apply()`, then mj_step. That
    lets any number of arms run at once. `guard`, if set, makes an arm wait until its next motion is clear
    of the others."""

    def __init__(self, model, data, arm: str, gripper: str | None, rng: np.random.Generator, noise: Noise = Noise(),
                 close: Noise | None = CLOSE_LOOK, know_halves: bool = False, planner: Planner | None = None):
        self.m, self.d, self.arm, self.rng = model, data, arm, rng
        self.noise, self.close_noise = noise, close
        self.looks = self.looked = 0        # close looks that saw the item, and all tried
        self.drift = np.zeros(2)            # error of a position known from memory, world frame
        self.names = [f"{arm}_{j}" for j in design.JOINTS]
        self.act = np.array([model.actuator(n).id for n in self.names])
        self.dof = np.array([model.joint(n).dofadr[0] for n in self.names])
        self.kp = model.actuator_gainprm[self.act, 0]
        self.jac = np.zeros((3, model.nv))
        self.roll = model.body(f"{arm}_roll").id
        self.hold_tool(gripper)
        self.q = data.ctrl[self.act].copy()
        self.planner = planner or Planner(model, know_halves)
        self.guard = None                     # a guard.Guard, when several arms share the space
        self.held = None                      # (gripper kind, length, width) of the item in the hand
        self.grounded = False                 # hand is near the ground, so the rover must not drive

    @property
    def hand(self) -> float:
        """Wrist axis to fingertips [m]."""
        return design.ROLL_X + design.FACE_X + (self.tool.gripper.tip if self.tool else 0)

    def hold_tool(self, gripper: str | None) -> None:
        self.tool = TOOLS[gripper] if gripper else None
        base = self.m.body(f"{gripper}_base") if gripper else None
        # A swappable gripper is a separate body, so its weight is missing from the arm's own bias forces.
        self.load = base.id if gripper and base.parentid[0] == 0 else None
        self.jaw = self.m.actuator(self.tool.gripper.jaw).id if gripper else None

    @property
    def bin(self) -> str:
        return design.bin_for(ARMS[self.arm], self.tool.gripper)

    def target(self, name: str, item) -> None:
        self.body, self.item = name, item
        self.item_dofs = self.m.joint(f"{name}_free").dofadr[0] + np.arange(6)

    def item_pose(self):
        b = self.d.body(self.body)
        return self.item.pose(b.xpos, b.xmat)

    def apply(self) -> None:
        """Joint targets plus gravity feed-forward, standing in for the servos' integral term."""
        tau = (self.d.qfrc_bias - self.d.qfrc_passive)[self.dof]
        if self.load is not None:
            mujoco.mj_jac(self.m, self.d, self.jac, None, self.d.subtree_com[self.load], self.roll)
            tau = tau + self.jac[2, self.dof] * self.m.body_subtreemass[self.load] * 9.81
        self.d.ctrl[self.act] = self.q + tau / self.kp

    # --- shared space -----------------------------------------------------------
    def claim(self, *poses: dict[str, float], patience: float = 30.0):
        """Wait until the path from here through the poses is clear of the other arms, and reserve it."""
        if self.guard:
            path = [self.q.copy()]
            for p in poses:
                path.append(np.array([p.get(n, q) for n, q in zip(self.names, path[-1])]))
            yield from self.guard.claim(self, path, patience)

    def release(self) -> None:
        if self.guard:
            self.guard.place(self)

    def aside(self) -> dict[str, float]:
        return {f"{self.arm}_{k}": v for k, v in aside(self.arm).items()} if isinstance(design.ASIDE[self.arm], dict) \
            else self._transit(design.ASIDE[self.arm])

    def settle(self):
        """Go up, turn aside and give the reserved space back. _pick_path has reserved the way."""
        yield from self.move(self._transit(self.q[0]))
        yield from self.move(self.aside())
        self.release()

    # --- motion ---------------------------------------------------------------
    def hold(self, seconds: float):
        for _ in range(int(seconds / self.m.opt.timestep)):
            yield

    def move(self, target: dict[str, float], speed: float = 1.8):
        """Joint-space move with a smooth profile; speed is the mean of the fastest joint [rad/s]."""
        q0, q1 = self.q.copy(), np.array([target.get(n, q) for n, q in zip(self.names, self.q)])
        n = max(int(np.abs(q1 - q0).max() / speed / self.m.opt.timestep), 50)
        for s in np.linspace(0, 1, n):
            self.q = q0 + (q1 - q0) * s * s * (3 - 2 * s)
            yield

    def slide(self, g: Grasp, start: float, end: float, speed: float):
        """Straight line along the approach axis, from standoff `start` to `end`."""
        n = max(int(abs(end - start) / speed / self.m.opt.timestep), 1)
        for back in np.linspace(start, end, n):
            try:
                q = joints(g, back)
            except ik.Unreachable:                # the edge of reach can cut across the line: wait there
                yield
                continue
            self.q = np.array([q[k] for k in self.names])
            yield

    def _grip_inertia(self, on: bool):
        """MuJoCo contact stiffness scales with the lighter body's mass, so a 0.4 g butt would be squeezed
        flat. Extra inertia (not weight) while gripped gives roughly 2.5 N/mm, about that of a soft filter."""
        m = max(.010 - self.item.mass, 0) if on else 0.0
        self.m.dof_armature[self.item_dofs] = [m] * 3 + [m * 1e-5] * 3

    # --- perception stand-in --------------------------------------------------
    def perceive(self, noise: Noise):
        """Noisy item base point and heading, in world and in base_link."""
        pos, yaw = self.item_pose()
        pos = pos + self.rng.normal(0, [noise.xy, noise.xy, noise.z])
        pos[:2] += self.drift
        yaw += self.rng.normal(0, noise.yaw)
        base = self.d.body("base_link")
        R = base.xmat.reshape(3, 3)
        bottom = pos - [0, 0, self.item.height / 2]
        return pos, yaw, R.T @ (bottom - base.xpos), yaw - np.arctan2(R[1, 0], R[0, 0])

    # --- grasping -------------------------------------------------------------
    def close(self, g: Grasp) -> None:
        """Close the jaws, backing the hand off as curved tips swing out."""
        self._grip_inertia(True)
        cmd, rate = g.jaw, (.03 if self.tool.kind == "tweezer" else 1.2)
        joint = self.d.joint(self.tool.gripper.jaw)
        end = self.tool.gripper.close_cmd
        if self.tool.kind == "tweezer":                  # grip force = how far the blades are driven past the item
            end = max((g.span + self.rng.normal(0, self.noise.size)) / 2 - SQUEEZE, end)
        while cmd > end:
            cmd = max(cmd - rate * self.m.opt.timestep, end)
            self.d.ctrl[self.jaw] = cmd
            if self.tool.kind == "tines":
                q = joints(replace(g), 0.0, jaw=float(np.clip(joint.qpos[0], cmd, g.jaw)))
                self.q = np.array([q[k] for k in self.names])
            yield
        yield from self.hold(.25)

    def holding(self) -> bool:
        """Item still at the jaws after the lift. Stands in for a wrist-camera check: jaw position alone
        misses items caged by the tines and is fooled by jaws jammed against a curb."""
        return bool(np.linalg.norm(self.d.body(self.body).xpos - self.d.site(self.tool.site).xpos) < .06)

    def in_bin(self, body: str | None = None) -> bool:
        centre, size = BINS[self.bin]
        base = self.d.body("base_link")
        p = base.xmat.reshape(3, 3).T @ (self.d.body(body or self.body).xpos - base.xpos) - centre
        return bool(np.all(np.abs(p) < np.array(size) / 2 + [.005, .005, .03]))

    def _transit(self, turret: float) -> dict[str, float]:
        """Raised pose for turning between the ground and the bins."""
        a = ARMS[self.arm]
        if a.swaps:
            turret = a.side * max(a.side * turret, -INWARD)
        return {f"{self.arm}_{k}": v for k, v in design.TRANSIT[self.arm].items()} | {self.names[0]: turret}

    def parked(self) -> dict[str, float]:
        return {f"{self.arm}_{k}": v for k, v in rest(self.arm).items()}

    def deposit(self):
        arm, tool = ARMS[self.arm], self.tool
        tips = np.array(design.drop(arm, self.bin))
        over = ik.solve(arm, tips + [0, 0, tool.extension(tool.gripper.close_cmd)], tool=tool.gripper)
        raised = self._transit(over[self.names[0]])
        aside = self.aside()
        yield from self.move(self._transit(self.q[0]))
        try:                                              # straight to the bin if it is free, else wait out of the way
            yield from self.claim(raised, over, raised, aside, patience=-1.0)
        except Stuck:
            yield from self.settle()
            yield from self.claim(raised, over, raised, aside)
        yield from self.move(raised)
        yield from self.move(over)
        yield from self.hold(.1)
        self._grip_inertia(False)
        self.d.ctrl[self.jaw] = self.tool.gripper.open_cmd
        yield from self.hold(.6)
        self.held = None
        yield from self.move(raised)
        yield from self.move(aside)
        self.release()

    def _pick_path(self, *touch: dict[str, float]) -> list[dict[str, float]]:
        """Up, round to the item, through the given poses, up again and aside."""
        raised = self._transit(touch[-1][self.names[0]])
        return [self._transit(self.q[0]), raised, *touch, raised, self.aside()]

    def _rough(self, pos_b) -> list[dict[str, float]]:
        """Poses above and at the item, before the grasp is planned."""
        arm, out = ARMS[self.arm], []
        yaw = np.arctan2(pos_b[1] - arm.mount[1], pos_b[0] - arm.mount[0])
        for p in np.radians((90, 75, 60)):
            d = np.array([np.cos(yaw) * np.cos(p), np.sin(yaw) * np.cos(p), -np.sin(p)])
            try:
                return [ik.solve(arm, pos_b - d * back, p, 0.0, self.tool.gripper) for back in (STANDOFF, 0.0)]
            except ik.Unreachable:
                continue
        return out

    def look_closer(self, seen) -> bool:
        """Point the wrist camera at the item from a pose planned to have a clear view. True if it is seen."""
        pos_w, yaw_w, pos_b, _ = seen
        q = self.planner.find_view(self.d, self.arm, self.tool, pos_b, self.item, pos_w, yaw_w, self.body)
        if q is None:
            return False
        yield from self.claim(*self._pick_path(q, *self._rough(pos_b)))
        yield from self._raise_and_turn(q[self.names[0]])
        yield from self.move(q)
        yield from self.hold(.3)
        self.looked += 1
        ok = camera_sees(self.m, self.d, f"{self.arm}_cam", self.item, self.body)
        self.looks += ok
        return ok

    def _raise_and_turn(self, turret: float):
        yield from self.move(self._transit(self.q[0]))
        yield from self.move(self._transit(turret))

    def attempt(self):
        """Generator: look, plan, grasp and lift. Returns held, missed, blocked or unreachable."""
        self.grounded = True
        try:
            return (yield from self._attempt())
        finally:
            self.grounded = False

    def _attempt(self):
        self._grip_inertia(False)
        seen = self.perceive(self.noise)
        looked = bool(self.close_noise and (self.tool.kind == "tweezer" or self.drift.any())
                      and (yield from self.look_closer(seen)))
        if looked:
            self.drift = np.zeros(2)
            seen = self.perceive(self.close_noise)
        pos_w, yaw_w, pos_b, yaw_b = seen
        g = self.planner.plan(self.d, self.arm, self.tool, pos_b, yaw_b, self.item, pos_w, yaw_w, self.body)
        if g is None:
            return "unreachable"
        if g.cost > COLLISION_COST:
            return "blocked"
        # If only the exact grasp is in another arm's way, wait here a little and then give up.
        yield from self.claim(*self._pick_path(joints(g, STANDOFF), joints(g, 0.0)), patience=8.0 if looked else 30.0)
        if not looked:
            yield from self._raise_and_turn(joints(g, STANDOFF)[self.names[0]])
        self.d.ctrl[self.jaw] = g.jaw
        yield from self.move(joints(g, STANDOFF))
        yield from self.hold(.1)
        yield from self.slide(g, STANDOFF, HOVER, .15)
        g = yield from self.refine(g, pos_b, yaw_b)
        g = yield from self.land(g, pos_b, yaw_b)
        yield from self.close(g)
        jaw = self.d.joint(self.tool.gripper.jaw).qpos[0] if self.tool.kind == "tines" else g.jaw
        g = replace(g, jaw=float(jaw))
        yield from self._lift(g)
        yield from self.hold(.1)
        if not self.holding():
            return "missed"
        self.held = self.tool.kind, self.item.length, max(self.item.width, self.item.height)
        return "held"

    def refine(self, g: Grasp, pos_b, yaw_b: float):
        """Correct the aim just above the item. Nothing here; see real_arm.py."""
        return g
        yield

    def land(self, g: Grasp, pos_b, yaw_b: float):
        yield from self.slide(g, HOVER, 0.0, .04)
        yield from self.hold(.15)
        return g

    def _lift(self, g: Grasp):
        """Back out along the approach, as far as the wrist allows with the jaws as they now are."""
        for back in (STANDOFF, .10, .07, .04):
            try:
                joints(g, back)
            except ik.Unreachable:
                continue
            yield from self.slide(g, 0.0, back, .15)
            return

    # --- gripper change -------------------------------------------------------
    def _switch(self, gripper: str, place: str) -> None:
        """Hand a gripper from an arm to a rack slot, or back, by switching which weld holds it."""
        for i in range(self.m.neq):
            name = self.m.equality(i).name
            if name.startswith(f"weld_{gripper}__"):
                self.d.eq_active[i] = name == f"weld_{gripper}__{place}"

    def swap(self, new: str, racks: dict[str, str]):
        """Put the current gripper in its slot and latch on to another. racks: gripper -> its slot."""
        arm, old, raised = ARMS[self.arm], self.tool.name, self._transit
        put = analysis.swap_path(arm, racks[old], True)
        away = analysis.swap_path(arm, racks[old], False)[-2::-1]
        get = analysis.swap_path(arm, racks[new], False)
        back = analysis.swap_path(arm, racks[new], True)[-2::-1]
        for path, end in ((put, 0), (away, -1), (get, 0), (back, -1)):     # use our own raised pose
            path[end] = raised(path[end][self.names[0]]) | {self.names[4]: path[end][self.names[4]]}
        self.d.ctrl[self.jaw] = self.tool.gripper.close_cmd
        yield from self.settle()
        yield from self.claim(*put, *away, *get, *back)
        yield from self.trace(put[:-1])
        yield from self.hold(.2)
        self._switch(old, racks[old])
        yield from self.move(put[-1], speed=design.LATCH_TWIST / design.UNLATCH_TIME)
        self.hold_tool(None)
        yield from self.trace(away)
        yield from self.trace(get[:-1])
        yield from self.hold(.2)
        yield from self.move(get[-1], speed=design.LATCH_TWIST / design.LATCH_TIME)
        self._switch(new, self.arm)
        self.hold_tool(new)
        yield from self.trace(back)
        yield from self.settle()

    def trace(self, path: list[dict[str, float]], speed: float = .8):
        """First pose at normal speed, then straight through the closely spaced rest."""
        yield from self.move(path[0])
        yield from self.move(path[1])
        for p in path[2:]:
            q0, q1 = self.q.copy(), np.array([p[n] for n in self.names])
            for s in np.linspace(0, 1, max(int(np.abs(q1 - q0).max() / speed / self.m.opt.timestep), 2))[1:]:
                self.q = q0 + (q1 - q0) * s
                yield

    def collect(self, max_attempts: int = 3):
        """Generator: pick the current target and bin it. Returns a Result."""
        t0, grasped, reason, n = self.d.time, False, "missed", 0
        for n in range(1, max_attempts + 1):
            reason = yield from self.attempt()
            if reason == "held":
                grasped = True
                yield from self.deposit()
                if self.in_bin():
                    reason = "ok"
                    break
                reason = "dropped"
            elif reason in ("blocked", "unreachable") and self.noise.xy == 0:
                break
        return Result(reason == "ok", grasped, n, self.d.time - t0, reason)


class Picker(Arm):
    """A single arm working on a scene's target."""

    def __init__(self, scene: Scene, noise: Noise = Noise(), close: Noise | None = CLOSE_LOOK,
                 know_halves: bool = False, on_step: Callable | None = None):
        super().__init__(scene.model, scene.data, scene.arm, scene.gripper, np.random.default_rng([scene.seed, 77]),
                         noise, close, know_halves)
        self.target("target", scene.item)
        self.on_step = on_step

    def drive(self, gen):
        """Run a generator to its end, stepping the world. Returns its value."""
        while True:
            try:
                next(gen)
            except StopIteration as done:
                return done.value
            self.apply()
            mujoco.mj_step(self.m, self.d)
            if self.on_step:
                self.on_step(self.d)

    def run(self, max_attempts: int = 3) -> Result:
        return self.drive(self.collect(max_attempts))
