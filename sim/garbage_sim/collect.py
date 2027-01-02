"""Whole collection runs in physics: the rover sweeps an area in lanes and its arms share the litter."""
from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

from .control import CLOSE_LOOK, Arm, Noise
from .dispatch import ACCEL, LOOK, SPEED, Dispatcher, Lanes, last_lane
from .field import Field
from .guard import Guard, Stuck, sweep
from .planner import ARMS
from .quick import LEAD, ahead, safe_drive, seen
from .rover import design, drive_command
from .tools import BINS, kind_for

W, T = "tweezer", "tines"
RACKS = {"tweezer_fl": "slot_1", "tines_fl": "slot_2", "tweezer_fr": "slot_4", "tines_fr": "slot_3",
         "tweezer_rl": "slot_5", "tines_rl": "slot_1", "tweezer_rr": "slot_6", "tines_rr": "slot_4"}
DRIFT = .02                  # position error per metre driven since the mast camera last saw an item
MEMORY = 3.0                 # m driven after which an item must be seen again before a grab
SPIN = .5                    # rad/s when turning on the spot


@dataclass(frozen=True)
class Setup:
    """passes: gripper kind per arm for each sweep over the area. patience: see dispatch.Dispatcher."""
    passes: tuple[dict[str, str], ...]
    patience: int = 1
    scan: bool = False        # drive all lanes once before the first pick
    roam: bool = False        # free stops instead of lanes
    change: bool = False      # the planner may change grippers between stops
    lanes: Lanes = Lanes(2, .55)

    @property
    def arms(self) -> list[str]:
        return list(self.passes[0])

    @property
    def loadout(self) -> dict[str, str]:
        on = {f"{k}_{a}": a for a, k in self.passes[0].items()}
        for p in self.passes[1:]:
            on |= {f"{k}_{a}": RACKS[f"{k}_{a}"] for a, k in p.items() if f"{k}_{a}" not in on}
        if self.change:
            on |= {f"{k}_{a}": RACKS[f"{k}_{a}"] for a in self.arms for k in (W, T) if f"{k}_{a}" not in on}
        return on


LANES = Lanes(3, .6)                                      # for areas 3.6 m wide; the best of each crew in quick.py
SETUPS = {
    "two_passes": Setup(({"fl": T, "fr": T}, {"fl": W, "fr": W}), lanes=LANES),
    "four_passes": Setup((dict.fromkeys(ARMS, T), dict.fromkeys(ARMS, W)), lanes=LANES),
    "four_mixed": Setup(({"fl": W, "fr": T, "rl": T, "rr": W},), lanes=Lanes(4, .3)),
    "two_tweezers": Setup(({"fl": W, "fr": W},), lanes=LANES),
    "four_tweezers": Setup((dict.fromkeys(ARMS, W),), lanes=LANES, scan=True),
    # Stops anywhere and at any heading, chosen by the vision thread's planner. See roam.py.
    "two_roam": Setup(({"fl": W, "fr": T},), lanes=LANES, scan=True, roam=True, change=True),
    "four_roam": Setup(({"fl": W, "fr": W, "rl": T, "rr": T},), lanes=LANES, scan=True, roam=True, change=True),
}


@dataclass
class Report:
    items: int
    binned: int
    time: float                 # s, until the last arm is done
    driving: float              # s, along lanes
    turning: float              # s, between lanes and passes
    stops: int
    swapping: float             # s changing grippers
    litres: float               # outer volume of the binned items
    busy: dict[str, float]      # share of the time each arm was on a job and not waiting
    waiting: dict[str, float]   # s each arm waited for space
    blocked: dict[str, float]   # "waiting arm<arm in the way" -> s
    collected: dict[str, int]
    looks: tuple[int, int]      # wrist looks that found an item known from memory, and all such looks
    at_bin: float               # s of the waiting that was for room at a container
    stuck: int
    touches: int                # physics steps with two arms in contact
    bumps: int                  # physics steps with an arm pressing on the rover
    left: dict[str, str] = field(default_factory=dict)

    @property
    def per_minute(self) -> float:
        return 60 * self.binned / self.time


def volume(item) -> float:
    """Litres, as a box or a lying cylinder."""
    return 1000 * item.length * item.width * item.height * (np.pi / 4 if item.kind in ("can", "bottle", "cup") else 1)


class Crew:
    def __init__(self, f: Field, setup: Setup, noise: Noise = Noise(), close: Noise | None = CLOSE_LOOK, tries: int = 3,
                 on_step=None):
        self.f, self.m, self.d, self.setup = f, f.model, f.data, setup
        self.tries, self.on_step, self.dt = tries, on_step, f.model.opt.timestep
        self.guard = Guard(self.dt)
        self.rng = np.random.default_rng([f.seed, 78])
        self.arms: dict[str, Arm] = {}
        for a, kind in setup.passes[0].items():
            arm = Arm(self.m, self.d, a, f"{kind}_{a}", np.random.default_rng([f.seed, 77, list(ARMS).index(a)]), noise, close)
            arm.guard = self.guard
            self.guard.place(arm)
            self.arms[a] = arm
        self.names = list(f.items)
        self.kinds = np.array([kind_for(i) for i in f.items.values()])
        n = len(self.names)
        self.open, self.known = np.ones(n, bool), np.zeros(n, bool)
        self.fresh = np.zeros(n, bool)                    # seen from this lane
        self.taken, self.fails = np.zeros(n, bool), np.zeros(n, int)
        self.since = np.zeros(n)                          # m driven since the mast camera last saw each item
        self.jobs: dict[str, object] = {}
        self.barred: set[tuple[str, int]] = set()
        self.failure: dict[int, str] = {}
        self.binned: list[int] = []
        self.count = {a: 0 for a in self.arms}
        self.work = {a: 0.0 for a in self.arms}
        self.stuck = self.touches = self.bumps = self.stops = 0
        self.driving = self.turning = self.swapping = self.at_bin = 0.0
        self.memory = [0, 0]
        self.fetching = False
        self.carrying: dict[str, np.ndarray] = {}
        self.ready_at = 0.0
        self.lane, self.lane_x = (0.0, 0.0), 0.0          # y and heading of the lane, and x of its origin
        self._owners()

    # --- bookkeeping ------------------------------------------------------------------
    def _owners(self) -> None:
        """Group of each geom: arms 0.., the rover itself -1, everything else -2."""
        on = {t.tool.name: a for a, t in self.arms.items() if t.tool}
        names, group = list(ARMS), []
        for b in range(self.m.nbody):
            n = self.m.body(b).name
            arm = next((a for a in names if n.startswith(a + "_")), None) or next(
                (on.get(g, "rover") for g in self.setup.loadout if n.startswith(g + "_")), None)
            group.append(names.index(arm) if arm in names else -2 if n == "world" or n.startswith("item") else -1)
        self.group = np.array(group)[self.m.geom_bodyid]

    def _watch(self) -> None:
        for a, arm in self.arms.items():                  # a held item counts as part of the arm
            if (arm.held is not None) != (a in self.carrying):
                if arm.held is not None:
                    self.carrying[a] = self.m.geom_bodyid == self.m.body(arm.body).id
                    self.group[self.carrying[a]] = list(ARMS).index(a)
                else:
                    self.group[self.carrying.pop(a)] = -2
        g = self.group[self.d.contact.geom]
        if len(g):
            deep = self.d.contact.dist < -1e-4
            self.touches += bool(np.any(deep & (g.min(1) >= 0) & (g[:, 0] != g[:, 1])))
            self.bumps += bool(np.any(deep & (g.min(1) == -1) & (g.max(1) >= 0))) and not self.fetching and not self.carrying

    def base(self):
        b = self.d.body("base_link")
        return b.xpos.copy(), b.xmat.reshape(3, 3).copy()

    def heading(self) -> float:
        _, R = self.base()
        return float(np.arctan2(R[1, 0], R[0, 0]))

    def local(self) -> np.ndarray:
        """Footprint centres of all items on the ground plane, in base_link."""
        p, R = self.base()
        pos = np.array([i.pose(self.d.body(n).xpos, self.d.body(n).xmat)[0] for n, i in self.f.items.items()])
        return ((pos - p) @ R)[:, :2]

    def _in_bin(self, i: int) -> bool:
        p, R = self.base()
        q = R.T @ (self.d.body(self.names[i]).xpos - p)
        return any(np.all(np.abs(q - c) < np.array(size) / 2 + [.01, .01, .05]) for c, size in BINS.values())

    def _empty(self, i: int) -> None:
        """Take a binned item out of the bin, far away from the work. The time for it is added in the analysis."""
        j = self.d.joint(f"{self.names[i]}_free")
        j.qpos[:3] = -6 - .3 * (len(self.binned) % 10), self.f.size[1] / 2 + 5 + .3 * (len(self.binned) // 10), .06
        j.qvel[:] = 0
        self.binned.append(i)

    # --- jobs ---------------------------------------------------------------------------
    def _free_to_start(self, arm: Arm, xy) -> bool:
        poses = arm._rough(np.array([*xy, -design.BASE_Z]))
        if not poses:
            return False
        cloud = sweep(arm.arm, [np.array([p[k] for k in arm.names]) for p in poses], arm.hand)
        return not self.guard.blockers(arm.arm, cloud)

    def _job(self, arm: Arm, i: int):
        arm.target(self.names[i], self.f.items[self.names[i]])
        memory = self.since[i] > .05
        arm.drift = self.rng.normal(0, DRIFT * self.since[i], 2) if memory else np.zeros(2)
        before = arm.looks, arm.looked
        try:
            reason = yield from arm.attempt()
            if memory:
                self.memory[0] += arm.looks - before[0]
                self.memory[1] += arm.looked - before[1]
            if reason == "held":
                w = self.guard.waited[arm.arm]
                yield from arm.deposit()
                self.at_bin += self.guard.waited[arm.arm] - w
                if self._in_bin(i):
                    self.open[i] = False
                    self.count[arm.arm] += 1
                    self._empty(i)
                    return
                reason = "dropped"
        except Stuck as e:
            self.stuck += 1
            reason = f"stuck: {e}"
            self.barred.add((arm.arm, i))                 # not with this arm from here
        finally:
            self.taken[i] = False
        self.failure[i] = reason
        self.fails[i] += 1
        self.open[i] &= self.fails[i] < self.tries
        yield from arm.settle()

    def _park(self, arm: Arm):
        carry = arm.parked()
        try:
            yield from arm.claim(arm._transit(arm.q[0]), arm._transit(carry[arm.names[0]]), carry, patience=2.0)
            yield from arm._raise_and_turn(carry[arm.names[0]])
            yield from arm.move(carry)
            arm.release()
        except Stuck:
            pass

    def _parked(self, arm: Arm) -> bool:
        return np.allclose(arm.q, [arm.parked()[k] for k in arm.names], atol=1e-3)

    def _assign(self, disp: Dispatcher, v, free: np.ndarray, must: np.ndarray, go: float | None) -> None:
        """Give idle arms work here. Once the rover should go on, idle arms only fold up."""
        for a, arm in self.arms.items():
            if a in self.jobs:
                continue
            options = free & self.open & ~self.taken & np.array([(a, k) not in self.barred for k in range(len(self.names))])
            i = None
            while go == 0 and (k := disp.choose(v, a, options, must)) is not None:
                if self._free_to_start(arm, v.xy[k]):
                    i = k
                    break
                options = options & (np.arange(len(options)) != k)
            if i is not None:
                self.taken[i], arm.grounded = True, True
                self.jobs[a] = self._job(arm, i)
            elif not self._parked(arm):
                self.jobs[a] = self._park(arm)

    # --- driving ------------------------------------------------------------------------
    def _wheels(self, v: float, w: float) -> None:
        for name, u in drive_command(v, w).items():
            self.d.actuator(name).ctrl[0] = u

    def _along(self) -> tuple[float, float]:
        """Distance along the lane direction, and offset to its left."""
        p, (y0, h) = self.base()[0], self.lane
        c, s = np.cos(h), np.sin(h)
        x = p[0] - self.lane_x
        return x * c + (p[1] - y0) * s, -x * s + (p[1] - y0) * c

    def _advance(self, distance: float, until=None, back: bool = False) -> None:
        """Drive along the lane while arms that are up finish emptying their hands. until: called on the way, returns
        how far the rover may still go. back: drive in reverse."""
        way = -1 if back else 1
        x0, v, t0, marked = self._along()[0], 0.0, self.d.time, 0.0
        while (left := distance - way * (self._along()[0] - x0)) > .002 and self.d.time - t0 < 60:
            v = min(v + ACCEL * self.dt, SPEED, np.sqrt(2 * ACCEL * left) + .005)
            turn = (self.heading() - self.lane[1] + np.pi) % (2 * np.pi) - np.pi
            self._wheels(way * v, float(np.clip(-1.5 * turn - way * 2 * self._along()[1], -.3, .3)) if v > .02 else 0.0)
            self.step()
            if until and round(self.d.time / self.dt) % 100 == 0:
                done = way * (self._along()[0] - x0)
                self.since += done - marked
                marked = done
                distance = min(distance, done + max(until(), v * v / (2 * ACCEL) + .01))
        self._wheels(0, 0)
        self.since += way * (self._along()[0] - x0) - marked
        self.stops += 1
        self.barred.clear()
        self.driving += self.d.time - t0
        self.ready_at = self.d.time + LOOK

    def _spin_to(self, h: float) -> None:
        err = lambda: (h - self.heading() + np.pi) % (2 * np.pi) - np.pi  # noqa: E731
        sign, t0 = np.sign(err()), self.d.time
        while (e := err() * sign) > .01 and self.d.time - t0 < 30:
            cmd = drive_command(0, sign * min(SPIN, 1.5 * e + .05))
            for name, u in cmd.items():                   # steer first, then roll
                self.d.actuator(name).ctrl[0] = u if name.startswith("steer") or self.d.time - t0 > .8 else 0.0
            self.step()
        self._wheels(0, 0)
        for _ in range(int(.6 / self.dt)):
            self.step()

    def _go_to_lane(self, y: float, h: float) -> None:
        """Shift sideways to a lane and face along it. Arms must be idle."""
        self.lane_x = 0.0
        t0 = self.d.time
        if abs(dy := y - self.base()[0][1]) > .05:
            way = np.pi / 2 * np.sign(dy)
            self._spin_to(way)
            x, self.lane = self.base()[0][0], (0.0, way)
            self.lane = (self.base()[0][1], way)
            start = self._along()[0]
            # Follow the line x = const towards the new lane.
            t1, v = self.d.time, 0.0
            while (left := abs(y - self.base()[0][1])) > .004 and self.d.time - t1 < 40:
                v = min(v + ACCEL * self.dt, SPEED, np.sqrt(2 * ACCEL * left) + .005)
                turn = (self.heading() - way + np.pi) % (2 * np.pi) - np.pi
                off = (x - self.base()[0][0]) * np.sign(dy)
                self._wheels(v, float(np.clip(-1.5 * turn - 2 * off, -.3, .3)) if v > .02 else 0.0)
                self.step()
            self._wheels(0, 0)
        self.lane = (y, h)
        self._spin_to(h)
        self.since += .5                                  # turning also costs accuracy
        self.turning += self.d.time - t0
        self.ready_at = self.d.time + LOOK

    # --- main loop ----------------------------------------------------------------------
    def step(self) -> None:
        for a in list(self.jobs):
            w = self.guard.waited[a]
            try:
                next(self.jobs[a])
            except StopIteration:
                del self.jobs[a]
            self.work[a] += self.dt * (self.guard.waited[a] == w and self.arms[a].tool is not None
                                       and not self._is_parking(a))
        self.guard.resting = {a for a, arm in self.arms.items() if a not in self.jobs and self._parked(arm)}
        for arm in self.arms.values():
            arm.apply()
        mujoco.mj_step(self.m, self.d)
        self._watch()
        if self.on_step:
            self.on_step(self.d)

    def _is_parking(self, a: str) -> bool:
        job = self.jobs.get(a)
        return job is None or job.__name__ != "_job"

    def _look(self) -> np.ndarray:
        """Update what the mast camera has seen; returns item positions in base_link."""
        xy = self.local()
        now = seen(xy, self.kinds)
        self.known |= now
        self.fresh |= now
        self.since[now] = 0
        return xy

    def _spotted(self, disp: Dispatcher, must: np.ndarray, stop: bool) -> float:
        """How far the rover may go on, after another look. stop: halt at the first new item."""
        old = self.fresh.copy()
        xy = self._look()
        new = self.fresh & ~old & must & self.open
        return np.inf if not new.any() else 0.0 if stop else safe_drive(disp, xy, self.kinds, new)

    def _finish_jobs(self) -> None:
        while self.jobs or not all(self._parked(a) for a in self.arms.values()):
            for a, arm in self.arms.items():
                if a not in self.jobs and not self._parked(arm):
                    self.jobs[a] = self._park(arm)
            self.step()

    def _sweep_lane(self, disp: Dispatcher, mine: np.ndarray, must: np.ndarray, end: float) -> None:
        idle = 0.0
        self.fresh[:] = False
        while True:
            xy = self._look()
            fresh = self.fresh & (self.since < MEMORY)
            free = self.open & self.known & mine & ~self.taken & (fresh | ahead(xy, self.kinds))
            v = disp.view(xy, self.kinds)
            go = disp.go_on(v, free, must)
            if self.d.time >= self.ready_at:
                self._assign(disp, v, free & fresh, must, go)
            grounded = any(a.grounded for a in self.arms.values())
            if go != 0 and not grounded and self.d.time >= self.ready_at:
                here = self._along()[0]
                if go is None:
                    if here >= end:
                        return
                    self._advance(max(end - here, .05), lambda: self._spotted(disp, must, True))
                    continue
                self._advance(go, lambda: self._spotted(disp, must, False))
                continue
            if go == 0 and not self.jobs and self.d.time >= self.ready_at:
                idle += .02
                if idle > 1.0:                            # nobody can start: give the most urgent item up
                    i = min(np.flatnonzero(free & v.now.any(0)), key=lambda k: (not must[k], v.last[k]))
                    self.failure.setdefault(i, "no arm could start")
                    self.open[i] = False
                    idle = 0.0
            else:
                idle = 0.0
            for _ in range(round(.02 / self.dt)):
                self.step()

    def _change(self, kinds: dict[str, str]) -> None:
        t0, self.fetching = self.d.time, True
        for a, kind in kinds.items():
            if self.arms[a].tool.kind != kind:
                self.jobs[a] = self.arms[a].swap(f"{kind}_{a}", RACKS)
        while self.jobs:
            self.step()
        self.fetching = False
        self._owners()
        self._finish_jobs()
        self.swapping += self.d.time - t0

    def _rows(self) -> list[tuple[float, float]]:
        """Lanes in driving order, starting from the corner where the rover is."""
        rows, (x, y, _) = self.setup.lanes.rows(self.f.size[1]), self.base()[0]
        if y > 0:
            rows = [(-u, h) for u, h in rows]
        return [(u, np.pi - h) for u, h in rows] if x > self.f.size[0] / 2 + LEAD else rows

    def _scan(self) -> None:
        """Drive all lanes once without picking, to know where everything is."""
        self._finish_jobs()
        for y, h in self._rows():
            self._go_to_lane(y, h)
            self._advance(((self.f.size[0] + LEAD - .4) if h == 0 else -LEAD - .4) - self._along()[0],
                          lambda: (self._look(), np.inf)[1])

    def _collect(self, xy0: np.ndarray) -> None:
        """Sweep the area in lanes, once per entry of setup.passes."""
        L = self.f.size[0]
        for k, kinds in enumerate(self.setup.passes):
            if k:
                self._finish_jobs()
                self._change(kinds)
            disp = Dispatcher(kinds, self.setup.patience)
            rows = self._rows()
            mine = np.isin(self.kinds, list(kinds.values()))
            last = last_lane(kinds, rows, xy0[:, 1], self.kinds)
            for n, (y, h) in enumerate(rows):
                self._finish_jobs()
                self._go_to_lane(y, h)
                self._sweep_lane(disp, mine, last <= n, (L + 2 * LEAD) if h == 0 else 0.0)

    def run(self) -> Report:
        t0, (L, H) = self.d.time, self.f.size
        xy0 = np.array([i.pose(self.d.body(m).xpos, self.d.body(m).xmat)[0][:2] for m, i in self.f.items.items()])
        if self.setup.scan:
            self._scan()
        self._collect(xy0)
        self._finish_jobs()
        t = self.d.time - t0
        kinds = [self.f.items[n].kind for n in self.names]
        for i in np.flatnonzero(self.open):
            self.failure.setdefault(i, "not reached")
        done = set(self.binned)
        return Report(len(self.names), len(done), t, self.driving, self.turning, self.stops, self.swapping,
                      sum(volume(self.f.items[self.names[i]]) for i in done), {a: w / t for a, w in self.work.items()},
                      dict(self.guard.waited), {f"{a}<{b}": round(s, 1) for (a, b), s in self.guard.blocked.items()},
                      self.count, tuple(self.memory), self.at_bin, self.stuck, self.touches, self.bumps,
                      {self.names[i]: f"{kinds[i]}: {r}" for i, r in self.failure.items() if i not in done})
