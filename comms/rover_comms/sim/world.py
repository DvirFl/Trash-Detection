"""Rovers sweep a park with the real network stack between them. Top view; perception and arms are simple rates."""
from __future__ import annotations

import random
from dataclasses import dataclass, field

import numpy as np

from ..areas import drop_turn, leave_drop, next_block
from ..mission import PROFILES, Mission
from ..node import Node
from ..security import new_keys
from ..wire import Mode, Status
from .channel import Channel, Trouble

SPEED, SEE, LANE = .25, .6, 1.1          # m/s (design lead), half width of the swept strip, lane spacing (m)
PICK, EMPTY, BIN = 7.5, 180.0, 95        # s per item (8 per min), s per emptying, items in a 30 L container (design lead)
DT = .5


@dataclass(frozen=True)
class Setup:
    rovers: int = 4
    size: tuple[float, float] = (60.0, 40.0)
    density: float = .3                  # items per m2
    patchy: bool = False                 # half of all litter lies in one quarter of the area
    block: float = 10.0
    sigma: float = .5                    # position error that the rovers report, one axis
    bias: float | None = None            # true error, if it differs from the reported one
    anchored: bool = False               # within a block, steer by odometry: the error changes only between blocks
    margin: float = 0.0                  # sweep this many sigmas beyond the block
    link: str = "radio"                  # radio | none
    fixed: bool = False                  # each rover does its own sector and stops
    trouble: Trouble = Trouble()
    dead: tuple[int, float] | None = None        # (rover, time) it disappears
    reboot: tuple[int, float] | None = None      # (rover, time) its network node restarts with an empty memory
    profile: str = "duty10"
    limit: float = 60000.0
    pick: float = PICK
    empty: float = EMPTY
    bin: int = BIN
    drops: int = 1                       # 1 or 2: below and above the area


@dataclass
class Rover:
    id: int
    node: Node
    xy: np.ndarray
    err: np.ndarray
    mode: str = "pick_block"
    block: int | None = None
    path: list = field(default_factory=list)
    until: float = 0.0
    load: int = 0
    drop: int = 0
    alive: bool = True
    resume: list = field(default_factory=list)
    path_started: bool = False           # has reached the block


@dataclass
class Result:
    covered: float                       # s until every block has been finished once
    ended: float                         # s until every living rover has nothing left to do
    collected: float
    swept: int                           # finished sweeps, repeats included
    blocks: int
    clash: float                         # s during which two rovers worked in the same block
    clash_longest: float
    drop_clash: float                    # s during which two rovers emptied at one drop point
    wait: float                          # s spent queueing
    airtime: float                       # share of time the busiest rover transmits
    channel: float                       # share of time the channel is busy
    arrived: float                       # share of frames that reach a receiver
    worst_hour: float                    # the same over its busiest 60 min
    agreed: bool                         # all living rovers ended with the same facts


def lanes(centre, half, start) -> list[np.ndarray]:
    n = max(1, int(np.ceil(2 * half[0] / LANE - 1e-9)))
    xs = centre[0] + (np.arange(n) + .5) * 2 * half[0] / n - half[0]
    if abs(xs[-1] - start[0]) < abs(xs[0] - start[0]):
        xs = xs[::-1]
    ys = centre[1] - half[1], centre[1] + half[1]
    ys = ys if abs(ys[0] - start[1]) < abs(ys[1] - start[1]) else ys[::-1]
    return [np.array([x, y]) for i, x in enumerate(xs) for y in (ys if i % 2 == 0 else ys[::-1])]


def run(s: Setup, seed: int = 0) -> Result:
    rng = np.random.default_rng(seed)
    area = np.array(s.size)
    ids = tuple(range(1, s.rovers + 1))
    m = Mission((31.25, 34.79), s.size, ids, s.block, ((0.0, -area[1] / 2 - 2), (0.0, area[1] / 2 + 2))[:s.drops], profile=PROFILES[s.profile])
    keys, ch = new_keys(), Channel(seed, s.trouble, PROFILES[s.profile].sf, PROFILES[s.profile].bandwidth)
    items = rng.uniform(-area / 2, area / 2, (rng.poisson(s.density * area.prod()), 2))
    if s.patchy:
        half = rng.random(len(items)) < 1 / 3
        items[half, 0] = (items[half, 0] - area[0] / 2) / 4 - area[0] / 4       # from the left quarter border leftwards
    left = np.ones(len(items), bool)
    true_sigma = s.sigma if s.bias is None else s.bias

    def node(i, boot):
        return Node(i, boot, m, keys, random.Random(f"{seed}-{i}-{boot}"))

    rovers = []
    for i in ids:
        ch.join(i)
        rovers.append(Rover(i, node(i, 1), np.array([i * 1.5 - 3, -area[1] / 2 - 2.0]), rng.normal(0, true_sigma, 2)))
    done, swept, covered = set(), 0, np.inf
    clash, longest, current, drop_clash, wait = 0.0, 0.0, 0.0, 0.0, 0.0
    keep = np.exp(-DT / 600)                                       # position error wanders with a 10 min time constant

    def travel(r, target):                                         # target in the rover's own idea of the map
        d = target - (r.xy + r.err)
        n = np.linalg.norm(d)
        r.xy = r.xy + d * min(1, SPEED * DT / max(n, 1e-9))
        return n < SPEED * DT

    now = 0.0
    while now < s.limit:
        now += DT
        for r in rovers:
            if s.dead and r.id == s.dead[0] and now >= s.dead[1]:
                r.alive = False
            if s.reboot and r.id == s.reboot[0] and now - DT < s.reboot[1] <= now:
                r.node, r.block, r.path, r.path_started = node(r.id, 2), None, [], False
                r.mode = "pick_block"
        if s.link == "radio":
            for k in range(int(DT / .1)):
                t = now - DT + (k + 1) * .1
                for r in rovers:
                    for f in ch.poll(r.id, t):
                        if r.alive:
                            r.node.receive(f, t)
                    for f in r.node.tick(t) if r.alive else ():
                        ch.send(r.id, f, t)
                ch.step(t)
        for r in rovers:
            if not r.alive:
                continue
            if not (s.anchored and r.path_started):
                r.err = keep * r.err + np.sqrt(1 - keep ** 2) * rng.normal(0, true_sigma, 2)
            believed = r.xy + r.err
            if r.mode in ("sweep", "pick") and r.block not in r.node.mine:          # somebody else holds it after all
                r.mode, r.path, r.block, r.path_started = "pick_block", [], None, False
            if r.mode in ("pick_block", "idle"):
                skip = [b for b in range(len(m.centres)) if b not in m.sector(r.id)] if s.fixed else ()
                r.block = next_block(r.node, believed, now, skip)
                r.mode = "idle" if r.block is None else "sweep"
                if r.block is not None:
                    half = m.cell / 2 + s.margin * s.sigma
                    r.path = lanes(m.centres[r.block], half, believed)
            elif r.mode == "sweep":
                near = left & (np.abs(items - r.xy).max(1) < SEE)
                if near.any() and r.path_started:
                    left[np.flatnonzero(near)[0]] = False
                    r.load, r.mode, r.until = r.load + 1, "pick", now + s.pick
                elif travel(r, r.path[0]):
                    r.path_started = True
                    r.path.pop(0)
                    if not r.path:
                        r.node.finish(r.block)
                        swept += 1
                        done.add(r.block)
                        covered = now if len(done) == len(m.centres) and covered == np.inf else covered
                        r.mode, r.block, r.path_started = "pick_block", None, False
            elif r.mode == "pick" and now >= r.until:
                r.mode = "sweep"
                if r.load >= s.bin:
                    r.mode, r.resume = "to_drop", [believed.copy()]
            elif r.mode in ("to_drop", "queue"):
                r.drop, turn = drop_turn(r.node, believed, now)
                drop = np.array(m.drops[r.drop])
                wait += DT * (r.mode == "queue")
                # Stand aside 3 m away until it is this rover's turn. The drop point has a marker, so no position error there.
                aside = drop + np.array([3.0 * (r.id - 2.5), 3.0 * np.sign(drop[1])])
                at = travel(r, (drop if turn else aside) + r.err)
                r.mode = "queue" if at and not turn else "to_drop"
                if at and turn:
                    r.mode, r.until = "empty", now + s.empty
            elif r.mode == "empty" and now >= r.until:
                leave_drop(r.node)
                r.load = 0
                r.mode = "sweep" if r.block in r.node.mine else "pick_block"
                if r.mode == "sweep":
                    r.path.insert(0, r.resume[0])
            mode = {"pick": Mode.WORKING, "idle": Mode.IDLE, "queue": Mode.WAITING, "empty": Mode.EMPTYING}.get(r.mode, Mode.DRIVING)
            r.node.status = Status(tuple(r.xy + r.err), 0.0, s.sigma, mode, 1.0, r.load / s.bin, r.load >= s.bin)
        busy = [r.block for r in rovers if r.alive and r.mode in ("sweep", "pick") and r.path_started]
        if len(set(busy)) < len(busy):
            clash, current = clash + DT, current + DT
            longest = max(longest, current)
        else:
            current = 0.0
        at_drop = [r.drop for r in rovers if r.alive and r.mode == "empty"]
        drop_clash += DT * (len(set(at_drop)) < len(at_drop))
        if all(not r.alive or r.mode == "idle" for r in rovers) and not (s.dead and now < s.dead[1] + 400):
            break
    for r in rovers:                     # quiet time for the last facts to spread
        r.alive = r.alive and s.link == "radio"
    t = now
    while t < now + 120 and s.link == "radio":
        t += .1
        for r in rovers:
            for f in ch.poll(r.id, t):
                if r.alive:
                    r.node.receive(f, t)
            for f in r.node.tick(t) if r.alive else ():
                ch.send(r.id, f, t)
        ch.step(t)
    facts = [frozenset(r.node.store.done()) for r in rovers if r.alive]
    return Result(covered, now, 1 - left.mean(), swept, len(m.centres), clash, longest, drop_clash, wait,
                  max(ch.airtime.values()) / t, sum(ch.airtime.values()) / t, ch.delivered / max(ch.offered, 1), ch.worst_hour(),
                  len(set(facts)) <= 1)
