"""One machine on the network. No threads, no clock, no radio: call `receive` and `tick`, and send what `tick` returns.

Claims are repeated in every heartbeat, so a lost message repairs itself and no acknowledgement is needed.
Times are this machine's own; no clock is ever compared with another machine's.
"""
from __future__ import annotations

import random
import struct
from dataclasses import dataclass, field
from typing import Callable

from .links import lora_airtime
from .mission import DROP, Mission
from .security import OVERHEAD, Sealer, role
from .store import Store
from .wire import MAX_FRAME, Heartbeat, Kind, Origin, Record, Records, Status, Type

PER_FRAME = (MAX_FRAME - OVERHEAD - Records.FORMAT.size) // Record.FORMAT.size
MAX_CLAIMS, MAX_HEADS = 4, 24
ALLOWED = {"rover": set(Kind), "drone": {Kind.SEEN, Kind.AVOID, Kind.NOT_FOUND}, "operator": {Kind.SEEN, Kind.AVOID}}


@dataclass
class Peer:
    status: Status
    claims: dict[int, int]
    heard: float
    counter: int
    boot: int
    heads: dict[Origin, int] = field(default_factory=dict)


class Node:
    def __init__(self, me: int, boot: int, mission: Mission, keys: dict[str, bytes], rng: random.Random | None = None,
                 airtime: Callable[[int], float] | None = None, on_record: Callable[[Record, Origin], None] | None = None):
        self.me, self.mission, self.profile = me, mission, mission.profile
        self.sealer = Sealer(me, boot, mission.tag, keys)
        self.origin: Origin = (me, boot & 0xFF)
        self.rng, self.airtime, self.on_record = rng or random.Random(), airtime, on_record
        if airtime is None:
            self.airtime = lambda n: lora_airtime(n, self.profile.sf, self.profile.bandwidth)
        self.status, self.store = Status(), Store()
        self.peers: dict[int, Peer] = {}
        self.mine: dict[int, int] = {}           # area -> claim number
        self.clock = self.items = 0
        self.stopped = False                     # set by an operator's STOP, cleared only on the rover itself
        self.beats: list[float] = [0.0]          # times of the next heartbeats
        self.due: dict[Origin, float] = {}       # when to help a peer that lacks records
        self.tokens, self.last = 1.0, None       # seconds of airtime saved up

    # facts -------------------------------------------------------------------------------------
    def record(self, kind: Kind, item: int | None = None, owner: Origin | None = None, **kw) -> Record:
        if item is None:
            self.items = item = self.items + 1
        r = Record(self.store.heads.get(self.origin, 0) + 1, kind, owner or self.origin, item, **kw)
        self.store.append(self.origin, r)
        return r

    def finish(self, block: int):
        if block not in self.store.done():
            self.record(Kind.DONE, block, (0, 0))
        self.release(block)

    # claims ------------------------------------------------------------------------------------
    def live(self, now: float) -> dict[int, Peer]:
        return {i: p for i, p in self.peers.items() if now - p.heard <= self.profile.lease}

    def holder(self, area: int, now: float) -> int | None:
        """Lowest (number, rover) wins, so every rover that heard the same claims names the same holder."""
        c = [(p.claims[area], i) for i, p in self.live(now).items() if area in p.claims]
        if area in self.mine:
            c.append((self.mine[area], self.me))
        return min(c)[1] if c else None

    def claim(self, area: int, now: float) -> bool:
        """True if the area is this rover's. At a taken drop point the claim stays as a place in the queue."""
        if area not in self.mine:
            if (area < DROP and self.holder(area, now) is not None) or len(self.mine) >= MAX_CLAIMS:
                return False
            self.clock = min(self.clock + 1, 0xFFFF)
            self.mine[area] = self.clock
            self._announce(now)
        return self.holder(area, now) == self.me

    def release(self, area: int):
        if self.mine.pop(area, None) is not None and self.last is not None:
            self._announce(self.last)

    def _announce(self, now):
        self.beats = sorted([now, now + self.rng.uniform(.5, 1.5), now + self.rng.uniform(2, 4)])

    # network -----------------------------------------------------------------------------------
    def receive(self, frame: bytes, now: float):
        m = self.sealer.open(frame)
        if m is None:
            return
        who = role(m.sender)
        try:
            if m.type == Type.HEARTBEAT and who == "rover":
                self._on_heartbeat(m, Heartbeat.unpack(m.body), now)
            elif m.type == Type.RECORDS:
                self._on_records(m, Records.unpack(m.body), who)
            elif m.type == Type.STOP and who == "operator":
                self.stopped = True
        except (struct.error, ValueError):
            pass                                 # authentic but from a newer version: ignore

    def _on_heartbeat(self, m, h: Heartbeat, now):
        old = self.peers.get(m.sender)
        if old and (old.boot, old.counter) > (m.boot, m.counter):
            return                               # overtaken by a newer heartbeat
        claims, origin = h.claims, (m.sender, m.boot & 0xFF)
        if old and old.boot == m.boot and h.heads.get(origin, 0) > self.store.heads.get(origin, 0):
            claims = {**old.claims, **claims}    # a claim is gone, but its "done" may still be on the way: wait for it
        self.peers[m.sender] = Peer(h.status, claims, now, m.counter, m.boot, h.heads)
        self.clock = max(self.clock, h.clock)
        for area in [a for a in self.mine if a < DROP and self.holder(a, now) != self.me]:
            self.release(area)

    def _on_records(self, m, msg: Records, who: str):
        if who != "rover" and msg.origin[0] != m.sender:
            return                               # only rovers pass on what others said
        allowed = ALLOWED[role(msg.origin[0])]
        if msg.origin == self.origin or any(r.kind in set(Kind) - allowed for r in msg.records):
            return
        for r in self.store.merge(msg):
            if self.on_record:
                self.on_record(r, msg.origin)
        for p in self.peers.values():            # they probably heard it too; their next heartbeat tells
            if msg.lo <= p.heads.get(msg.origin, 0) < msg.hi:
                p.heads[msg.origin] = msg.hi
        self.due.pop(msg.origin, None)

    def tick(self, now: float) -> list[bytes]:
        """Call at about 10 Hz, always, also while the arms work."""
        if self.last is not None:
            self.tokens = min(self.tokens + (now - self.last) * .9 * self.profile.duty, self.profile.duty * 300)   # within the limit in any hour
        self.last = now
        if self.beats[0] <= now:
            self.beats.pop(0)
            if not self.beats:
                self.beats = [now + self.profile.heartbeat * self.rng.uniform(.8, 1.2)]
            heads = sorted(self.store.heads.items(), key=lambda h: (h[0] != self.origin, self.rng.random()))[:MAX_HEADS]
            h = Heartbeat(self.status, self.clock, dict(self.mine), dict(heads))
            return self._send(Type.HEARTBEAT, h.pack())
        return self._help(now)

    def _help(self, now) -> list[bytes]:
        """Send records that a live peer lacks. The machine they come from goes first, others only if it stays silent."""
        peers = self.live(now)
        for o, head in self.store.heads.items():
            # Long head lists are sent in random parts: a missing entry then says nothing.
            low = min((p.heads.get(o, 0) for p in peers.values() if o in p.heads or len(p.heads) < MAX_HEADS), default=head)
            if low >= head:
                self.due.pop(o, None)
                continue
            wait = (0, .5) if o == self.origin else (3, 8) if o[0] in peers else (.5, 3)
            if now < self.due.setdefault(o, now + self.rng.uniform(*wait)):
                continue
            del self.due[o]
            msg = self.store.since(o, low, PER_FRAME)
            sent = self._send(Type.RECORDS, msg.pack(), reserve=.2)
            if sent:
                for p in peers.values():
                    if msg.lo <= p.heads.get(o, 0) < msg.hi:
                        p.heads[o] = msg.hi
            return sent
        return []

    def _send(self, type_, body, reserve=0.0) -> list[bytes]:
        cost = self.airtime(len(body) + OVERHEAD)
        if self.tokens < cost + reserve * min(1.0, self.profile.duty * 300):
            return []
        self.tokens -= cost
        return [self.sealer.seal(type_, body)]


class Scout:
    """Sends reports round and round, without listening. For the later drone: it needs no acknowledgement."""

    def __init__(self, me: int, boot: int, mission: Mission, keys: dict[str, bytes]):
        assert role(me) == "drone"
        self.sealer, self.origin, self.store, self.at = Sealer(me, boot, mission.tag, keys), (me, boot & 0xFF), Store(), 0

    def report(self, kind: Kind, label: int, xy, sigma: float, confidence: float = 1.0):
        n = self.store.heads.get(self.origin, 0) + 1
        self.store.append(self.origin, Record(n, kind, self.origin, n, label, tuple(xy), sigma, confidence))

    def next_frame(self) -> bytes | None:
        head = self.store.heads.get(self.origin, 0)
        if not head:
            return None
        msg = self.store.since(self.origin, self.at if self.at < head else 0, PER_FRAME)
        self.at = msg.hi
        return self.sealer.seal(Type.RECORDS, msg.pack())


def stop_frame(sealer: Sealer) -> bytes:
    """An extra only. The real stop is the operator's separate wireless link (requirement R5)."""
    return sealer.seal(Type.STOP, b"")
