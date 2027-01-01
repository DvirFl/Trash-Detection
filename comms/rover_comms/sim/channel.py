"""A shared LoRa channel: airtime, listen before talk, collisions, half duplex, and loss, delay and repeats on top."""
from __future__ import annotations

import heapq
import random
from dataclasses import dataclass
from itertools import count

from ..links import lora_airtime


@dataclass(frozen=True)
class Trouble:
    loss: float = 0.0                                    # per receiver and frame
    delay: float = 0.0                                   # s, uniform from 0 to this, so frames overtake each other
    repeat: float = 0.0                                  # chance that a frame arrives a second time, up to 20 s later
    cuts: tuple[tuple[float, float, frozenset], ...] = ()   # (from, until, machines cut off from all others)

    def cut(self, a, b, t) -> bool:
        return any(t0 <= t < t1 and (a in who) != (b in who) for t0, t1, who in self.cuts)


class Channel:
    def __init__(self, seed: int = 0, trouble: Trouble = Trouble(), sf: int = 7, bandwidth: float = 250e3):
        self.sf, self.bandwidth = sf, bandwidth
        self.sent: dict[int, list[tuple[float, float]]] = {}
        self.rng, self.trouble, self.n = random.Random(seed), trouble, count()
        self.waiting, self.air, self.past, self.inbox = [], [], [], {}
        self.airtime, self.frames, self.collided, self.offered, self.delivered = {}, 0, 0, 0, 0

    def join(self, name: int):
        self.inbox[name] = []
        self.airtime[name] = 0.0
        self.sent[name] = []

    def send(self, name: int, frame: bytes, now: float):
        heapq.heappush(self.waiting, (now + self.rng.uniform(0, .05), next(self.n), name, frame))

    def worst_hour(self) -> float:
        """Largest share of any 60 min window that one machine transmits."""
        worst = 0.0
        for log in self.sent.values():
            lo = total = 0
            for t, d in log:
                total += d
                while log[lo][0] < t + d - 3600:
                    total -= log[lo][1]
                    lo += 1
                worst = max(worst, total / 3600)
        return worst

    def poll(self, name: int, now: float) -> list[bytes]:
        box, out = self.inbox[name], []
        while box and box[0][0] <= now:
            out.append(heapq.heappop(box)[2])
        return out

    def step(self, now: float):
        """Settle everything that starts before `now`. A listener notices a frame only 10 ms after its start,
        so two machines can still start together."""
        while self.waiting and self.waiting[0][0] <= now:
            t, _, name, frame = heapq.heappop(self.waiting)
            busy = [e for s, e, who, _ in self.air if s + .01 <= t < e and not self.trouble.cut(who, name, t)]
            if busy:
                heapq.heappush(self.waiting, (max(busy) + self.rng.uniform(.005, .15), next(self.n), name, frame))
                continue
            d = lora_airtime(len(frame), self.sf, self.bandwidth)
            self.sent[name].append((t, d))
            self.airtime[name] += d
            self.frames += 1
            self.air.append((t, t + d, name, frame))
        for tx in [x for x in self.air if x[1] < now]:       # nothing that starts later can overlap it
            self._deliver(tx)
        self.past = [x for x in self.past if x[1] > now - 1]

    def _deliver(self, tx):
        s, e, name, frame = tx
        self.air.remove(tx)
        overlap = [o for o in self.air + self.past if o[0] < e and o[1] > s]
        self.past.append(tx)
        for other, box in self.inbox.items():
            if other == name or self.trouble.cut(name, other, s):
                continue
            self.offered += 1
            if any(o[2] == other or not self.trouble.cut(o[2], other, s) for o in overlap):
                self.collided += 1
                continue
            if self.rng.random() < self.trouble.loss:
                continue
            self.delivered += 1
            heapq.heappush(box, (e + self.rng.uniform(0, self.trouble.delay), next(self.n), frame))
            if self.rng.random() < self.trouble.repeat:
                heapq.heappush(box, (e + self.rng.uniform(0, 20), next(self.n), frame))
