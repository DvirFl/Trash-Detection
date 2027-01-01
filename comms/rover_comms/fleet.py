"""Drop-in for rover_vision.fleet.Fleet: same sync, free and claim, on top of block claims.

`Fleet(gmap, comms)`. With no known position in the mission map, or no link, every item is free: the rover works alone.
"""
from __future__ import annotations

import numpy as np

from rover_vision.garbage_map import GarbageMap
from rover_vision.types import GarbageReport, ReportState

from .node import Node
from .runner import Comms
from .wire import Kind, label_code, label_name

MATCH = .3        # m: above this error a report can't be matched to a single item, so it stays a separate hint
IDLE = 120.0      # s without a claim call until blocks taken for single items are given back


class Fleet:
    def __init__(self, gmap: GarbageMap, comms: Comms):
        self.map, self.comms, self.node, self.align = gmap, comms, comms.node, comms.align
        self.refs: dict[tuple, str] = {}         # (owner, item) on the network -> track id
        self.hints: dict[str, tuple] = {}        # track id -> mission map position, for items only others have seen
        self.sent: set[tuple] = set()
        self.sweep: int | None = None            # the block being swept, set by whoever calls areas.next_block
        self.used = 0.0

    # claims ------------------------------------------------------------------------------------
    def _block(self, t) -> int | None:
        return self.node.mission.block_at(self.align.to_map(t.xy)) if self.align.ready else None

    def _reachable(self, t) -> bool:
        """Just across the border of a block of ours: both rovers may take it, since neither knows the border better."""
        m, p = self.node.mission, self.align.to_map(t.xy)
        margin = 2 * self.align.sigma(t.xy)
        return any(np.all(np.abs(p - m.centres[a]) <= m.cell / 2 + margin) for a in self.node.mine if a < len(m.centres))

    def free(self, t, now: float) -> bool:
        with self.comms.lock:
            b = self._block(t)
            return b is None or self.node.holder(b, now) in (None, self.node.me) or self._reachable(t)

    def claim(self, t, now: float) -> bool:
        with self.comms.lock:
            if not self.free(t, now):
                return False
            b, self.used = self._block(t), now
            if b is None or b in self.node.mine or self._reachable(t):
                return True
            self._give_back()
            return self.node.claim(b, now)

    def _give_back(self):
        for a in [a for a in self.node.mine if a < len(self.node.mission.centres) and a != self.sweep]:
            self.node.release(a)

    # items -------------------------------------------------------------------------------------
    def sync(self, now: float):
        if not self.align.ready:
            return
        with self.comms.lock:
            self._receive(now)
            self._send()
            if now - self.used > IDLE:
                self._give_back()

    def _receive(self, now):
        items = self.node.store.items()
        for key, r in items.items():
            if key[0] == self.node.origin or key in self.refs or r.xy is None:
                continue
            xy, s = self.align.to_odom(r.xy), float(np.hypot(r.sigma, self.align.sigma(self.align.to_odom(r.xy))))
            report = GarbageReport(str(key[0][0]), "drone" if key[0][0] >= 200 else "rover", str(key[1]), now, "map",
                                   tuple(xy), ((s * s, 0), (0, s * s)), label_name(r.label), r.confidence)
            if s < MATCH:
                t = self.map.merge(report)
            else:
                t = self.map._new(report.label, xy, report.cov)
                t.remote, t.last_seen = True, now
                t.sources.add((report.source_id, report.report_id))
            self.refs[key] = t.id
            if t.remote:
                self.hints[t.id] = r.xy
        for key, i in self.refs.items():                       # fetched or looked for in vain by someone else
            t = self.map.tracks.get(i)
            if t and t.open and t.remote and key not in items:
                t.state = ReportState.COLLECTED
        for i, xy in list(self.hints.items()):
            t = self.map.tracks.get(i)
            if t is None or not t.remote:
                del self.hints[i]
            else:
                t.xy = self.align.to_odom(xy)                  # follow improvements of the alignment

    def _send(self):
        ref_of = {i: k for k, i in self.refs.items()}
        for t in list(self.map.tracks.values()):
            key = ref_of.get(t.id)
            if t.state in (ReportState.COLLECTED, ReportState.NOT_FOUND):
                if key and key not in self.sent and (not t.remote or t.state == ReportState.NOT_FOUND):
                    self.sent.add(key)
                    kind = Kind.COLLECTED if t.state == ReportState.COLLECTED else Kind.NOT_FOUND
                    self.node.record(kind, key[1], key[0])
            elif key is None and t.open and not t.remote and t.looks >= 2 and self._block(t) is not None \
                    and self._block(t) not in self.node.mine:
                # Items in our own block are nobody else's business until we leave them behind.
                s = float(np.sqrt(np.linalg.eigvalsh(t.cov)[-1] + self.align.sigma(t.xy) ** 2))
                r = self.node.record(Kind.SEEN, label=label_code(t.label), xy=tuple(self.align.to_map(t.xy)), sigma=s,
                                     confidence=t.probability)
                self.refs[self.node.origin, r.item] = t.id

    # places to keep the wheels off -------------------------------------------------------------
    def report_avoid(self, xy, label: str = "dog_poop"):
        """`xy` in the rover's own map. Call once per spot."""
        if self.align.ready:
            with self.comms.lock:
                self.node.record(Kind.AVOID, label=label_code(label), xy=tuple(self.align.to_map(xy)), sigma=self.align.sigma(xy))

    def avoid(self) -> list[tuple[np.ndarray, float, str]]:
        """Others' spots as (xy in the rover's own map, error, label). Hints for the camera, not obstacles."""
        if not self.align.ready:
            return []
        with self.comms.lock:
            out = []
            for r in self.node.store.avoid():
                if r.xy is not None and r.owner != self.node.origin:
                    p = self.align.to_odom(r.xy)
                    out.append((p, float(np.hypot(r.sigma, self.align.sigma(p))), label_name(r.label)))
            return out
