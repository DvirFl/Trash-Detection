"""Share litter locations between machines. The transport is any object with publish() and poll()."""
from __future__ import annotations

from collections import defaultdict
from typing import Protocol

import numpy as np

from .garbage_map import GarbageMap
from .types import GarbageReport, ReportState

EARTH = 6378137.0


class Transport(Protocol):
    def publish(self, text: str) -> None: ...
    def poll(self) -> list[str]: ...


class MemoryBus:
    """In-process transport for tests and simulation."""

    def __init__(self):
        self.queues = defaultdict(list)

    def join(self, name: str) -> Transport:
        bus, _ = self, self.queues[name]

        class Port:
            def publish(self, text):
                for other, q in bus.queues.items():
                    if other != name:
                        q.append(text)

            def poll(self):
                out, bus.queues[name] = bus.queues[name], []
                return out
        return Port()


def wgs84_to_map(latlon, origin) -> tuple[float, float]:
    """East, north in metres from `origin`. Good to millimetres over a few hundred metres."""
    lat, lon = np.radians(latlon)
    lat0, lon0 = np.radians(origin)
    return float((lon - lon0) * np.cos(lat0) * EARTH), float((lat - lat0) * EARTH)


class Fleet:
    """Publishes this rover's map changes, merges others', and settles who collects what.

    Claims are leases: a rover that dies releases its items when the lease runs out.
    Two claims on one item go to the earlier one, then to the lower name, so all rovers agree.
    """

    def __init__(self, gmap: GarbageMap, port: Transport, origin=None, lease=120.0):
        self.map, self.port, self.origin, self.lease = gmap, port, origin, lease
        self.claims: dict[str, tuple[float, str]] = {}      # track id -> (stamp, rover)
        self.sent: dict[str, ReportState] = {}

    def _send(self, t, state, stamp):
        self.port.publish(GarbageReport(self.map.name, "rover", t.id, stamp, "map", tuple(t.xy.tolist()),
                                        tuple(map(tuple, t.cov.tolist())), t.label, t.probability, state).to_json())

    def sync(self, now: float):
        for text in self.port.poll():
            r = GarbageReport.from_json(text)
            if r.frame == "wgs84":
                if self.origin is None:
                    continue
                r = GarbageReport(**{**r.__dict__, "frame": "map", "position": wgs84_to_map(r.position, self.origin)})
            if r.state == ReportState.CLAIMED:
                t = self.map._match(np.array(r.position), np.array(r.cov), r.label)
                if t is None:
                    t = self.map.merge(GarbageReport(**{**r.__dict__, "state": ReportState.SEEN}))
                mine = self.claims.get(t.id)
                if mine is None or now - mine[0] > self.lease or (r.stamp, r.source_id) < mine:
                    self.claims[t.id] = (r.stamp, r.source_id)
            else:
                self.map.merge(r)
        for t in list(self.map.tracks.values()):
            own = not t.remote and (t.looks >= 2 or t.state == ReportState.COLLECTED)
            if own and t.state != ReportState.NOT_FOUND and self.sent.get(t.id) != t.state:
                self._send(t, t.state, now)
                self.sent[t.id] = t.state

    def free(self, t, now: float) -> bool:
        c = self.claims.get(t.id)
        return c is None or c[1] == self.map.name or now - c[0] > self.lease

    def claim(self, t, now: float) -> bool:
        if not self.free(t, now):
            return False
        if self.claims.get(t.id, (0, ""))[1] != self.map.name:
            self.claims[t.id] = (now, self.map.name)
            self._send(t, ReportState.CLAIMED, now)
        return True
