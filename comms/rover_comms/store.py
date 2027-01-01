"""Lasting facts from all machines. Copies become equal whatever the order, loss or repetition of messages."""
from __future__ import annotations

from .wire import Kind, Origin, Record, Records


class Store:
    def __init__(self):
        self.logs: dict[Origin, dict[tuple, Record]] = {}
        self.heads: dict[Origin, int] = {}

    def append(self, origin: Origin, record: Record):
        assert record.seq == self.heads.get(origin, 0) + 1
        self.logs.setdefault(origin, {})[record.key] = record
        self.heads[origin] = record.seq

    def merge(self, m: Records) -> list[Record]:
        """Returns the records that are new here."""
        log, head, new = self.logs.setdefault(m.origin, {}), self.heads.get(m.origin, 0), []
        for r in m.records:
            old = log.get(r.key)
            if r.seq > head and (old is None or old.seq < r.seq):
                log[r.key] = r
                new.append(r)
        if m.lo <= head < m.hi:
            self.heads[m.origin] = m.hi
        return new

    def since(self, origin: Origin, lo: int, limit: int) -> Records:
        todo = sorted((r for r in self.logs[origin].values() if lo < r.seq <= self.heads[origin]), key=lambda r: r.seq)
        hi = todo[limit - 1].seq if len(todo) > limit else self.heads[origin]
        return Records(origin, lo, hi, tuple(todo[:limit]))

    def __iter__(self):
        return (r for log in self.logs.values() for r in log.values())

    def done(self) -> set[int]:
        return {r.item for r in self if r.kind == Kind.DONE}

    def items(self) -> dict[tuple[Origin, int], Record]:
        """Litter that nobody has collected or looked for in vain."""
        gone = {(r.owner, r.item) for r in self if r.kind in (Kind.COLLECTED, Kind.NOT_FOUND)}
        return {(r.owner, r.item): r for r in self if r.kind == Kind.SEEN and (r.owner, r.item) not in gone}

    def avoid(self) -> list[Record]:
        gone = {(r.owner, r.item) for r in self if r.kind in (Kind.COLLECTED, Kind.NOT_FOUND)}
        return [r for r in self if r.kind == Kind.AVOID and (r.owner, r.item) not in gone]
