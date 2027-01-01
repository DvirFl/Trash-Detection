"""Binary messages, small enough for one LoRa frame. Little endian, positions in the mission map."""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from enum import IntEnum

import numpy as np

MAX_FRAME = 200          # bytes, with header and tag
STEP = 0.02              # m per position unit
NOWHERE = -32768
LABELS = ("other", "cigarette_butt", "bottle_cap", "can", "bottle", "cup", "wrapper", "stick", "carton", "bag", "glass_shard",
          "dog_poop")    # append only: the index is the code on the wire


class Type(IntEnum):
    HEARTBEAT = 1
    RECORDS = 2
    STOP = 3


class Kind(IntEnum):
    SEEN = 1             # litter somebody else should fetch
    COLLECTED = 2
    NOT_FOUND = 3
    DONE = 4             # ground block `item` is finished
    AVOID = 5            # do not drive over this spot


class Mode(IntEnum):
    IDLE = 0
    DRIVING = 1
    WORKING = 2
    WAITING = 3          # for a drop point
    EMPTYING = 4
    FAULT = 5
    STOPPED = 6


def label_code(name: str) -> int:
    return LABELS.index(name) if name in LABELS else 0


def label_name(code: int) -> str:
    return LABELS[code] if code < len(LABELS) else f"type_{code}"


def pack_sigma(m: float) -> int:
    return int(np.clip(np.ceil(16 * np.log2(max(m, .01) / .01) - 1e-6), 0, 255))     # 1 cm to 600 m, rounded up


def unpack_sigma(n: int) -> float:
    return .01 * 2 ** (n / 16)


def pack_xy(xy) -> tuple[int, int]:
    if xy is None:
        return NOWHERE, NOWHERE
    return tuple(int(v) for v in np.clip(np.round(np.asarray(xy) / STEP), -32767, 32767))


def unpack_xy(x, y) -> tuple[float, float] | None:
    return None if x == NOWHERE else (x * STEP, y * STEP)


Origin = tuple[int, int]                 # machine, low byte of its boot count: numbering starts again after a restart


@dataclass(frozen=True)
class Record:
    """One lasting fact. `item` belongs to the machine `owner` that first reported it, or is a block number."""
    seq: int
    kind: int
    owner: Origin
    item: int
    label: int = 0
    xy: tuple[float, float] | None = None
    sigma: float = .01                   # m, one axis, including the error of the sender's own position
    confidence: float = 1.0
    FORMAT = struct.Struct("<HBBBBHhhBB")

    def pack(self) -> bytes:
        return self.FORMAT.pack(self.seq, self.kind, self.label, *self.owner, self.item, *pack_xy(self.xy),
                                pack_sigma(self.sigma), round(self.confidence * 255))

    @classmethod
    def unpack(cls, b: bytes) -> Record:
        seq, kind, label, o0, o1, item, x, y, s, c = cls.FORMAT.unpack(b)
        return cls(seq, kind, (o0, o1), item, label, unpack_xy(x, y), unpack_sigma(s), c / 255)

    @property
    def key(self):
        """A newer record by the same machine with the same key replaces the older one."""
        return (self.kind == Kind.DONE, self.owner, self.item)


@dataclass(frozen=True)
class Status:
    xy: tuple[float, float] | None = None
    heading: float = 0.0
    sigma: float = 600.0
    mode: int = Mode.IDLE
    battery: float = 1.0                 # 0..1
    fill: float = 0.0                    # 0..1, the fullest container
    needs_emptying: bool = False


@dataclass(frozen=True)
class Heartbeat:
    status: Status
    clock: int = 0
    claims: dict[int, int] = field(default_factory=dict)          # area -> claim number, lower wins
    heads: dict[Origin, int] = field(default_factory=dict)        # "I have every record of this origin up to here"
    FORMAT = struct.Struct("<hhBBBBBHB")

    def pack(self) -> bytes:
        s = self.status
        out = self.FORMAT.pack(*pack_xy(s.xy), round(s.heading / (2 * np.pi) * 256) % 256, pack_sigma(s.sigma),
                               s.mode | 0x80 * s.needs_emptying, round(s.battery * 255), round(s.fill * 255),
                               self.clock, len(self.claims))
        return out + b"".join(struct.pack("<HH", a, n) for a, n in self.claims.items()) \
            + b"".join(struct.pack("<BBH", *o, h) for o, h in self.heads.items())

    @classmethod
    def unpack(cls, b: bytes) -> Heartbeat:
        x, y, h, s, m, bat, fill, clock, n = cls.FORMAT.unpack_from(b)
        at = cls.FORMAT.size + 4 * n
        claims = dict(struct.iter_unpack("<HH", b[cls.FORMAT.size:at]))
        if len(claims) != n:
            raise ValueError("short heartbeat")
        heads = {(a, c): k for a, c, k in struct.iter_unpack("<BBH", b[at:])}
        return cls(Status(unpack_xy(x, y), h / 256 * 2 * np.pi, unpack_sigma(s), m & 0x7F, bat / 255, fill / 255, m > 127),
                   clock, claims, heads)


@dataclass(frozen=True)
class Records:
    """All records of `origin` that still matter with lo < seq <= hi. May come from any machine that has them."""
    origin: Origin
    lo: int
    hi: int
    records: tuple[Record, ...]
    FORMAT = struct.Struct("<BBHH")

    def pack(self) -> bytes:
        return self.FORMAT.pack(*self.origin, self.lo, self.hi) + b"".join(r.pack() for r in self.records)

    @classmethod
    def unpack(cls, b: bytes) -> Records:
        o0, o1, lo, hi = cls.FORMAT.unpack_from(b)
        n, body = Record.FORMAT.size, b[cls.FORMAT.size:]
        if len(body) % n:
            raise ValueError("bad record length")
        return cls((o0, o1), lo, hi, tuple(Record.unpack(body[i:i + n]) for i in range(0, len(body), n)))
