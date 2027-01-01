"""What every machine must agree on before the start: map origin, work area, blocks, drop points, rovers, radio profile."""
from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass, field
from functools import cached_property
from pathlib import Path

import numpy as np

A, E2 = 6378137.0, 6.69437999014e-3      # WGS84
DROP = 0xF000                            # area ids from here on are drop points, below are ground blocks


@dataclass(frozen=True)
class Profile:
    """Radio limits. Every rover in a mission uses the same one."""
    duty: float = 0.10                   # share of time one machine may transmit
    heartbeat: float = 5.0               # s
    lease: float = 45.0                  # s without a heartbeat until a rover's claims lapse: 9 heartbeats
    sf: int = 7                          # LoRa spreading factor
    bandwidth: float = 250e3             # Hz


PROFILES = {"duty10": Profile(), "duty1": Profile(0.01, 12.0, 108.0),
            "israel": Profile(0.01, 25.0, 225.0, 7, 125e3)}        # 915-917 MHz: 25 mW e.r.p., 1 %, at most 200 kHz wide


@dataclass(frozen=True)
class Mission:
    origin: tuple[float, float]                          # lat, lon of map (0, 0)
    size: tuple[float, float]                            # m, rectangle centred on the origin
    rovers: tuple[int, ...] = (1,)
    block: float = 10.0
    drops: tuple[tuple[float, float], ...] = ((0.0, 0.0),)
    turn: float = 0.0                                    # rad, x axis of the map, counter-clockwise from east
    profile: Profile = field(default_factory=Profile)

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self), indent=1))

    @classmethod
    def load(cls, path) -> Mission:
        d = json.loads(Path(path).read_text())
        d["profile"] = Profile(**d["profile"])
        return cls(**{k: tuple(map(tuple, v)) if k == "drops" else tuple(v) if isinstance(v, list) else v for k, v in d.items()})

    def __post_init__(self):
        if max(self.size) > 1300:
            raise ValueError("positions on the wire reach +-655 m")
        if len(self.centres) >= DROP:
            raise ValueError("too many blocks")

    @cached_property
    def tag(self) -> int:
        """Short hash sent in every frame, so that machines with different mission files ignore each other."""
        return int.from_bytes(hashlib.sha256(json.dumps(asdict(self), sort_keys=True).encode()).digest()[:2], "big")

    # blocks ------------------------------------------------------------------------------------
    @cached_property
    def grid(self) -> tuple[int, int]:
        return tuple(max(1, round(s / self.block)) for s in self.size)

    @cached_property
    def cell(self) -> np.ndarray:
        return np.array(self.size) / self.grid

    @cached_property
    def centres(self) -> np.ndarray:
        """Block centres in snake order, so that neighbours in the list touch on the ground."""
        nx, ny = self.grid
        ij = [(i, j if i % 2 == 0 else ny - 1 - j) for i in range(nx) for j in range(ny)]
        return (np.array(ij) + .5) * self.cell - np.array(self.size) / 2

    def block_at(self, xy) -> int | None:
        nx, ny = self.grid
        i, j = np.floor((np.asarray(xy) + np.array(self.size) / 2) / self.cell).astype(int)
        return int(i * ny + (j if i % 2 == 0 else ny - 1 - j)) if 0 <= i < nx and 0 <= j < ny else None

    def sector(self, rover: int) -> range:
        """The rover's own share of the blocks: where it starts, and all it relies on with no link."""
        k, n = self.rovers.index(rover), len(self.rovers)
        return range(len(self.centres) * k // n, len(self.centres) * (k + 1) // n)

    # GPS ---------------------------------------------------------------------------------------
    @cached_property
    def _scale(self) -> np.ndarray:
        lat = np.radians(self.origin[0])
        w = 1 - E2 * np.sin(lat) ** 2
        return np.radians(1) * np.array([A / np.sqrt(w) * np.cos(lat), A * (1 - E2) / w ** 1.5])   # m per deg east, north

    @cached_property
    def _rot(self) -> np.ndarray:
        c, s = np.cos(self.turn), np.sin(self.turn)
        return np.array([[c, s], [-s, c]])

    def from_gps(self, lat, lon) -> np.ndarray:
        return self._rot @ (np.array([lon - self.origin[1], lat - self.origin[0]]) * self._scale)

    def to_gps(self, xy) -> tuple[float, float]:
        d = self._rot.T @ np.asarray(xy, float) / self._scale
        return float(self.origin[0] + d[1]), float(self.origin[1] + d[0])
