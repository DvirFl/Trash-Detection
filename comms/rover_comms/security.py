"""Seals and opens frames: AES-128-CCM with an 8-byte tag, a key per role, and replay protection.

Frame: version+type 1, mission 2, sender 1, boot 2, counter 4 | encrypted body | tag 8.
The header is readable but authenticated. Sender, boot and counter make the nonce, so `boot` must never repeat for a key.
"""
from __future__ import annotations

import os
import secrets
import struct
from dataclasses import dataclass
from pathlib import Path

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESCCM

HEADER = struct.Struct("<BHBHI")
TAG = 8
OVERHEAD = HEADER.size + TAG
VERSION = 1
WINDOW = 64


def role(sender: int) -> str:
    return "rover" if 1 <= sender < 200 else "drone" if sender < 240 else "operator"


def new_keys() -> dict[str, bytes]:
    return {r: secrets.token_bytes(16) for r in ("rover", "drone", "operator")}


def next_boot(path) -> int:
    """Count starts on disk, before the first transmission."""
    path = Path(path)
    n = int(path.read_text()) + 1 if path.exists() else 1
    if n > 0xFFFF:
        raise RuntimeError("boot counter used up: make new keys and delete the counter")
    tmp = path.with_suffix(".tmp")
    with tmp.open("w") as f:
        f.write(str(n))
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    fd = os.open(path.parent, os.O_RDONLY)
    os.fsync(fd)
    os.close(fd)
    return n


@dataclass(frozen=True)
class Opened:
    type: int
    sender: int
    boot: int
    counter: int
    body: bytes


class Sealer:
    def __init__(self, me: int, boot: int, mission_tag: int, keys: dict[str, bytes]):
        self.me, self.boot, self.tag, self.counter = me, boot, mission_tag, 0
        self.ciphers = {r: AESCCM(k, tag_length=TAG) for r, k in keys.items()}
        self.seen: dict[int, tuple[int, int, int]] = {}            # sender -> boot, highest counter, bitmap
        self.rejected = {"mission": 0, "forged": 0, "replayed": 0}

    def seal(self, type_: int, body: bytes) -> bytes:
        self.counter += 1
        header = HEADER.pack(VERSION << 4 | type_, self.tag, self.me, self.boot, self.counter)
        return header + self.ciphers[role(self.me)].encrypt(self._nonce(self.me, self.boot, self.counter), body, header)

    @staticmethod
    def _nonce(sender, boot, counter) -> bytes:
        return struct.pack("<BHI6x", sender, boot, counter)

    def open(self, frame: bytes) -> Opened | None:
        """None for anything foreign, forged, or already received."""
        if len(frame) < OVERHEAD:
            return None
        header = frame[:HEADER.size]
        vt, tag, sender, boot, counter = HEADER.unpack(header)
        if vt >> 4 != VERSION or tag != self.tag or sender == self.me:
            self.rejected["mission"] += 1
            return None
        cipher = self.ciphers.get(role(sender))
        try:
            if cipher is None:
                raise InvalidTag
            body = cipher.decrypt(self._nonce(sender, boot, counter), frame[HEADER.size:], header)
        except InvalidTag:
            self.rejected["forged"] += 1
            return None
        b, top, bits = self.seen.get(sender, (-1, 0, 0))
        if boot > b:
            b, top, bits = boot, counter, 1
        elif boot < b or top - counter >= WINDOW or (counter <= top and bits >> (top - counter) & 1):
            self.rejected["replayed"] += 1
            return None
        elif counter > top:
            bits, top = (bits << min(counter - top, WINDOW) | 1) & (1 << WINDOW) - 1, counter
        else:
            bits |= 1 << (top - counter)
        self.seen[sender] = b, top, bits
        return Opened(vt & 15, sender, boot, counter, body)
