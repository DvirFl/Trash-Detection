"""Ways to move frames. A link has send(frame) and poll() -> frames; frames may be lost, late, repeated or reordered."""
from __future__ import annotations

import socket
from math import ceil
from typing import Protocol


class Link(Protocol):
    def send(self, frame: bytes) -> None: ...
    def poll(self) -> list[bytes]: ...


def lora_airtime(n: int, sf: int = 7, bw: float = 250e3, cr: int = 1, preamble: int = 8) -> float:
    """Seconds on air for n bytes (Semtech formula: explicit header, CRC on)."""
    symbol = 2 ** sf / bw
    return (preamble + 4.25 + 8 + max(ceil((8 * n - 4 * sf + 28 + 16) / (4 * sf)) * (cr + 4), 0)) * symbol


class UdpLink:
    """Broadcast on an IP network: Wi-Fi, Wi-Fi HaLow, or loopback for tests."""

    def __init__(self, port: int = 47800, address: str = "255.255.255.255", bind: str = ""):
        self.to = address, port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind((bind, port))
        self.sock.setblocking(False)

    def send(self, frame: bytes):
        try:
            self.sock.sendto(frame, self.to)
        except OSError:
            pass                       # no network: the rover carries on alone

    def poll(self) -> list[bytes]:
        out = []
        while len(out) < 100:
            try:
                out.append(self.sock.recv(2048))
            except OSError:
                break
        return out


class Both:
    """Several links at once. The replay check drops the second copy."""

    def __init__(self, *links: Link):
        self.links = links

    def send(self, frame: bytes):
        for k in self.links:
            k.send(frame)

    def poll(self) -> list[bytes]:
        return [f for k in self.links for f in k.poll()]
