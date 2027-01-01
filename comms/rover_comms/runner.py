"""Keeps the node talking in the background, also while the arms work and the mission loop stands still."""
from __future__ import annotations

import threading
import time

from .frame import Alignment
from .links import Link
from .node import Node


class Comms:
    def __init__(self, node: Node, link: Link, align: Alignment | None = None):
        self.node, self.link, self.align, self.lock = node, link, align or Alignment(), threading.RLock()
        self._stop = threading.Event()

    def spin(self, now: float):
        with self.lock:
            for f in self.link.poll():
                self.node.receive(f, now)
            for f in self.node.tick(now):
                self.link.send(f)

    def start(self, hz: float = 10.0) -> Comms:
        def run():
            while not self._stop.wait(1 / hz):
                self.spin(time.monotonic())
        threading.Thread(target=run, daemon=True).start()
        return self

    def close(self):
        self._stop.set()
