"""What the controller needs to know about each gripper of the arm thread's design."""
from __future__ import annotations

from dataclasses import dataclass
from math import cos, pi, radians, sin
from typing import Callable

from . import rake_hand
from .rover import design, grippers


@dataclass(frozen=True)
class Tool:
    gripper: grippers.Gripper
    extension: Callable[[float], float]   # command -> how far the tips reach past the grasp site [m]
    heading_offset: float                 # closing direction relative to the turret heading at roll 0
    press: float                          # how far below the item's base to command the tips [m]
    mates: tuple[str, ...]                # jaw joints that share the command

    @property
    def name(self) -> str:
        return self.gripper.name

    @property
    def kind(self) -> str:
        return self.gripper.kind

    @property
    def site(self) -> str:
        return f"{self.name}_grasp"

    def command(self, span: float) -> float:
        """Jaw command that leaves a clear span."""
        g = self.gripper
        lo, hi = g.close_cmd, g.open_cmd
        for _ in range(30):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if g.opening(mid) < span else (lo, mid)
        return hi


def _tool(g: grippers.Gripper) -> Tool:
    jaws = tuple(l.name for l in g.links if "_jaw_" in l.name)
    if g.name == "rake_v":
        return Tool(g, rake_hand.below, 0.0, -.004, jaws)
    if g.kind == "tines":                 # curved tines: the tips swing out as they close
        return Tool(g, lambda q: .063 + .125 * cos(q) - .004 * sin(q) + .003 - g.reach, 0.0, -.004, jaws)
    return Tool(g, lambda q: g.tip - g.reach, pi / 2, .003, jaws)


TOOLS = {n: _tool(g) for n, g in design.GRIPPERS.items()}
BINS = {name: (centre, size) for name, centre, size, _ in design.BINS}


def label(item) -> str:
    """The item's name in vision/INTERFACE.md."""
    return "cigarette_butt" if item.kind.startswith("butt") else item.kind


def kind_for(item) -> str:
    """tweezer or tines, by the arm thread's rule. Tines also take what the rule gives the flat gripper,
    which is not simulated."""
    return "tweezer" if grippers.choose(label(item), item.width, item.height) == "tweezer" else "tines"
