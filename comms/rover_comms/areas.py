"""Which block to sweep next, and when to queue for a drop point."""
from __future__ import annotations

import numpy as np

from .mission import DROP
from .node import Node

QUEUE = 45.0         # m of extra driving that one waiting rover is worth: 3 min at 0.25 m/s


def next_block(node: Node, xy, now: float, skip=()) -> int | None:
    """Claim and return the next block: own sector first, then help others, away from where they work."""
    m, me = node.mission, np.asarray(xy, float)
    done, own = node.store.done(), m.sector(node.me)
    others = [m.centres[a] for p in node.live(now).values() for a in p.claims if a < len(m.centres)]
    cost = {}
    for b, c in enumerate(m.centres):
        if b in done or b in skip or node.holder(b, now) not in (None, node.me):
            continue
        near = min((np.linalg.norm(c - o) for o in others), default=np.inf)
        cost[b] = np.linalg.norm(c - me) + (b not in own) * 1000 + (near < 1.5 * m.block) * 2 * m.block
    for b in sorted(cost, key=cost.get):
        if node.claim(b, now):
            return b
    return None


def drop_turn(node: Node, xy, now: float) -> tuple[int, bool]:
    """Queue at one drop point, chosen when first asked. Returns its index and whether it is this rover's turn."""
    held = [a for a in node.mine if a >= DROP]
    if not held:
        d = np.linalg.norm(np.array(node.mission.drops) - np.asarray(xy), axis=1)
        queue = [sum(DROP + k in p.claims for p in node.live(now).values()) for k in range(len(d))]
        held = [DROP + int(np.argmin(d + QUEUE * np.array(queue)))]
    return held[0] - DROP, node.claim(held[0], now)


def leave_drop(node: Node):
    for a in [a for a in node.mine if a >= DROP]:
        node.release(a)
