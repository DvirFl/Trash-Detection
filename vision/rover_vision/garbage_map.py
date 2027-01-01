"""Persistent 2D map of litter in the map frame, fused over frames and machines."""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

from .types import GarbageReport, GraspTarget, Outcome, ReportState


def to_map(pose, xy) -> np.ndarray:
    """base_link -> map for pose = (x, y, heading)."""
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return np.asarray(xy) @ np.array([[c, s], [-s, c]]) + pose[:2]


def to_base(pose, xy) -> np.ndarray:
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return (np.asarray(xy) - pose[:2]) @ np.array([[c, -s], [s, c]])


@dataclass
class Track:
    id: str
    label: str
    xy: np.ndarray
    cov: np.ndarray
    odds: float = 0.0                # log odds that the item is real and still there
    looks: int = 0
    attempts: int = 0
    state: ReportState = ReportState.SEEN
    remote: bool = False             # only known from another machine so far
    last_seen: float = 0.0
    sources: set = field(default_factory=set)
    target: GraspTarget | None = None                # last sighting, and the rover pose it came from
    pose: np.ndarray | None = None
    votes: dict = field(default_factory=dict)        # label -> summed confidence

    def vote(self, label, weight):
        """The detector may call one item a wrapper in one frame and a bag in the next."""
        self.votes[label] = self.votes.get(label, 0.0) + weight
        self.label = max(self.votes, key=self.votes.get)

    @property
    def probability(self) -> float:
        return float(1 / (1 + np.exp(-self.odds)))

    @property
    def open(self) -> bool:
        return self.state == ReportState.SEEN


def recall(t: Track, pose, drift=0.02) -> GraspTarget:
    """The track as a grasp target from the rover's current pose, for items the camera no longer sees."""
    turn = pose[2] - t.pose[2]
    R = np.eye(3)
    R[:2, :2] = [[np.cos(turn), np.sin(turn)], [-np.sin(turn), np.cos(turn)]]
    moved = np.linalg.norm(np.asarray(pose[:2]) - t.pose[:2]) + 0.3 * abs(turn)
    cov = R @ np.array(t.target.cov) @ R.T + np.eye(3) * (drift * moved) ** 2
    return replace(t.target, position=(*map(float, to_base(pose, t.xy)), t.target.position[2]),
                   yaw=float((t.target.yaw - turn + np.pi / 2) % np.pi - np.pi / 2), normal=tuple((R @ t.target.normal).tolist()),
                   cov=tuple(map(tuple, cov.tolist())), label=t.label, from_memory=True, filter_point=None, filter_yaw=None)


class GarbageMap:
    def __init__(self, name="rover1", gate=0.05, odom_std=0.01, max_attempts=3):
        self.name, self.gate, self.odom_std, self.max_attempts = name, gate, odom_std, max_attempts
        self.tracks: dict[str, Track] = {}
        self._n = 0

    def _new(self, label, xy, cov) -> Track:
        self._n += 1
        t = Track(f"{self.name}-{self._n}", label, np.array(xy, float), np.array(cov, float))
        self.tracks[t.id] = t
        return t

    def _match(self, xy, cov, used=()) -> Track | None:
        """Nearest track inside the gate. The gate is small: butts often lie in groups."""
        best, best_d = None, np.inf
        for t in self.tracks.values():
            if t.id in used:
                continue
            d = np.linalg.norm(t.xy - xy)
            limit = max(self.gate, 2.5 * np.sqrt(np.linalg.eigvalsh(t.cov + cov)[-1]))
            if d < limit and d < best_d:
                best, best_d = t, d
        return best

    def observe(self, pose, targets: list[GraspTarget], visible, stamp: float) -> list[tuple[Track, GraspTarget]]:
        """Fuse one frame. `visible(xy_base)` tells which map points the camera could see.
        Returns the tracks seen in this frame, each with its target."""
        R = np.array([[np.cos(pose[2]), -np.sin(pose[2])], [np.sin(pose[2]), np.cos(pose[2])]])
        seen = {}
        for g in sorted(targets, key=lambda g: -g.confidence):
            xy = to_map(pose, g.position[:2])
            cov = R @ np.array(g.cov)[:2, :2] @ R.T + np.eye(2) * self.odom_std ** 2
            t = self._match(xy, cov, seen)
            if t is None:
                t = self._new(g.label, xy, cov)
            elif t.state == ReportState.COLLECTED:
                if stamp - t.last_seen < 5:
                    continue
                t.state, t.odds, t.attempts = ReportState.SEEN, 0.0, 0      # something new is there
            else:
                # Steady process noise keeps recent looks dominant, so odometry drift is followed.
                P = t.cov + np.eye(2) * self.odom_std ** 2
                K = P @ np.linalg.inv(P + cov)
                t.xy, t.cov = t.xy + K @ (xy - t.xy), (np.eye(2) - K) @ P
            t.target, t.pose = g, np.array(pose, float)
            t.vote(g.label, g.confidence)
            t.odds = min(6.0, t.odds + 2.0 * (g.confidence - 0.15))
            t.looks, t.last_seen, t.remote = t.looks + 1, stamp, False
            seen[t.id] = g
        rest = [t for t in self.tracks.values() if t.id not in seen and t.open]
        if rest:
            for t, v in zip(rest, visible(to_base(pose, np.array([t.xy for t in rest])))):
                if v:
                    t.odds -= 0.5
                    if t.odds < -1.5:
                        t.state = ReportState.NOT_FOUND
        for t in [t for t in rest if t.state == ReportState.NOT_FOUND and not t.sources]:
            del self.tracks[t.id]
        return [(self.tracks[i], g) for i, g in seen.items() if i in self.tracks]

    def result(self, track_id: str, outcome: Outcome, stamp: float):
        t = self.tracks.get(track_id)
        if t is None:
            return
        t.attempts += 1
        if outcome == Outcome.SUCCESS:
            t.state, t.last_seen = ReportState.COLLECTED, stamp
        elif t.attempts >= self.max_attempts:
            t.state = ReportState.NOT_FOUND

    def confirmed(self, min_looks=2, min_p=0.7) -> list[Track]:
        """Items worth driving to. A remote report qualifies for a visit, never for a grasp."""
        return [t for t in self.tracks.values() if t.open
                and (t.remote or (t.looks >= min_looks and t.probability >= min_p))]

    def merge(self, r: GarbageReport):
        """Add a report from another machine, already converted to the map frame."""
        cov = np.array(r.cov, float)
        t = self._match(np.array(r.position), cov)
        if t is None:
            if r.state != ReportState.SEEN:
                return None
            t = self._new(r.label, r.position, cov)
            t.remote, t.last_seen = True, r.stamp
        t.sources.add((r.source_id, r.report_id))
        if r.state == ReportState.COLLECTED:
            t.state, t.last_seen = ReportState.COLLECTED, r.stamp
        return t
