"""Persistent 2D map of litter in the map frame, fused over frames and machines."""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

from .types import GarbageReport, GraspTarget, Outcome, ReportState


MISS = np.log(.02 / .98)           # what a picture says that shows the place but not the item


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
    said: list = field(default_factory=list)         # log odds of the detector's confidence, one per picture that showed the place
    seen_at: float = 0.0             # m the rover had driven when it last saw the item

    def vote(self, label, weight):
        """The detector may call one item a wrapper in one frame and a bag in the next."""
        self.votes[label] = self.votes.get(label, 0.0) + weight
        self.label = max(self.votes, key=self.votes.get)

    @property
    def probability(self) -> float:
        return float(1 / (1 + np.exp(-self.odds)))

    @property
    def average(self) -> float:
        """The detector's confidence averaged over all pictures of the place, as log odds. Pictures that missed it count too."""
        return float(1 / (1 + np.exp(-np.mean(self.said)))) if self.said else 0.0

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
    def __init__(self, name="rover1", gate=0.05, odom_std=0.01, max_attempts=3, patient=False):
        """patient: keep what was missed a few times, to judge it by its `average`. For a detector with a low limit, such as 0.05."""
        self.patient, self.past = patient, []           # past: pose and field of view of the last pictures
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

    def align(self, pose, targets: list[GraspTarget], gate=0.40, tol=0.03, max_turn=0.06) -> np.ndarray:
        """Use litter already on the map as landmarks: the pose at which this frame fits the map best.

        Wheel odometry drifts, and would map an item twice when the rover comes back. Needs three items that agree, or four for a shift over 20 cm.
        """
        pose = np.array(pose, float)
        old = [t for t in self.tracks.values() if t.looks >= 2 and not t.remote and t.state == ReportState.SEEN]
        if len(targets) < 3 or len(old) < 3:
            return pose
        base = np.array([g.position[:2] for g in targets])
        xy, ref = to_map(pose, base), np.array([t.xy for t in old])
        best = []
        for i, j in np.argwhere(np.linalg.norm(xy[:, None] - ref, axis=-1) < gate):
            d = np.linalg.norm(xy[:, None] + ref[j] - xy[i] - ref, axis=-1)
            k = d.argmin(1)
            pairs = [(a, k[a]) for a in np.flatnonzero(d.min(1) < tol)]
            if len({b for _, b in pairs}) == len(pairs) and (len(pairs), -d.min(1).sum()) > (len(best), 0):
                best = pairs
        if len(best) < 3 or len(best) < 4 and np.linalg.norm(xy[best[0][0]] - ref[best[0][1]]) > 0.2:
            return pose
        a, b = base[[i for i, _ in best]], ref[[j for _, j in best]]
        p, q = a - a.mean(0), b - b.mean(0)
        turn = np.arctan2((p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]).sum(), (p * q).sum())
        turn = pose[2] + np.clip((turn - pose[2] + np.pi) % (2 * np.pi) - np.pi, -max_turn, max_turn)
        return np.append(b.mean(0) - to_map((0, 0, turn), a.mean(0)), turn)

    def observe(self, pose, targets: list[GraspTarget], visible, stamp: float, travel=0.0) -> list[tuple[Track, GraspTarget]]:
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
                t.said += [MISS for p, v in self.past if v(to_base(p, xy[None]))[0]]         # earlier pictures showed the place, but nothing there
            elif t.state == ReportState.COLLECTED:
                if stamp - t.last_seen < 5:
                    continue
                t.state, t.odds, t.attempts = ReportState.SEEN, 0.0, 0      # something new is there
            else:
                # Steady process noise keeps recent looks dominant, so odometry drift is followed.
                P = t.cov + np.eye(2) * self.odom_std ** 2
                K = P @ np.linalg.inv(P + cov)
                t.xy, t.cov = t.xy + K @ (xy - t.xy), (np.eye(2) - K) @ P
            t.target, t.pose, t.seen_at = g, np.array(pose, float), travel
            t.vote(g.label, g.confidence)
            t.odds = min(6.0, t.odds + 2.0 * (g.confidence - 0.15))
            t.looks, t.last_seen, t.remote = t.looks + 1, stamp, False
            c = min(max(g.confidence, .02), .98)
            t.said.append(np.log(c / (1 - c)))
            seen[t.id] = g
        if self.patient:
            self.past = [*self.past[-29:], (np.array(pose, float), visible)]
        rest = [t for t in self.tracks.values() if t.id not in seen and t.open]
        if rest:
            for t, v in zip(rest, visible(to_base(pose, np.array([t.xy for t in rest])))):
                if v:
                    t.odds -= 0.5
                    t.said.append(MISS)
                    if t.odds < -1.5 and not self.patient:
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
        elif outcome == Outcome.NOT_TRASH or t.attempts >= self.max_attempts:
            t.state = ReportState.NOT_FOUND

    def likely(self, least=0.12, min_looks=2) -> list[Track]:
        """Items whose average over all pictures is at least `least`. Higher: fewer false alarms, fewer finds. Use it with `patient`, and pictures about 10 cm apart."""
        return [t for t in self.tracks.values() if t.open and len(t.said) >= min_looks and t.average >= least]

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
