"""Messages exchanged with the arm, other rovers and, later, the drone. SI units, radians."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from enum import StrEnum

import numpy as np

BUTT = "cigarette_butt"
LABELS = (BUTT, "bottle_cap", "can", "bottle", "cup", "wrapper", "stick", "carton", "bag", "glass_shard", "other", "dog_poop")
TRAINED = LABELS[:11]                # dog_poop has no training photos yet


class Outcome(StrEnum):
    SUCCESS = "success"
    MISSED = "missed"
    DROPPED = "dropped"
    UNREACHABLE = "unreachable"
    NOT_TRASH = "not_trash"          # the close look, or a pull that felt rooted, says leave it


class ReportState(StrEnum):
    SEEN = "seen"
    CLAIMED = "claimed"
    COLLECTED = "collected"
    NOT_FOUND = "not_found"


@dataclass(frozen=True)
class Detection:
    """Oriented box in full-image pixels. `corners` is 4x2, in order around the box."""
    corners: np.ndarray
    confidence: float
    label: str = BUTT

    @property
    def centre(self) -> np.ndarray:
        return self.corners.mean(0)


class _Json:
    def to_json(self) -> str:
        return json.dumps(asdict(self), default=lambda a: np.asarray(a).tolist())

    @classmethod
    def from_json(cls, text: str):
        return cls(**json.loads(text))


@dataclass(frozen=True)
class GraspTarget(_Json):
    """Item in base_link. `position` is on the supporting surface, under the item's centre."""
    id: str
    stamp: float
    label: str
    confidence: float
    position: tuple[float, float, float]
    yaw: float                       # long axis, [-pi/2, pi/2)
    length: float
    width: float
    normal: tuple[float, float, float]
    cov: tuple                       # 3x3, m^2
    yaw_std: float
    height: float = 0.0              # above the supporting surface, m
    from_memory: bool = False        # beside or behind the rover, out of the mast camera's view: look first
    p_trash: float = 1.0             # chance that this is trash at all
    look_first: bool = False         # decide with the arm's camera before grabbing
    arm: str = ""                    # the planner's proposal. Targets come in the proposed order
    filter_point: tuple[float, float] | None = None  # butts only: middle of the filter (x, y), if its colour shows
    filter_yaw: float | None = None  # direction from the burnt end to the filter end, (-pi, pi]
    crack_yaw: float | None = None   # set only when the item lies in a crack
    crack_width: float | None = None
    crack_point: tuple[float, float] | None = None   # on the crack's centre line, beside the item (x, y)


@dataclass(frozen=True)
class GraspBatch(_Json):
    """Everything in reach at one stop. The arms share it out and return one GraspResult per target."""
    id: str
    stamp: float
    targets: list

    @classmethod
    def from_json(cls, text: str):
        d = json.loads(text)
        return cls(d["id"], d["stamp"], [GraspTarget(**t) for t in d["targets"]])


@dataclass(frozen=True)
class GraspResult(_Json):
    target_id: str
    outcome: Outcome
    stamp: float


@dataclass(frozen=True)
class GarbageReport(_Json):
    """A garbage location shared between machines."""
    source_id: str
    source_kind: str                 # rover | drone
    report_id: str
    stamp: float
    frame: str                       # map | wgs84 (position = lat, lon)
    position: tuple[float, float]
    cov: tuple                       # 2x2, m^2
    label: str
    confidence: float
    state: ReportState = ReportState.SEEN
