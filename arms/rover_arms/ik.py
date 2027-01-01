"""Closed-form inverse kinematics for the shared yaw, shoulder, elbow, wrist layout."""
from math import acos, atan2, cos, hypot, pi, sin

from .design import Arm


class Unreachable(ValueError):
    pass


def solve(arm: Arm, target, pitch: float = pi / 2, roll: float = 0.0, flip: bool = False) -> dict:
    """Joint angles putting the grasp point at target (base_link frame).

    pitch: tool angle below horizontal (pi/2 is straight down).
    flip: turn the yaw half a turn and reach over the back.
    """
    dx, dy = target[0] - arm.mount[0], target[1] - arm.mount[1]
    yaw, r = atan2(dy, dx), hypot(dx, dy)
    if flip:
        yaw, r = yaw + (pi if yaw < 0 else -pi), -r
    wr = r - arm.tool * cos(pitch)
    wz = target[2] - (arm.mount[2] + arm.h_shoulder) + arm.tool * sin(pitch)
    d, a, b = hypot(wr, wz), arm.upper, arm.fore
    c = (d * d - a * a - b * b) / (2 * a * b)
    if abs(c) > 1:
        raise Unreachable(f"{arm.name}: wrist is {d:.3f} m from the shoulder")
    elbow = acos(c)
    shoulder = atan2(-wz, wr) - atan2(b * sin(elbow), a + b * cos(elbow))
    wrist = pitch - shoulder - elbow
    lim = {l.name.split("_", 1)[1]: l.range for l in arm.links}
    lo, hi = lim["roll"]                    # both tools look the same after half a turn
    roll = next((v for v in (roll, roll - pi, roll + pi) if lo <= v <= hi), roll)
    q = {"turret": yaw, "upper": shoulder, "fore": elbow, "wrist": wrist, "roll": roll}
    for k, (lo, hi) in lim.items():
        if k not in q:
            continue
        q[k] = next((v for v in (q[k], q[k] + 2 * pi, q[k] - 2 * pi) if lo - 1e-9 <= v <= hi + 1e-9), None)
        if q[k] is None:
            raise Unreachable(f"{arm.name}: {k} is outside its limits")
    return {f"{arm.name}_{k}": v for k, v in q.items()}
