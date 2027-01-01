"""Closed-form inverse kinematics for the yaw, shoulder, elbow, wrist, roll layout."""
from math import acos, atan2, cos, hypot, pi, sin

from .design import JOINTS, LATCH_TWIST, SLOTS, Arm
from .grippers import Gripper


class Unreachable(ValueError):
    pass


def _fit(v, lo, hi, period=2 * pi):
    ks = sorted(range(-3, 4), key=abs)
    return next((v + k * period for k in ks if lo - 1e-9 <= v + k * period <= hi + 1e-9), None)


def solve(arm: Arm, target, pitch: float = pi / 2, roll: float = 0.0, tool: Gripper | None = None) -> dict:
    """Joint angles putting the grasp point (bare: the coupling face) at target in base_link.

    pitch: tool angle below horizontal (pi/2 is straight down). With a gripper,
    roll may come back half a turn away, which looks the same to the jaws.
    """
    length = arm.tool(tool)
    dx, dy = target[0] - arm.mount[0], target[1] - arm.mount[1]
    yaw, r = atan2(dy, dx), hypot(dx, dy)
    wr = r - length * cos(pitch)
    wz = target[2] - (arm.mount[2] + arm.h_shoulder) + length * sin(pitch)
    d, a, b = hypot(wr, wz), arm.upper, arm.fore
    c = (d * d - a * a - b * b) / (2 * a * b)
    if abs(c) > 1:
        raise Unreachable(f"{arm.name}: wrist is {d:.3f} m from the shoulder")
    elbow = acos(c)
    shoulder = atan2(-wz, wr) - atan2(b * sin(elbow), a + b * cos(elbow))
    half_turn = tool is not None
    out = {}
    for name, v, l in zip(JOINTS, (yaw, shoulder, elbow, pitch - shoulder - elbow, roll), arm.links):
        q = _fit(v, *l.range, period=pi if name == "roll" and half_turn else 2 * pi)
        if q is None:
            raise Unreachable(f"{arm.name}: {name} is outside its limits")
        out[l.name] = q
    return out


def at_slot(arm: Arm, slot: str, lift: float = 0.0, twisted: bool = True) -> dict:
    """Joint angles with the coupling face `lift` above a rack slot. twisted: latched angle."""
    (x, y, z), heading = SLOTS[slot]
    q = solve(arm, (x, y, z + lift))
    lo, hi = arm.links[-1].range
    yaw, name = q[f"{arm.name}_turret"], f"{arm.name}_roll"
    final = _fit(yaw - heading, lo, hi)
    if final is None:
        raise Unreachable(f"{arm.name}: roll cannot match {slot}")
    if final - LATCH_TWIST < lo:             # the twist always runs the same way, to lock
        raise Unreachable(f"{arm.name}: no room to twist at {slot}")
    q[name] = final if twisted else final - LATCH_TWIST
    return q
