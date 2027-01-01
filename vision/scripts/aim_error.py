"""How well does the hand camera correct the aim? Kinematics only: gear play, calibration error, noise. No contact, no bending.

Needs the arm package: set ROVER_ARMS_DIR, or keep it next to this folder (../arms).
"""
import argparse
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.environ.get("ROVER_ARMS_DIR", str(Path(__file__).resolve().parents[2] / "arms")))
from rover_arms import ik
from rover_arms.design import BASE_Z, BY_NAME, GRIPPERS

from rover_vision.servo import HandCamera, Look, Glide, centre, guide

ARM, TOOL = BY_NAME["fl"], GRIPPERS["tweezer_fl"]
GROUND = -BASE_Z


def solve(x, y, h, yaw):
    """Joint angles for the tips at (x, y), `h` above the ground, tool down, jaws closing across heading `yaw`."""
    turret = np.arctan2(y - ARM.mount[1], x - ARM.mount[0])
    return np.array(list(ik.solve(ARM, (x, y, GROUND + h), np.pi / 2, -(yaw - turret), TOOL).values()))


def forward(q):
    """Tips (x, y, height), heading of the hand, and tilt of the tool from vertical."""
    t, a, b, w, roll = q
    l = ARM.tool(TOOL)
    r = ARM.upper * np.cos(a) + ARM.fore * np.cos(a + b) + l * np.cos(a + b + w)
    z = ARM.mount[2] + ARM.h_shoulder - ARM.upper * np.sin(a) - ARM.fore * np.sin(a + b) - l * np.sin(a + b + w)
    return np.array([ARM.mount[0] + r * np.cos(t), ARM.mount[1] + r * np.sin(t), z - GROUND]), t - roll, a + b + w - np.pi / 2


PLAY = np.array([0.43, 0.43, 0.87, 0.87, 0.87])      # degrees: STS3250 in turret and shoulder, ST3215 elsewhere (published tests)


class Joints:
    """A servo that ignores small commands, and then gears with play. `slips`: chance per move that the load pushes a joint across its play."""

    def __init__(self, rng, play, dead, offset, slips, jitter=0.05):
        self.rng, self.play, self.dead, self.jitter, self.slips = rng, np.radians(play) / 2, np.radians(dead) / 2, np.radians(jitter), slips
        self.offset, self.motor, self.q = np.radians(rng.normal(0, offset, 5)), None, None

    def go(self, q, share=1.0):
        """share: this move as a part of a whole one, for the chance to slip."""
        if self.q is None:
            self.motor = q + self.rng.uniform(-self.dead, self.dead)
            self.q = self.motor + self.rng.uniform(-self.play, self.play)
        else:
            self.motor = np.clip(self.motor, q - self.dead, q + self.dead)
            self.q = np.clip(self.q, self.motor - self.play, self.motor + self.play)
        slip = self.rng.random(5) < share * self.slips * np.array([0.25, 1, 1, 1, 0.25])
        self.q = np.where(slip, self.motor + self.play * self.rng.choice((-1, 1), 5), self.q)
        return self.q + self.offset + self.rng.normal(0, self.jitter, 5)


def trial(rng, a, play, dead, camera):
    """camera: 'body' (no correction), 'once' (corrected 30 mm up, then down) or 'down' (corrected all the way down)."""
    height = 0.03
    x, y, yaw = rng.uniform(0.44, 0.58), rng.uniform(0.08, 0.36), rng.uniform(-1.2, 1.2)
    item = np.array([x, y])
    seen = item + rng.normal(0, a.mast / 2.45, 2)                      # a.mast: 95 % radius
    want = seen.copy()
    heading = yaw + rng.normal(0, np.radians(5))
    arm = Joints(rng, play, dead, a.offset, a.slips)
    tip, hand, tilt = forward(arm.go(solve(*want, height, heading)))

    nominal = HandCamera(a.f, (960, 540), (-0.045, 0.0, a.lens / 1000), np.arctan(45 / a.lens))
    real = HandCamera(a.f, (960, 540), tuple(np.array(nominal.lens) + rng.normal(0, 0.001, 3)),
                      *(np.array([nominal.tilt, 0, 0]) + rng.normal(0, np.radians(1.5), 3)))
    hs = np.linspace(0.005, 0.06, 6)
    px = real.to_pixel(np.column_stack([np.zeros((6, 2)) + rng.normal(0, 0.0007, 2), -hs])) + rng.normal(0, 1, (6, 2))
    cam = nominal.calibrate(px, hs)
    bias = rng.normal(0, a.box) / 1000                                 # the same box error in every look

    def rel():
        d = item - tip[:2]
        c, s = np.cos(hand), np.sin(hand)
        d = np.array([c * d[0] + s * d[1], c * d[1] - s * d[0]])
        return d

    def look():
        if rng.random() < a.miss:
            return None
        p = real.to_pixel([[*(rel() + bias), -tip[2]]])
        xy = cam.to_ground(p + rng.normal(0, 2, 2), height + a.h_err)[0]       # the height is what the arm believes
        return Look(xy, yaw - hand + rng.normal(0, np.radians(4)))

    def move(xy, turn):
        nonlocal tip, hand, tilt, want, heading
        c, s = np.cos(heading), np.sin(heading)
        want = want + [c * xy[0] - s * xy[1], s * xy[0] + c * xy[1]]
        heading += turn
        tip, hand, tilt = forward(arm.go(solve(*want, height, heading)))

    def lower(h):
        nonlocal tip, hand, tilt, height
        for height in np.linspace(height, h, 1 + int(np.ceil(abs(height - h) / 0.01 - 1e-9)))[1:]:
            tip, hand, tilt = forward(arm.go(solve(*want, height, heading)))
    steps = 0
    if camera == "glide":
        return glide(rng, a, arm, item, yaw, want, heading, real, cam, bias, 0 < max(dead) < 0.5)
    if camera != "body":
        aim = guide(look, move, lower) if camera == "down" else centre(look, move, tol=0.0025)
        steps = len(aim.errors)
        if not aim.ok:
            return None
    if camera != "down":
        lower(0.0)
    d = rel()
    return np.hypot(*d), abs(d[1]), abs(d[0]), steps, 1


def glide(rng, a, arm, item, yaw, want, heading, real, cam, bias, controller):
    """The same, correcting on the way down. controller: one closes the servos' small errors, so the aim goes by the joint readings.
    Time runs in steps of 1 / a.fps; the arm follows with a lag, the pictures arrive late."""
    dt, now, tries = 1 / a.fps, 0.0, 0
    g = Glide(want, heading, 0.03, speed=a.speed, gate=a.land / 1000, hold=max(3.0, a.blind + 1) / 1000, low=-0.010)
    told = solve(*want, 0.03, heading)
    smooth, late, down = told, [], 0
    while now < 8:
        smooth = smooth + (told - smooth) * (1 - np.exp(-dt / a.lag))
        tip, hand, _ = forward(arm.go(smooth, dt / a.step))
        d, c, s = item - tip[:2], np.cos(hand), np.sin(hand)
        rel = np.array([c * d[0] + s * d[1], c * d[1] - s * d[0]])
        seen = None
        if rng.random() > a.miss and tip[2] >= a.blind / 1000:
            px = real.to_pixel([[*(rel + bias + rng.normal(0, a.follow / 1000, 2)), -max(tip[2], 0.0)]])
            seen = Look(cam.to_ground(px, g.h + a.h_err)[0], yaw - hand + rng.normal(0, np.radians(4)))
        m = forward(arm.motor)
        late.append((now, seen, (m[0][:2], m[1]) if controller else None))
        taken, seen, pose = now, None, None
        while late and late[0][0] <= now - a.delay:
            taken, seen, pose = late.pop(0)
        xy, head, h, ground = g.step(now, dt, seen, taken, bool(tip[2] <= 0), max(tip[2], 0.0), pose)    # the foot stops the way down
        told = solve(*xy, h, head)
        now += dt
        down = down + 1 if ground else 0
        if down * dt > a.delay + 3 * a.lag + dt:               # settled on the ground, and the last pictures show it
            if g.off and abs(np.median(g.off)) < a.land / 1000:
                return np.hypot(*rel), abs(rel[1]), abs(rel[0]), now / a.step, tries + 1
            tries, down = tries + 1, 0
            if tries == 4:
                return None
            g.lift()                                           # straight up, and land again
    return None


CASES = {  # play and dead band per joint, degrees
    "play as published": (PLAY, 0 * PLAY),
    "and servos ignore 0.9": (PLAY, np.array([0.45, 0.45, 0.9, 0.9, 0.9])),
    "all joints 0.9 and 0.9": (np.full(5, 0.9), np.full(5, 0.9)),
    "servos ignore +-0.9": (PLAY, np.full(5, 1.8)),
    "field arm, pairs pushed": (np.array([0, 0, 0, 0, 0.87]), np.full(5, 0.26)),      # arm thread's plan: cords, servo pairs pushed apart, +-0.13 left
    "pushed, servos alone": (np.array([0, 0, 0, 0, 0.87]), np.full(5, 0.88)),          # no controller that adds small moves while gliding
    "field arm, no push": (np.array([0, 0.87, 0.87, 0, 0.87]), np.full(5, 0.26)),
    "cord, small moves added": (PLAY * [0, 1, 1, 1, 1], np.full(5, 0.2)),      # turret cord; a controller that adds up what the servo ignored
}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--n", type=int, default=2000)
    p.add_argument("--offset", type=float, default=0.3, help="joint calibration error, degrees, one sigma")
    p.add_argument("--slips", type=float, default=0.2, help="chance per move that the load pushes a joint across its play; 0 with springs that always pull one way")
    p.add_argument("--mast", type=float, default=0.0045, help="aim of the body camera, 95 percent, m")
    p.add_argument("--box", type=float, nargs=2, default=[1.0, 0.85], help="error of the detector's box centre along and across the butt, mm, one sigma; 1.35 1.3 in hard sun")
    p.add_argument("--h-err", type=float, default=0.003, help="error in the height of the tips, m")
    p.add_argument("--f", type=float, default=1478.0, help="focal length, px at 1920 wide")
    p.add_argument("--miss", type=float, default=0.1, help="share of pictures without a detection")
    p.add_argument("--step", type=float, default=0.7, help="s per look and move (estimate)")
    p.add_argument("--fps", type=float, default=15.0, help="pictures per second while gliding")
    p.add_argument("--delay", type=float, default=0.12, help="s from light to result (estimate)")
    p.add_argument("--lag", type=float, default=0.10, help="s, time constant with which the servos follow (estimate)")
    p.add_argument("--speed", type=float, default=0.03, help="m/s on the way down")
    p.add_argument("--land", type=float, default=2.0, help="mm across, accepted after landing; otherwise lift and land again")
    p.add_argument("--goal", type=float, default=3.0, help="mm across that the tool tolerates: 3 for jaws, 6 for needles with a V guide")
    p.add_argument("--lens", type=float, default=143.0, help="mm from the tips up to the lens; it sits 45 mm to the side")
    p.add_argument("--blind", type=float, default=0.0, help="mm above the ground below which the tool hides the butt")
    p.add_argument("--follow", type=float, default=0.3, help="mm, error of the tracker from picture to picture")
    a = p.parse_args()
    print(f"{'joints':25}{'camera':8}{'median':>7}{'95%':>7}{'across 95%':>12}{'along 95%':>11}{f'within {a.goal:g} mm':>13}{'looks':>7}{'seconds':>9}{'landings':>10}{'gave up':>9}")
    for name, (play, dead) in CASES.items():
        for camera in ("body", "once", "down", "glide"):
            rng = np.random.default_rng(0)
            r = [trial(rng, a, play, dead, camera) for _ in range(a.n)]
            e = np.array([x for x in r if x])
            d, y, x = 1000 * e[:, :3].T
            n = e[:, 3]
            print(f"{name:25}{camera:8}{np.median(d):7.1f}{np.percentile(d, 95):7.1f}{np.percentile(y, 95):12.1f}{np.percentile(x, 95):11.1f}"
                  f"{np.mean(y < a.goal):13.0%}{n.mean():7.1f}{a.step * n.mean():9.1f}{e[:, 4].mean():10.2f}{1 - len(e) / len(r):9.1%}")


if __name__ == "__main__":
    main()
