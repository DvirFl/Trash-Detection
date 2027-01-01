"""Aim error of the field arm, before and after each fix: python3 -m cad.aim

Monte Carlo over the work area. Horizontal error of the tip in mm: median and 95th percentile.
Measured servo figures, one sample each: robonine.com (ST3215: play 0.87 deg, ignored moves 0.88 deg, sag 2 deg at 0.98 N*m,
repeatability 0.17 deg; STS3250: play 0.43, sag 1.23 deg at 1.96 N*m, repeatability 0.012). "assumed" marks my guesses.
"""
from dataclasses import dataclass, replace

import numpy as np

from . import field as F, loads as L

TOOL = 0.173
JOINTS = ("turret", "upper", "fore", "wrist")
CLOSE = 0.10                                     # N*m that holds a joint against one side of its play: assumed


@dataclass(frozen=True)
class Servos:
    play: tuple                                  # deg, full width, per joint
    dead: tuple                                  # deg, moves the controller ignores, +-half
    sag: tuple                                   # deg per N*m at the joint
    repeat: tuple                                # deg, +-


ALL_3215 = Servos((.87,) * 4, (.88,) * 4, (2.04, 1.02, 1.02, 2.04), (.17,) * 4)
STRONG = Servos((.43, .43, .43, .87), (.44, .44, .44, .88), (.63, .31, .31, 2.04), (.012, .012, .012, .17))   # dead band assumed


@dataclass(frozen=True)
class Setup:
    upper: float = F.UPPER / 1000
    fore: float = F.FORE / 1000
    servos: Servos = ALL_3215
    turret_play_left: float = 1.0                # share of the play that is open
    against: float = 0.0                         # N*m, the two servos of shoulder and elbow pushed against each other
    wrist_band: float = 0.0                      # N*m, rubber band on the wrist
    sag_left: float = 1.0                        # share left after the software adds the known sag
    dead_left: float = 1.0                       # share left after the software nudges until the sensor reads right
    camera: float = 0.0                          # mm: error of the tip camera; 0 = no camera


def jacobian(r, s: Setup):
    """d(forward, sideways)/d(joint) in mm per deg at ground distance r (m), tool down; and the gravity load in N*m."""
    h = (F.DECK + 75) / 1000
    wz = -h + TOOL
    d = np.hypot(r, wz)
    el = np.arccos((d * d - s.upper**2 - s.fore**2) / (2 * s.upper * s.fore))
    a = np.arctan2(-wz, r) - np.arctan2(s.fore * np.sin(el), s.upper + s.fore * np.cos(el))
    z_elbow = -s.upper * np.sin(a)
    k = 1000 * np.pi / 180
    fwd = k * np.array([0, h, h + z_elbow, TOOL])            # height of each joint above the ground
    q = {"turret": 0, "upper": a, "fore": el, "wrist": np.pi / 2 - a - el, "roll": 0}
    t = L.torques(q, 0.001)
    return fwd, k * np.array([r, 0, 0, 0]), np.array([0, t["upper"], t["fore"], t["wrist"]])


def error(s: Setup, r=(0.20, 0.44), n=4000, seed=0):
    rng, out = np.random.default_rng(seed), []
    v = s.servos
    for x in np.linspace(*r, 7):
        fwd, side, load = jacobian(x, s)
        u = lambda w: rng.uniform(-1, 1, (n, 4)) * np.array(w)  # noqa: E731
        load[3] += s.wrist_band
        held = (np.abs(load) > CLOSE) | (np.array([0, s.against, s.against, 0]) > CLOSE)
        left = np.where(held, 0.1, 1.0)          # share of the play that stays open: assumed
        left[0] = s.turret_play_left
        sag = np.abs(load) * np.array(v.sag) * s.sag_left * rng.uniform(.8, 1, (n, 1))
        play = u(v.play) / 2 * left
        e = sag + play + u(v.dead) / 2 * s.dead_left + u(v.repeat)
        if s.camera:                             # corrected from a look 25 mm up; play that nothing holds closed comes back in full
            e = 0.05 * sag + u(v.repeat) + u(v.dead) / 2 * s.dead_left * 0.5 + np.where(left < 0.5, 0.2, 1) * play
        xy = np.stack([e @ fwd, e @ side], 1) + rng.uniform(-1, 1, (n, 2)) * s.camera
        out.append(np.hypot(*xy.T))
    return np.percentile(np.concatenate(out), (50, 95))


def steps():
    s = Setup()
    yield "As it comes, default settings", s
    s = replace(s, turret_play_left=0.1, wrist_band=0.15)
    yield "+ elastic cord on turret and wrist", s
    s = replace(s, against=0.25)
    yield "+ paired servos pushed against each other", s
    s = replace(s, sag_left=0.2)
    yield "+ software adds the known sag", s
    s = replace(s, dead_left=0.3)
    yield "+ software nudges each joint until its sensor reads right", s
    yield "+ colour camera at the tip, 1 mm error", replace(s, camera=1.0)


def mixed(*strong) -> Servos:
    """ST3215 everywhere, STS3250 at the named joints."""
    pick = [j in strong for j in JOINTS]
    return Servos(*(tuple(b if p else a for a, b, p in zip(x, y, pick)) for x, y in
                    ((ALL_3215.play, STRONG.play), (ALL_3215.dead, STRONG.dead), (ALL_3215.sag, STRONG.sag),
                     (ALL_3215.repeat, STRONG.repeat))))


EXTRA = (75 - 22) * 1.18                                     # $ per servo with VAT, without shipping
CHOICES = {"all ST3215": (), "STS3250 in elbow": ("fore",), "STS3250 in turret, elbow": ("turret", "fore"),
           "STS3250 in turret, shoulder, elbow": ("turret", "upper", "fore")}


if __name__ == "__main__":
    for name, s in steps():
        print("{:60s} {:5.1f} {:5.1f}".format(name, *error(s)))
    print()
    for name, joints in CHOICES.items():
        v = mixed(*joints)
        cost = EXTRA * sum(1 if j == "turret" else 2 for j in joints)
        print(f"{name:36s} +${cost:3.0f}  no camera {error(replace(s, servos=v, camera=0))[1]:4.1f}  camera 1 mm "
              f"{error(replace(s, servos=v, camera=1.0))[1]:4.1f}  camera 2 mm {error(replace(s, servos=v, camera=2.0))[1]:4.1f}  "
              f"camera 1 mm, servos not pushed {error(replace(s, servos=v, camera=1.0, against=0))[1]:4.1f}")
