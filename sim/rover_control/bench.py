"""Bench tests of one servo, for step 2 of arms/TEST_PLAN.md.

    python -m rover_control.bench info  --port /dev/ttyUSB0          # or --port fake, without hardware
    python -m rover_control.bench hold  --minutes 30 -o heat.csv     # holds still and logs: push the stick, or hang the weight
    python -m rover_control.bench steps                              # 0.1 degree steps until the servo moves
    python -m rover_control.bench tune                               # with the weight on: smallest dead band without hunting
    python -m rover_control.bench lag                                # how late it follows: swings 40 degrees, keep clear
    python -m rover_control.bench dead-band 2                        # new dead band, in steps of 0.088 degrees

Play behind the gears doesn't show in the servo's own sensor: measure it at the end of the stick.
"""
from __future__ import annotations

import argparse
import csv
import time

import numpy as np

from .bus import Bus, open_port
from .servos import TICK, BusServos, Limits, Motor, Tripped


def one(bus: Bus, servo: int, reach: float = np.radians(120), speed: float = .6) -> BusServos:
    return BusServos(bus, [Motor(servo, 0)], Limits(np.array([-reach]), np.array([reach]), speed=speed))


def hold(s: BusServos, seconds: float, out: str | None, every: float = .2) -> None:
    """Hold the present position and log. Stops at a limit."""
    s.start()
    servo, start, shown = s.motors[0].id, time.monotonic(), -np.inf
    file = open(out, "w", newline="") if out else None
    log = csv.writer(file) if file else None
    if log:
        log.writerow(["s", "off_deg", "load_percent", "deg_c", "volt"])
    try:
        while (t := time.monotonic() - start) < seconds:
            q, x = s.read(), s.states[servo]
            row = [round(t, 2), round(float(np.degrees(q - s.target)[0]), 2), x["load"] / 10, x["temperature"], x["voltage"] / 10]
            if log:
                log.writerow(row)
                file.flush()
            if t - shown >= 1:
                shown = t
                print("{:7.0f} s  {:+.2f} deg  load {:.0f}%  {} C  {} V".format(*row))
            time.sleep(every)
    except Tripped as e:
        print("Stopped:", e)
    finally:
        if file:
            file.close()


def steps(s: BusServos, size: float = .1, most: int = 30, settle: float = .3) -> float | None:
    """Raise the target in small steps. Returns the degrees needed before the sensor shows motion, or None."""
    s.start()
    first, goal = s.read(), s.target.copy()
    for k in range(1, most + 1):
        goal = goal + np.radians(size)
        s.write(goal)
        time.sleep(settle)
        if abs((s.read() - first)[0]) > 1.5 * TICK:
            return k * size
    return None


def lag(s: BusServos, speeds=(.3, .6, .9, 1.2), swing: float = np.radians(40), every: float = .02) -> tuple[float, float]:
    """Swings to and fro at each speed. Returns s of lag for `Follower`, and the degrees it trails at any speed (dead band, friction).

    Uses the same order as Follower: write where the servo should be at the end of the step, wait, read."""
    s.start()
    first, off = s.read().copy(), []
    for v in speeds:
        n = int(swing / v / every)
        for way in (1, -1):
            for k in range(1, n + 1):
                goal = first + v * every * (k if way > 0 else n - k)
                s.write(goal)
                time.sleep(every)
                if k > n / 2:                            # by then it moves evenly
                    off.append((v, way * float((goal - s.read())[0])))
                else:
                    s.read()                             # watches the limits
    slope, rest = np.polyfit(*np.array(off).T, 1)
    return float(slope), float(np.degrees(rest))


def hunting(s: BusServos, seconds: float = 4.0, every: float = .02) -> tuple[float, int]:
    """Hold still. Returns how far the sensor wanders, in degrees, and how often it turned round."""
    q = []
    for _ in range(round(seconds / every)):
        q.append(s.read()[0])
        time.sleep(every)
    way = np.sign(np.diff(q))
    way = way[way != 0]
    return float(np.degrees(np.ptp(q))), int((way[1:] != way[:-1]).sum())


def tune(bus: Bus, servo: int, values=None) -> list[dict]:
    """Hold, then small steps, for each dead band from the present one down to 0. Listen for humming too. Puts the present one back."""
    first, rows = bus.read(servo, "dead_cw"), []
    try:
        for v in values if values is not None else range(first, -1, -1):
            dead_band(bus, servo, v)
            s = one(bus, servo)
            s.start()
            wander, turns = hunting(s)
            row = dict(dead_band=v, wander_deg=round(wander, 2), turns=turns, step_deg=steps(s), load_percent=s.states[servo]["load"] / 10,
                       deg_c=s.states[servo]["temperature"])
            row["hunts"] = turns > 8 and wander > .1          # sensor noise alone stays within one step, 0.09 degrees
            rows.append(row)
            print(row)
            if row["hunts"]:
                break
    except Tripped as e:
        print("Stopped:", e)
    finally:
        dead_band(bus, servo, first)
    return rows


def dead_band(bus: Bus, servo: int, value: int) -> None:
    """Stored in the servo for good."""
    bus.write(servo, "lock", 0)
    try:
        for n in ("dead_cw", "dead_ccw"):
            bus.write(servo, n, value)
    finally:
        bus.write(servo, "lock", 1)


def main() -> None:
    p = argparse.ArgumentParser(prog="rover_control.bench", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("info", "hold", "steps", "tune", "lag", "dead-band"):
        q = sub.add_parser(name)
        q.add_argument("--port", default="/dev/ttyUSB0")
        q.add_argument("--id", type=int, default=1)
        if name == "hold":
            q.add_argument("--minutes", type=float, default=1)
            q.add_argument("-o", help="CSV path")
        if name == "dead-band":
            q.add_argument("value", type=int)
    a = p.parse_args()
    bus = Bus(open_port(a.port))
    if a.cmd == "info":
        print(bus.state(a.id) | {n: bus.read(a.id, n) for n in ("dead_cw", "dead_ccw", "torque_limit")})
    elif a.cmd == "hold":
        hold(one(bus, a.id), 60 * a.minutes, a.o)
    elif a.cmd == "steps":
        d = steps(one(bus, a.id))
        print("no motion within 3 degrees" if d is None else f"moved after {d:.1f} degrees")
    elif a.cmd == "tune":
        good = [r["dead_band"] for r in tune(bus, a.id) if not r["hunts"]]
        print("smallest dead band that held still:", min(good) if good else "none", "- the old one is back in place")
    elif a.cmd == "lag":
        late, rest = lag(one(bus, a.id, speed=2.5))
        print(f"follows {late:.3f} s late, and {rest:.2f} degrees behind at any speed. Put the first number into Follower(lag=...)")
    else:
        dead_band(bus, a.id, a.value)
        print("dead band is now", bus.read(a.id, "dead_cw"), "and", bus.read(a.id, "dead_ccw"))


if __name__ == "__main__":
    main()
