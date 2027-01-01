"""Bench tests of one servo, for step 2 of arms/TEST_PLAN.md.

    python -m rover_control.bench info  --port /dev/ttyUSB0          # or --port fake, without hardware
    python -m rover_control.bench hold  --minutes 30 -o heat.csv     # holds still and logs: push the stick, or hang the weight
    python -m rover_control.bench steps                              # 0.1 degree steps until the servo moves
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


def one(bus: Bus, servo: int, reach: float = np.radians(120)) -> BusServos:
    return BusServos(bus, [Motor(servo, 0)], Limits(np.array([-reach]), np.array([reach])))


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
    for name in ("info", "hold", "steps", "dead-band"):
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
    else:
        dead_band(bus, a.id, a.value)
        print("dead band is now", bus.read(a.id, "dead_cw"), "and", bus.read(a.id, "dead_ccw"))


if __name__ == "__main__":
    main()
