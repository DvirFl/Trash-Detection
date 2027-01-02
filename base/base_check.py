"""Checks the cart as a driving base, with two hub motors in front. SI units, except lengths from cart.py in mm.

Run: python base_check.py. Masses, friction and rolling resistance are assumptions, not measurements.
"""
from dataclasses import dataclass
from math import cos, pi, radians, sin

from cart.cart import LOADS, stability

G = 9.81


@dataclass(frozen=True)
class Motor:
    name: str
    wheel_d: float
    counts: int            # position counts per wheel turn
    torque: float          # rated, N*m


SERVO_HUB = Motor("ZLTECH 8 in, 1024-line encoder", 0.200, 4096, 5.5)
HOVERBOARD = Motor("hoverboard 6.5 in, Hall sensors", 0.165, 90, float("nan"))

FULL = (6.0, -500, 0, 420)                # 6 kg of garbage in the bin behind the deck
BIN = (1.6, -500, 0, 420)


def wheel_torque(m, slope, rolling, motor):
    return m * G * (sin(radians(slope)) + rolling * cos(radians(slope))) * motor.wheel_d / 4


def main():
    for label, extra in (("two arms, empty bin", [BIN]), ("two arms, 6 kg garbage", [BIN, FULL])):
        m, (f, b, s), drive = stability(LOADS["two arms and motors"] + extra)
        print(f"{label}: {m:.1f} kg, {drive:.0%} on drive wheels, tips at {f:.0f} forward / {b:.0f} back / {s:.0f} side deg")
        for ground, slope, c, mu in (("paving", 10, 0.03, 0.6), ("short grass", 5, 0.10, 0.4), ("short grass", 10, 0.10, 0.4)):
            need = wheel_torque(m, slope, c, SERVO_HUB)
            grip = mu * drive * m * G * cos(radians(slope)) * SERVO_HUB.wheel_d / 4
            print(f"  {slope} deg, {ground}: {need:.1f} N*m per wheel, rated {SERVO_HUB.torque}, grip allows {grip:.1f}")
    for mo in (SERVO_HUB, HOVERBOARD):
        c = pi * mo.wheel_d
        print(f"{mo.name}: {c / mo.counts * 1000:.2f} mm per count; 0.1 m/s = {0.1 / c * 60:.1f} rpm, "
              f"{0.1 / c * mo.counts:.0f} counts/s")


if __name__ == "__main__":
    main()
