"""Hand cart that later becomes the rover base. Millimetres, kilograms.

x forward with 0 at the front edge, y left with 0 in the middle, z up from the ground.
Every panel is a box: name -> (x0, x1, y0, y1, z0, z1). Run this file to check the design.
"""
from dataclasses import dataclass
from itertools import combinations
from math import atan, degrees, hypot

T = 17.0                                  # plywood
DECK = 356.0                              # top of the arm plate, as on the arm's bench stand
LENGTH, BAY_W, BAY_L = 700.0, 500.0, 300.0
IN, OUT = BAY_W / 2, BAY_W / 2 + T        # inner and outer face of the side walls
WALL_Z = (120.0, DECK - T)
WHEEL_D, WHEEL_W, AXLE_X = 200.0, 50.0, -100.0
WHEEL_Y = OUT + 2 * T + 5 + 30            # 5 mm of washers, then half of the 60 mm hub
CASTER_X, CASTER_H, TRAIL = -550.0, 240.0, 50.0       # TRAIL is a guess: measure the caster
RIB_H = 120.0                             # front rib under the arm plate
TURRETS = ((-70.0, 90.0), (-70.0, -90.0))
TIN = (7.0, 77.0, 49.0, 131.0, 204.0, 324.0)          # butt tin of the left arm, inside; on the front rib
CAN_BOX = (-530.0, -330.0, -200.0, 200.0, 257.0, 407.0)  # inside; for the rake, on the shelf
BATTERY = (-673.0, -540.0, -240.0, 30.0, 257.0, 432.0)   # room for the battery, and next to it for the computer
COMPUTER = (-673.0, -540.0, 40.0, 240.0, 257.0, 357.0)
E_PLY = 5000.0                            # N/mm2, assumed, low for birch
PLY = 650e-9                              # kg/mm3, assumed


@dataclass(frozen=True)
class Panel:
    name: str
    box: tuple

    @property
    def size(self):
        b = self.box
        return b[1] - b[0], b[3] - b[2], b[5] - b[4]

    @property
    def mass(self):
        a, b, c = self.size
        return a * b * c * PLY

    @property
    def centre(self):
        b = self.box
        return tuple((b[i] + b[i + 1]) / 2 for i in (0, 2, 4))


def panels() -> list[Panel]:
    z0, z1 = WALL_Z
    p = [Panel("bulkhead", (-BAY_L - T, -BAY_L, -IN, IN, z0, z1)),
         Panel("shelf", (-LENGTH, -BAY_L - T, -IN, IN, CASTER_H, CASTER_H + T)),
         Panel("back", (-LENGTH, -LENGTH + T, -IN, IN, CASTER_H + T, z1)),
         Panel("arm plate", (-BAY_L - T, 0, -OUT, OUT, z1, DECK)),
         Panel("front rib", (-T, 0, -IN, IN, z1 - RIB_H, z1))]
    for s, n in ((1, "left"), (-1, "right")):
        def y(a, b):
            return tuple(sorted((s * a, s * b)))
        p += [Panel(f"wall {n}", (-LENGTH, 0, *y(IN, OUT), z0, z1)),
              Panel(f"axle plate {n}, inner", (-200, 0, *y(OUT, OUT + T), 60, 300)),
              Panel(f"axle plate {n}, outer", (-200, 0, *y(OUT + T, OUT + 2 * T), 60, 300)),
              Panel(f"cleat {n}, upper", (-217, -T, *y(IN - 34, IN), z1 - T, z1)),
              Panel(f"cleat {n}, lower", (-217, -T, *y(IN - 34, IN), z1 - 2 * T, z1 - T))]
    return p


def cut_list() -> dict:
    """(long, short) -> (count, names)."""
    out = {}
    for p in panels():
        long, short = sorted((round(v) for v in p.size), reverse=True)[:2]
        n, names = out.get((long, short), (0, []))
        out[long, short] = n + 1, names + [p.name.split(" left")[0].split(" right")[0]]
    return {k: (n, sorted(set(v))) for k, (n, v) in sorted(out.items(), reverse=True)}


def overlaps() -> list:
    def hit(a, b):
        return all(a[i] < b[i + 1] - 1e-6 and b[i] < a[i + 1] - 1e-6 for i in (0, 2, 4))
    fitted = panels()
    r = TRAIL + WHEEL_D / 2
    caster = Panel("caster sweep", (CASTER_X - r, CASTER_X + r, -r, r, 0, CASTER_H))
    wheels = [Panel(f"wheel {s:+d}", (AXLE_X - 100, AXLE_X + 100, *sorted((s * (WHEEL_Y - 25), s * (WHEEL_Y + 25))), 0, 200))
              for s in (1, -1)]
    bay = Panel("turret servo", (-120, -20, -130, 130, DECK - T - 60, DECK - T))
    def walled(name, b, w):
        return Panel(name, (b[0] - w, b[1] + w, b[2] - w, b[3] + w, b[4] - (0 if name == "can box" else w), b[5]))
    load = [walled("butt tin", TIN, 1.6), walled("can box", CAN_BOX, 2.0), Panel("battery", BATTERY), Panel("computer", COMPUTER)]
    return [(a.name, b.name) for a, b in combinations([*fitted, caster, *wheels, bay, *load], 2) if hit(a.box, b.box)]


# (mass, x, y, z): guesses except for the arm
FITTINGS = {"wheels, caster, bolts": (6.0, -270, 0, 110), "handle": (1.5, -690, 0, 550), "mast, camera": (1.0, -35, 0, 560),
            "battery": (4.0, -607, -105, 340), "computer, supply": (2.0, -607, 140, 300), "can box": (1.0, -430, 0, 320), "arm base": (0.7, -70, 90, 390)}
LOADS = {"one arm, 0.5 kg at 0.6 m": [(1.3, 230, 90, 300), (0.5, 530, 90, 50)],
         "same, battery not loaded": [(1.3, 230, 90, 300), (0.5, 530, 90, 50), (-4.0, -607, -105, 340)],
         "two arms and motors": [(1.3, 230, 90, 300), (1.3, 230, -90, 300), (0.5, 530, 90, 50), (0.5, 530, -90, 50),
                                 (0.7, -70, -90, 390), (6.8, -100, 0, 100)]}


def stability(extra):
    """Mass, force at the handle that lifts the caster is not included: tip angles forward, back and sideways in degrees."""
    items = [(p.mass, *p.centre) for p in panels()] + list(FITTINGS.values()) + extra
    m = sum(i[0] for i in items)
    x, y, z = (sum(i[0] * i[k] for i in items) / m for k in (1, 2, 3))
    rear = CASTER_X + TRAIL                                     # worst case: caster turned forward
    length = AXLE_X - rear
    side = ((x - rear) * WHEEL_Y - abs(y) * length) / hypot(length, WHEEL_Y)
    return m, [degrees(atan(d / z)) for d in (AXLE_X - x, x - rear, side)], (x - rear) / length


def deck_tilt(moment=6800.0):
    """Tilt of one turret, rad, from the arm's forward moment in N*mm: ribs bending, then the plate between them.

    Default: 1.3 kg of arm at 0.3 m and 0.5 kg at 0.6 m. The slot is assumed to halve the plate's stiffness.
    """
    span, a = BAY_W, IN - TURRETS[0][1]
    def sag(height):
        return moment / (BAY_L - T) * a**2 * (span - a)**2 / (3 * E_PLY * T * height**3 / 12 * span)
    ribs = (sag(RIB_H) + sag(WALL_Z[1] - WALL_Z[0])) / (BAY_L - T)
    plate = moment * BAY_L / (12 * E_PLY * 250 * T**3 / 12) * 2
    return ribs, plate, sag(RIB_H)


if __name__ == "__main__":
    for (a, b), (n, names) in cut_list().items():
        print(f"{n} x {a} x {b}  {', '.join(names)}")
    print(f"plywood {sum(p.mass for p in panels()):.1f} kg, "
          f"{sum(a * b * n for (a, b), (n, _) in cut_list().items()) / 1e6:.2f} m2")
    print("size", LENGTH, "x", 2 * (WHEEL_Y + WHEEL_W / 2), "overlaps:", overlaps() or "none")
    for k, e in LOADS.items():
        m, tip, front = stability(e)
        print(f"{k}: {m:.1f} kg, {front:.0%} on the front wheels, tips forward {tip[0]:.0f}, back {tip[1]:.0f}, side {tip[2]:.0f} deg")
    ribs, plate, sag = deck_tilt()
    print(f"turret: {sag:.3f} mm down at the front rib, {(ribs + plate) * 50:.2f} mm up or down at the mount's edge, "
          f"{(ribs + plate) * 600:.2f} mm at the tip 0.6 m out")
