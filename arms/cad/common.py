"""Servo envelope, fasteners and small helpers. Every part is drawn in its own link frame, in mm."""
from build123d import Align, Axis, Box, Cone, Cylinder, Part, Plane, Pos, Rot

C, LO = Align.CENTER, Align.MIN
M3_CLEAR, M3_INSERT, M4_CLEAR, M4_INSERT, M2_CLEAR = 3.4, 4.2, 4.5, 5.6, 2.4     # hole diameters; check inserts
GAP = 0.3                                # clearance around a servo or tube, per side

# Servo frame: output axis = z at the origin, horn up, long side along -x. Measured on the STS3215 STEP file from
# TheRobotStudio/SO-ARM100 (Apache-2.0). The STS3250 is listed with the same outline: measure yours before printing.
SX0, SX1, SY, SZ = -35.2, 10.2, 12.4, 14.4
FRONT, HORN, REAR, IDLER, PINS = 16.1, 18.7, -17.5, -17.7, -19.4
HORN_R, HORN_PCD = 10.0, 7.0             # horn disc radius, radius of its four M3 holes (at 45 deg)
SCREWS = [(x, y) for x in (-29.0, -8.3) for y in (-10.25, 10.25)]      # M2, in the front face
PLUG = ((-20.0, -9.0), 9.5, -24.5)       # room for the two cable plugs: x range, half width, lowest z (estimate)


def box(x0, x1, y0, y1, z0, z1) -> Part:
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(LO, LO, LO))


def rod(d, p, length, axis="z") -> Part:
    """Cylinder from p along +axis."""
    r = {"z": Rot(0, 0, 0), "x": Rot(0, 90, 0), "y": Rot(-90, 0, 0)}[axis]
    return Pos(*p) * r * Cylinder(d / 2, length, align=(C, C, LO))


def csk(d, p, depth=1.8, axis="z", flip=False) -> Part:
    """Countersink cone for an M(d) flat head, widest at p, pointing along -axis (or +axis when flipped)."""
    r = {"z": Rot(0, 0, 0), "x": Rot(0, 90, 0), "y": Rot(-90, 0, 0)}[axis]
    c = Cone(d / 2, d + 0.2, depth, align=(C, C, Align.MAX))
    return Pos(*p) * r * (Rot(180, 0, 0) * c if flip else c)


def horn_holes(z0, z1, d=M3_CLEAR, turn=0.0) -> Part:
    k = HORN_PCD * 2 ** -0.5
    return Rot(0, 0, turn) * sum((rod(d, (sx * k, sy * k, z0), z1 - z0) for sx in (1, -1) for sy in (1, -1)), Part())


def servo(plugs=False) -> Part:
    s = box(SX0, SX1, -SY, SY, -SZ, SZ) + box(SX0 + .2, -5.6, -SY, SY, SZ, FRONT) + box(-29.9, -17.7, -9.2, 9.2, REAR, -SZ)
    s += rod(2 * HORN_R, (0, 0, 16.2), HORN - 16.2) + rod(2 * HORN_R, (0, 0, IDLER), 2.1) + rod(6, (0, 0, -16), 32.5)
    s += box(-15.1, -13.0, -8.6, 8.6, PINS, -SZ)
    if plugs:
        (x0, x1), y, z = PLUG
        s += box(x0, x1, -y, y, z, -SZ)
    return s


# Orientation of a servo in a link frame (x forward, y left, z up).
AXIS_Y = Rot(-90, 0, 0)                  # output along +y, side kept along x
AXIS_Y_NEG = Rot(90, 0, 0)               # output along -y
