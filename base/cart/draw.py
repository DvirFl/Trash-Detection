"""Drawings of the cart: python draw.py writes cart_drawing.pdf."""
import textwrap

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle

import cart as c

WOOD, LINE = "#ead7b5", "#333333"


def rect(ax, x, y, w, h, **k):
    ax.add_patch(Rectangle((x, y), w, h, **({"fc": WOOD, "ec": LINE, "lw": .8} | k)))


def dim(ax, a, b, text=None, off=(0, 0)):
    """Dimension arrow between two points, horizontal or vertical."""
    (x0, y0), (x1, y1) = a, b
    ax.annotate("", a, b, arrowprops={"arrowstyle": "<->", "lw": .7, "color": "#1f5fa8", "shrinkA": 0, "shrinkB": 0})
    text = text or f"{abs(x1 - x0) + abs(y1 - y0):.0f}"
    ax.text((x0 + x1) / 2 + off[0], (y0 + y1) / 2 + off[1], text, fontsize=8, color="#1f5fa8", ha="center", va="center",
            rotation=90 if x0 == x1 else 0, bbox={"fc": "white", "ec": "none", "pad": .6})


def finish(ax, title, xl, yl):
    ax.set(xlim=xl, ylim=yl, aspect="equal"); ax.axis("off"); ax.set_title(title, fontsize=10, loc="left")


def side(ax):
    z0, z1 = c.WALL_Z
    rect(ax, -c.LENGTH, z0, c.LENGTH, z1 - z0)
    rect(ax, -200, 60, 200, 240, fc="#dcc193")
    rect(ax, -317, z1, 317, c.T, fc="#cda968")
    for x0, x1, a, b in ((-317, -300, z0, z1), (-17, 0, 219, z1), (-700, -317, 240, 257), (-700, -683, 257, z1)):
        rect(ax, x0, a, x1 - x0, b - a, fc="none", ls="--", lw=.6)
    ax.add_patch(Circle((c.AXLE_X, 100), 100, fill=False, lw=1.2)); ax.add_patch(Circle((c.AXLE_X, 100), 10, fc="white", ec=LINE))
    ax.add_patch(Circle((c.CASTER_X - c.TRAIL, 100), 100, fill=False, lw=1.2))
    for x in (-40, -160):
        for z in (150, 270):
            ax.add_patch(Circle((x, z), 5, fc="white", ec=LINE, lw=.7))
    rect(ax, -675, 150, 45, 800); rect(ax, -680, 925, 55, 28, fc="#999")
    rect(ax, -55, c.DECK, 40, 414, fc="#f4ead5"); ax.text(-35, 785, "camera 774", fontsize=8, ha="center")
    ax.axhline(0, color="#777", lw=1)
    dim(ax, (-700, -45), (0, -45)); dim(ax, (-100, -90), (0, -90)); dim(ax, (-550, -90), (-100, -90))
    dim(ax, (70, 0), (70, 356)); dim(ax, (130, 0), (130, 120)); dim(ax, (-317, 400), (0, 400))
    dim(ax, (-760, 0), (-760, 240)); dim(ax, (-820, 0), (-820, 940))
    finish(ax, "Side (front is right)", (-880, 190), (-130, 1000))


def top(ax):
    for p in c.panels():
        if p.name == "shelf":
            continue
        b = p.box
        if p.name == "arm plate":
            rect(ax, b[0], b[2], b[1] - b[0], b[3] - b[2], fc="#cda968", alpha=.75)
        else:
            rect(ax, b[0], b[2], b[1] - b[0], b[3] - b[2])
    for s in (1, -1):
        rect(ax, c.AXLE_X - 100, s * c.WHEEL_Y - 25, 200, 50, fc="#666")
    for x, y in c.TURRETS:
        rect(ax, x - 41.2, y - 18.4, 57.4, 36.8, fc="white")
        for dx in (-36, 36):
            for dy in (-36, 36):
                ax.add_patch(Circle((x + dx, y + dy), 2.5, fc="white", ec=LINE, lw=.6))
    for x in (-30, -170):
        for y in (-233, 233):
            ax.add_patch(Circle((x, y), 5, fc="white", ec=LINE, lw=.7))
    for b, name in ((c.CAN_BOX, "can box\n200 x 400 x 150"), (c.BATTERY, "battery"), (c.COMPUTER, "computer"), (c.TIN, "butt\ntin")):
        rect(ax, b[0], b[2], b[1] - b[0], b[3] - b[2], fc="#dfe7ee", ls="--")
        ax.text((b[0] + b[1]) / 2, (b[2] + b[3]) / 2, name, fontsize=8, ha="center", va="center", rotation=90 if "box" not in name else 0)
    ax.text(-190, 0, "arm plate", fontsize=8, ha="center", va="center", rotation=90)
    dim(ax, (-700, -420), (0, -420)); dim(ax, (105, -361), (105, 361)); dim(ax, (-310, -250), (-310, 250))
    dim(ax, (20, -90), (20, 45), "180", (0, 0)); dim(ax, (-70, 140), (0, 140), "70", (0, 14))
    finish(ax, "Top", (-740, 150), (-450, 400))


HOLES = {"wall": [(40, 30, "8"), (160, 30, "8"), (40, 150, "8"), (160, 150, "8")],
         "axle plate": [(40, 90, "8"), (160, 90, "8"), (40, 210, "8"), (160, 210, "8"), (100, 40, "20")],
         "front rib": [(365, 60, "4"), (315, 60, "4")],
         "arm plate": [(x, y, "8") for x in (30, 170) for y in (34, 500)] + [(x, y, "4") for x in (8.5, 308.5) for y in (100, 267, 434)]}
SHEET = [  # name, x, y, length, height, on a 1220 mm wide strip
    ("wall", 0, 0, 700, 219), ("wall", 0, 225, 700, 219), ("arm plate", 710, 0, 317, 534), ("shelf", 0, 450, 500, 383),
    ("front rib", 710, 540, 500, 120), ("bulkhead", 0, 840, 500, 219), ("back", 0, 1065, 500, 82),
    *(("axle plate", 510 + 205 * (i % 3), 846 + 246 * (i // 3) if i < 3 else 1092, 200, 240) for i in range(3)),
    ("axle plate", 505, 450, 200, 240), *(("cleat", 710, 666 + 40 * i, 200, 34) for i in range(4))]


def cuts(ax):
    for name, x, y, w, h in SHEET:
        rect(ax, x, y, w, h)
        ax.text(x + w / 2, y + h / 2, f"{name}\n{w} x {h}" if h > 50 else f"{name} {w} x {h}", fontsize=8, ha="center", va="center")
        for hx, hy, d in HOLES.get(name, []):
            r = float(d or 5) / 2
            ax.add_patch(Circle((x + hx, y + hy), max(r, 3), fc="white", ec=LINE, lw=.6))
    for tx in c.TURRETS:                       # slots, measured from the front edge and the left edge of the plate
        rect(ax, 710 + 70 - 16.2, 267 + tx[1] - 18.4, 57.4, 36.8, fc="white")
    rect(ax, 0, 0, 1220, 1220, fc="none", lw=1.5)
    finish(ax, "Cut from half a 2440 x 1220 sheet, 17 mm, parts 5 mm or more apart.\nFront edge: left on walls, axle plates and arm plate. Lower edge of these walls and plates: bottom.", (-20, 1240), (-20, 1240))


NOTES = """HOLES, from the front edge and the lower edge of each part (mm)
- Walls: 8.5 at 40 and 160 from the front, 30 and 150 up.
- Axle plates: 8.5 at 40 and 160 from the front, 90 and 210 up. Axle: 20 at 100 from the front, 40 up.
- Arm plate: 8.5 at 30 and 170 from the front, 34 from each side edge. Six 4 mm screw holes, 8.5 and 308.5 from the front, 100, 267 and 434 from the side.
- Front rib: two 4 mm holes for the butt tin, 60 up, 65 and 115 left of the middle.
- Turret centres: 70 from the front, 90 left and right of the middle. Slot 57 x 37 and four 4.5 holes on a 72 mm square. Use turret_plate as the template.

ASSEMBLY
1. Glue the axle plates in pairs and the cleats in pairs.
2. Measure the caster's real height. The underside of the shelf sits exactly that high, 240 as drawn.
3. Glue and screw bulkhead, front rib, shelf and back between the walls. Then the cleats, behind the rib, flush with the top.
4. Bolt the axle plates outside the walls, domed bolt heads towards the wheel. They end 60 above the ground.
5. Axle bolt M20 x 130 from inside: washer, two plates, 5 mm of washers, wheel, washer, lock nut.
6. Caster under the shelf, 550 from the front, in the middle. Handles outside the walls at the back.
7. Arm plate: four M8 bolts through the cleats, then the six screws into rib and bulkhead. They make it stiff.

ARM
One arm goes on the left turret place. Cut the right slot only when the second arm comes.
Butt tin: on the front rib, straight ahead of the turret, inside 70 x 82 x 120, top 32 below the deck.
Can box: on the shelf against the bulkhead, inside 200 x 400 x 150, in the middle.
Elastic cord: a screw hook in the deck beside the turret ring. Place it with the arm mounted.

MOTORS LATER
Make new axle plates with the motor's own shaft hole. Wheels of 200 mm keep the deck level; smaller ones need the axle hole lower."""


def notes(ax):
    ax.axis("off")
    text = "\n".join("\n".join(textwrap.wrap(t, 100)) for t in NOTES.split("\n"))
    ax.text(0, 1, text, fontsize=9, va="top", linespacing=1.4, transform=ax.transAxes)


def main():
    with PdfPages("cart_drawing.pdf") as pdf:
        for left, right, title in ((side, top, "Hand cart, later rover base. Millimetres. Plywood 17 mm."), (cuts, notes, "Cut plan and assembly")):
            fig, ax = plt.subplots(1, 2, figsize=(16.5, 9.5), layout="constrained")
            left(ax[0]); right(ax[1]); fig.suptitle(title, fontsize=13); pdf.savefig(fig); plt.close(fig)


if __name__ == "__main__":
    main()
