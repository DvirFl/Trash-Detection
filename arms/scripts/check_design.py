"""Print reach, torque and tipping results for the main tasks."""
import sys
from math import radians
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_arms.analysis import drop_path, sweep  # noqa: E402
from rover_arms.design import ARMS, BASE_Z  # noqa: E402

P, G = ARMS
CASES = (("butts, tool down", P, 0.004, 90, 0.05), ("cracks, 20 mm deep", P, -0.016, 90, 0.05),
         ("cans, tool down", G, 0.033, 90, 0.05), ("full 0.5 L bottle, tool down", G, 0.033, 90, 0.5),
         ("under shrub, tool 10 deg", G, 0.08, 10, 0.05), ("under shrub, 0.3 kg", G, 0.08, 10, 0.3))
for name, arm, z, deg, load in CASES:
    rows = sweep(arm, z, radians(deg), load)
    ok = [r for r in rows if not r["hit"] and r["load"] <= 1]
    worst = max(rows, key=lambda r: r["load"])
    print(f"{name:30s} reachable {len(rows):4d}  clear and in rating {len(ok):4d}  "
          f"x {min(r['x'] for r in ok):.2f}-{max(r['x'] for r in ok):.2f}  y {min(r['y'] for r in ok):+.2f}..{max(r['y'] for r in ok):+.2f}  "
          f"worst load {worst['load']:.0%} {worst['joint']}  min tip slope {min(r['tip'] for r in rows):.0f} deg")

for arm, xs, ys, z, deg in ((P, (.25, .35, .45), (0, .05, .1), .004, 90), (G, (.45, .52, .6), (-.35, -.1, .05), .03, 90),
                            (G, (.55, .7, .8), (-.2, -.1, .1), .08, 10)):
    hits = {(x, y): h for x in xs for y in ys if (h := drop_path(arm, (x, y, z - BASE_Z), radians(deg)))}
    print(f"{arm.name} pick-to-bin paths, tool {deg} deg: {9 - len(hits)}/9 clear", *(f"\n   {k}: {v}" for k, v in hits.items()))
