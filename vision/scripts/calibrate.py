"""Calibrate the body camera to a tool (an arm, a nozzle on a rail). Steps in CALIBRATION.md.

python scripts/calibrate.py board --out board.pdf
python scripts/calibrate.py solve --lens lens.json --shot place1.png touches1.csv --shot place2.png touches2.csv --out camera.json
python scripts/calibrate.py check --camera camera.json --picture new.png        # where should the tool go for each cross?
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from rover_vision.calibrate import CROSSES, SQUARE, Lens, draw, see, solve


def touches(path):
    """Rows: cross number, x, y, z in mm as the tool reads them."""
    rows = [r for r in csv.reader(open(path)) if r and r[0].strip().isdigit()]
    return {int(r[0]): tuple(float(v) / 1000 for v in r[1:4]) for r in rows}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("step", choices=("board", "solve", "check"))
    p.add_argument("--out", type=Path)
    p.add_argument("--lens", type=Path, help="JSON with width, height, fx, fy, cx, cy, dist")
    p.add_argument("--shot", nargs=2, action="append", metavar=("PICTURE", "TOUCHES"))
    p.add_argument("--camera", type=Path)
    p.add_argument("--picture", type=Path)
    p.add_argument("--limit", type=float, default=3.0, help="mm, largest error accepted")
    a = p.parse_args()
    if a.step == "board":
        from PIL import Image
        Image.fromarray(draw()).save(a.out or "board.pdf", resolution=300)
    elif a.step == "solve":
        r = solve([(cv2.imread(i), touches(t)) for i, t in a.shot], Lens(**json.loads(a.lens.read_text())))
        r.save(a.out or "camera.json")
        R = np.array(r.R)
        print(f"{r.touches} touches, error {r.rms_mm:.1f} mm, worst cross when left out {r.left_out_mm:.1f} mm")
        print(f"camera at x {r.t[0]:.3f}, y {r.t[1]:.3f}, z {r.t[2]:.3f} m, looking {np.degrees(np.arcsin(-R[2, 2])):.1f} degrees down")
        print("OK" if r.left_out_mm <= a.limit else f"NOT OK: over {a.limit} mm. Touch the crosses again; check the 100 mm line on the print")
    else:
        c = json.loads(a.camera.read_text())
        R, t, _ = see(cv2.imread(str(a.picture)), Lens(**c["lens"]))
        for n, (col, row) in CROSSES.items():
            q = np.array(c["R"]) @ (R @ [col * SQUARE, row * SQUARE, 0] + t) + c["t"]
            print(f"cross {n}: x {1000 * q[0]:.1f}  y {1000 * q[1]:.1f}  z {1000 * q[2]:.1f} mm")


if __name__ == "__main__":
    main()
