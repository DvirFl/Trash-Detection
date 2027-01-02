"""python -m garbage_sim {trials,sweep,real-arm,needles,frames,video} ..."""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

if sys.argv[1:2] == ["needles"]:
    os.environ.setdefault("ROVER_ARM", "field")        # before the arm model is loaded

from . import dataset, field, real_arm, scenes, tools_study, trials, video


def main() -> None:
    p = argparse.ArgumentParser(prog="garbage_sim")
    sub = p.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("trials", help="random pickups")
    t.add_argument("scenes", nargs="*", default=list(scenes.SCENES))
    t.add_argument("-n", type=int, default=100)
    t.add_argument("-o", help="CSV path")
    t.add_argument("--no-close-look", action="store_true", help="grasp from the mast-camera estimate alone")
    s = sub.add_parser("sweep", help="success against aim error or crack width")
    s.add_argument("what", choices=["aim", "crack"])
    s.add_argument("--scene", default="sidewalk")
    for q in (t, s):
        q.add_argument("--know-halves", action="store_true", help="vision reports both halves of a bent butt")
    s.add_argument("--kind", default="butt_round", help="item for the crack sweep")
    s.add_argument("-n", type=int, default=60)
    s.add_argument("-o", help="CSV path")
    f = sub.add_parser("frames", help="labelled mast-camera images")
    f.add_argument("out")
    f.add_argument("-n", type=int, default=20)
    f.add_argument("--names", nargs="+", choices=[*scenes.SCENES, *field.MIXES], default=["sidewalk", "crack", "rough_crack"])
    v = sub.add_parser("video", help="record one pickup")
    v.add_argument("scene", choices=scenes.SCENES)
    v.add_argument("seed", type=int)
    v.add_argument("out")
    r = sub.add_parser("real-arm", help="one arm with play, bending, sag and calibration errors")
    r.add_argument("-n", type=int, default=100, help="butts per case and surface")
    r.add_argument("-o", type=Path, default=Path("results/real_arm.csv"))
    k = sub.add_parser("needles", help="stabbing needles against tweezers on flat ground, bricks and cracks")
    k.add_argument("part", choices=["arm", "off"], help="arm: pickups with a realistic arm. off: one try at fixed aim errors")
    k.add_argument("-n", type=int, default=50, help="butts per case")
    k.add_argument("--first", type=int, default=0, help="first seed, to extend a file")
    k.add_argument("-o", type=Path, default=Path("results/needles.jsonl"), help="results are added to this file")
    a = p.parse_args()

    if a.cmd == "frames":
        print(dataset.write(a.out, a.n, names=a.names))
    elif a.cmd == "real-arm":
        real_arm.show(real_arm.run(a.n, a.o))
    elif a.cmd == "needles":
        tools_study.run(a.part, a.n, a.o, a.first)
        tools_study.show(tools_study.load(a.o))
    elif a.cmd == "video":
        print(video.record(a.out, a.scene, a.seed))
    else:
        if a.cmd == "trials":
            rows = []
            for name in a.scenes:
                part = trials.batch(name, a.n, know_halves=a.know_halves, **({"close": None} if a.no_close_look else {}))
                trials.show(name, part)
                rows += part
        else:
            rows = trials.sweep_aim(a.scene, a.n) if a.what == "aim" else trials.sweep_crack(a.n, a.kind, a.know_halves)
        if a.o:
            trials.save(a.o, rows)


if __name__ == "__main__":
    main()
