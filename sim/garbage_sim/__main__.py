"""python -m garbage_sim {trials,sweep,collect,real-arm,needles,frames,video,crew-video} ..."""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

if sys.argv[1:2] == ["needles"]:
    os.environ.setdefault("ROVER_ARM", "field")        # before the arm model is loaded

from . import dataset, field, real_arm, scenes, throughput, tools_study, trials, video
from .collect import SETUPS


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
    c = sub.add_parser("collect", help="items per minute of each crew on random areas of litter")
    c.add_argument("--mixes", nargs="+", choices=field.MIXES, default=["general"])
    c.add_argument("--setups", nargs="+", choices=SETUPS, default=["two_passes", "four_mixed"])
    c.add_argument("--densities", nargs="+", type=float, choices=throughput.SIZE, default=[5.], help="items per m2")
    c.add_argument("-n", type=int, default=8, help="areas per case")
    c.add_argument("--first", type=int, default=2000, help="first seed; 1000-1999 are for tuning")
    c.add_argument("-o", type=Path, default=Path("results/collect.csv"), help="CSV path; finished runs there are kept")
    w = sub.add_parser("crew-video", help="record a collection run")
    w.add_argument("setup", choices=SETUPS)
    w.add_argument("mix", choices=field.MIXES)
    w.add_argument("seed", type=int)
    w.add_argument("out")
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
    elif a.cmd == "collect":
        for r in throughput.summary(throughput.run(a.mixes, a.densities, a.setups, range(a.first, a.first + a.n), a.o)):
            print(f"{r['mix']:<8} {r['density']:g}/m2  {r['setup']:<20} {r['gross']:.1f}/min, {r['net']:.1f} with emptying  {r['speedup']:.2f}x [{r['lo']:.2f}, {r['hi']:.2f}]"
                  f"  binned {r['binned']:.0%}  arm contacts {r['touches']}  n={r['areas']}")
    elif a.cmd == "real-arm":
        real_arm.show(real_arm.run(a.n, a.o))
    elif a.cmd == "needles":
        tools_study.run(a.part, a.n, a.o, a.first)
        tools_study.show(tools_study.load(a.o))
    elif a.cmd == "crew-video":
        print(video.record_crew(a.out, a.setup, a.mix, a.seed))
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
