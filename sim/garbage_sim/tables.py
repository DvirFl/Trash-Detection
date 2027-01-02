"""python -m garbage_sim.tables: builds the README's tables from the result files, so that no number is typed by hand.

Each table stands between `<!-- table NAME -->` and `<!-- end -->`. A test fails if the README and the files disagree.
"""
from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
SURFACES = {"flat": "Flat concrete", "brick": "On a brick", "across a joint": "Across a joint", "in a joint": "In a joint"}
ERRORS = {"field arm": "Field arm", "no sag": "No sag and no dead band", "no dead band": "No dead band",
          "dead band 0.2 deg": "Dead band 0.2 instead of 0.8 degrees", "play open": "Play open on all joints",
          "stiff structure": "Structure doesn't bend", "right ground height": "Right ground height, and the planner sees each stone",
          "sag not corrected": "**Sag not corrected by the controller**", "one elbow servo": "One elbow servo instead of two",
          "no cords": "No cords", "no cords, one elbow": "**No cords and one elbow servo**", "no tip camera": "No tip camera",
          "no foot: feel by load": "No foot switch, feels the ground by servo load", "no foot: 6 mm deeper": "No foot switch, goes 6 mm deeper blindly",
          "simplest, feels by load": "**No cords, one elbow servo, no tip camera, no foot switch; feels by load**"}


def load(name: str) -> list[dict]:
    rows = [json.loads(line) for line in (HERE / "results" / f"{name}.jsonl").open()]
    return [r for r in rows if r.get("off_joint_mm", 0) <= 4]                    # the others rolled out of their joint


def table(head: list[str], rows: list[list]) -> str:
    return "\n".join("| " + " | ".join(map(str, r)) + " |" for r in [head, ["---"] * len(head), *rows])


def score(rows: list[dict]) -> str:
    return f"{sum(r['success'] and r['attempts'] == 1 for r in rows)} / {sum(r['success'] for r in rows)}"


def pick_code() -> str:
    """The real arm's code, and below it what the rows were made with."""
    rows, out = load("real_arm_code"), []
    for key in dict.fromkeys((r["tool"], r["arm"]) for r in rows):
        x = [r for r in rows if (r["tool"], r["arm"]) == key]
        play = "+".join(n for n, p in zip(("turret", "shoulder", "elbow", "wrist", "roll"), x[0]["play_deg"]) if p)
        out.append([key[0], x[0]["elbow_servos"], "yes" if x[0]["cords"] else "no", play, sum(r["binned"] and r["tries"] == 1 for r in x),
                    sum(r["binned"] for r in x), len(x), f"{np.mean([r['time'] for r in x]):.1f} s"])
    one = {k: {str(r[k]) for r in rows} for k in ("model", "arms", "ground", "code")}
    if any(len(v) > 1 for v in one.values()):
        raise ValueError(f"rows made with different settings: {one}")
    seeds = sorted({r["seed"] for r in rows})
    return table(["Hand", "Elbow servos", "Cords", "Joints with open play", "First try", "Within 3", "Butts", "Mean time"], out) + \
        "\n\nMade with: " + ", ".join(f"{k} {v.pop()}" for k, v in one.items()) + f", seeds {seeds[0]} to {seeds[-1]}."


def needles() -> str:
    rows = load("needles")
    cols = [(t, c) for c in ("shut, 1 look", "open, 1 look") for t in ("tweezer", "needles + V")]
    cell = lambda s, t, c: [r for r in rows if (r["tool"], r["case"]) == (t, c) and r["surface"] in s]  # noqa: E731
    lines = [[SURFACES[s]] + [score(cell([s], *c)) for c in cols] for s in SURFACES]
    lines.append([f"**All {len(cell(SURFACES, *cols[0]))}**"] + [score(cell(SURFACES, *c)) for c in cols])
    return table(["Butt", "Tweezer", "Needles with V guide", "Tweezer, play open", "Needles, play open"], lines)


def arm_errors() -> str:
    rows, out = load("arm_errors"), []
    for c, name in ERRORS.items():
        x = [r for r in rows if r["case"] == c]
        off = np.percentile([np.hypot(r["across_mm"], r["along_mm"]) for r in x if r["across_mm"] is not None], 95)
        out.append([name, sum(r["success"] for r in x), len(x), f"{off:.1f} mm"])
    return table(["Arm", "Picked", "Butts", "Tip error, 95%"], out)


def cheaper_arm() -> str:
    rows = load("cheaper_arm")
    return table(["Arm", "Tweezer", "Needles with V guide", "Butts"], [
        [n, *(score([r for r in rows if r["case"] == c and r["tool"].startswith(t)]) for t in ("tweezer", "needles")),
         sum(r["case"] == c and r["tool"] == "tweezer" for r in rows)]
        for c, n in (("field arm", "Field arm"), ("no cords, one elbow", "No cords, one elbow servo"))])


def more_picks() -> str:
    """Slow mode."""
    out = []
    for name, what in (("slow_mode", "slow mode"),):
        rows = load(name)
        for g in dict.fromkeys(r["ground"] for r in rows):
            for t in ("tweezer", "needles"):
                x = [r for r in rows if (r["ground"], r["tool"]) == (g, t)]
                out.append([what, {"pavers": "paving stones", "sidewalk": "flat concrete"}[g], t, sum(r["binned"] and r["tries"] == 1 for r in x),
                            sum(r["binned"] for r in x), len(x), f"{np.mean([r['time'] for r in x]):.1f} s"])
    return table(["Run", "Ground", "Hand", "First try", "Within 3", "Butts", "Mean time"], out)


def camera_loop() -> str:
    """The main figure: the picker finds the butt in rendered pictures."""
    rows = load("camera_loop")
    made = {k: {str(r[k]) for r in rows} for k in ("model", "arms", "look", "search", "code")}
    if any(len(v) > 1 for v in made.values()):
        raise ValueError(f"rows made with different settings: {made}")
    out = []
    for t, g in dict.fromkeys((r["hand"], r["ground"]) for r in rows):
        x = [r for r in rows if (r["hand"], r["ground"]) == (t, g)]
        out.append([t, {"pavers": "paving stones", "sidewalk": "flat concrete"}[g], sum(r["binned"] and r["tries"] == 1 for r in x),
                    sum(r["binned"] for r in x), len(x), f"{np.mean([r['time'] for r in x]):.1f} s"])
    seeds = sorted({r["seed"] for r in rows})
    return table(["Hand", "Ground", "First try", "Within 3", "Butts", "Mean time"], out) + "\n\nMade with: " + \
        ", ".join(f"{k} {v.pop()}" for k, v in made.items()) + f", seeds {seeds[0]} to {seeds[-1]}."


def trash() -> str:
    """The rake on general trash."""
    rows, out = load("trash"), []
    joints, rated = ("turret", "shoulder", "elbow", "wrist", "roll"), np.array([.98, 1.96, 1.96, .98, .98])
    made = {k: {str(r[k]) for r in rows} for k in ("model", "arms", "code")}
    if any(len(v) > 1 for v in made.values()):
        raise ValueError(f"rows made with different settings: {made}")
    for k, g in dict.fromkeys((r["kind"], r["ground"]) for r in rows):
        x = [r for r in rows if (r["kind"], r["ground"]) == (k, g)]
        peak = 100 * np.max([r["peak"] for r in x], axis=0) / rated
        out.append([k, {"pavers": "paving stones", "sidewalk": "flat concrete"}[g], sum(r["picked"] and r["tries"] == 1 for r in x),
                    sum(r["picked"] for r in x), len(x), f"{np.mean([r['time'] for r in x]):.1f} s", *(f"{p:.0f}%" for p in peak)])
    mean = 100 * np.mean([r["mean"] for r in rows], axis=0) / rated
    seeds = sorted({r["seed"] for r in rows})
    return table(["Item", "Ground", "First try", "Within 3", "Items", "Mean time", *(f"Peak, {j}" for j in joints)], out) + \
        "\n\nMean load over a pick: " + ", ".join(f"{j} {m:.0f}%" for j, m in zip(joints, mean)) + ". Made with: " + \
        ", ".join(f"{k} {v.pop()}" for k, v in made.items()) + f", seeds {seeds[0]} to {seeds[-1]}."


def cracks() -> str:
    rows, out = load("cracks"), []
    made = {k: {str(r[k]) for r in rows} for k in ("model", "arms", "code")}
    if any(len(v) > 1 for v in made.values()):
        raise ValueError(f"rows made with different settings: {made}")
    names = {"two looks": "tip camera from two places", "body camera": "body camera", "unknown": "not at all"}
    for d in dict.fromkeys(r["depth"] for r in rows):
        for lo, hi, what in ((0, 15, "under 15 mm"), (15, 20, "15 to 20 mm"), (20, 99, "over 20 mm")):
            x = [r for r in rows if r["depth"] == d and lo <= r["width_mm"] < hi]
            out.append([names[d], what, sum(r["binned"] and r["tries"] == 1 for r in x), sum(r["binned"] for r in x), len(x), f"{np.mean([r['time'] for r in x]):.1f} s"])
    seeds = sorted({r["seed"] for r in rows})
    return table(["How the depth is known", "Crack width", "First try", "Within 3", "Butts", "Mean time"], out) + "\n\nMade with: " + \
        ", ".join(f"{k} {v.pop()}" for k, v in made.items()) + f", seeds {seeds[0]} to {seeds[-1]}."


def ground_height() -> str:
    """The same butts with and without the ground height felt at the butts before."""
    rows, out = load("ground_height"), []
    ok = lambda r: r["binned"] and r["tries"] == 1  # noqa: E731
    for g, what in (("pavers", "paving stones"), ("sidewalk", "flat concrete")):
        a, b = ({r["seed"]: r for r in rows if r["ground"] == g and r["remember"] == m} for m in (False, True))
        out.append([what, sum(map(ok, a.values())), sum(map(ok, b.values())), sum(ok(a[k]) and not ok(b[k]) for k in a),
                    sum(ok(b[k]) and not ok(a[k]) for k in a), len(a)])
    return table(["Ground", "First try, height unknown", "First try, height remembered", "Lost by remembering", "Gained", "Butts"], out)


def street() -> str:
    """The camera in the loop on the Israeli pavement."""
    rows, out = load("street"), []
    if len({r["code"] for r in rows}) > 1:
        raise ValueError("rows made with different code")
    for h in ("tweezer", "needles"):
        x = [r for r in rows if r["hand"] == h]
        out.append([h, sum(r["binned"] and r["tries"] == 1 for r in x), sum(r["binned"] for r in x), sum(len(r["wrong"]) for r in x), len(x),
                    f"{np.mean([r['time'] for r in x]):.1f} s"])
    return table(["Hand", "First try", "Within 3", "Wrong things in the tin", "Butts", "Mean time"], out)


def field_test(name: str = "field_test") -> str:
    rows, out = load(name), []
    if len({r["code"] for r in rows}) > 1:
        raise ValueError("rows made with different code")
    names = {("photos", False): "real photos, one picture", ("photos", True): "real photos, one picture", ("rolling", True): "rendered, 7 pictures averaged",
             ("more", True): "the same, half as many mistakes again", ("perfect", True): "sees every butt, no false alarms"}
    for (c, check), what in names.items():
        if not any(r["case"] == c and r["check"] == check for r in rows):
            continue
        runs = [[r for r in rows if r["case"] == c and r["check"] == check and r["run"] == n] for n in sorted({r["run"] for r in rows})]
        x = [r for rs in runs for r in rs]
        butts = [r for r in x if r["kind"].startswith("butt")]
        done = [sum(r["binned"] for r in rs) for rs in runs]
        away = sum(not r["binned"] and r["reasons"][-1:] == ["not a butt"] for r in butts)
        minutes = [sum(r["time"] for r in rs) / 60 + rs[0]["drive_s"] / 60 for rs in runs]
        out.append([what, "yes" if check else "no", ", ".join(map(str, done)), 50 * len(runs) - len(butts), away, len(butts) - sum(done) - away,
                    len(x) - len(butts), sum(len(r["wrong"]) for r in x), f"{min(minutes):.0f} to {max(minutes):.0f}"])
    return table(["Body camera's detector", "Butt check", "Butts in the tin, of 50", "Not seen", "Turned away", "Missed by the arm", "False alarms",
                  "Wrong things in the tin", "Minutes"], out)


def two_looks() -> str:
    return field_test("field_test_two_looks")


TABLES = {"two_looks": two_looks, "street": street, "field_test": field_test, "ground_height": ground_height, "cracks": cracks, "trash": trash, "camera_loop": camera_loop, "more_picks": more_picks, "pick_code": pick_code, "needles": needles, "arm_errors": arm_errors, "cheaper_arm": cheaper_arm}


def fill(text: str) -> str:
    return re.sub(r"(<!-- table (\w+) -->\n).*?(\n<!-- end -->)", lambda m: m[1] + TABLES[m[2]]() + m[3], text, flags=re.S)


if __name__ == "__main__":
    readme = HERE / "README.md"
    readme.write_text(fill(readme.read_text()))
