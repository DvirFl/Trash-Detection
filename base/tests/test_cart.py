import sys
from itertools import combinations
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cart"))
import cart as c  # noqa: E402


def test_nothing_overlaps():
    assert not c.overlaps()


def test_mount_is_stiff():
    ribs, plate, sag = c.deck_tilt()
    assert sag + (ribs + plate) * 50 < 0.5
    assert (ribs + plate) * 600 < 1.0


def test_does_not_tip():
    for extra in c.LOADS.values():
        assert min(c.stability(extra)[1]) > 15


def test_cut_plan_matches_parts():
    import draw
    sheet = draw.SHEET
    for a, b in combinations(sheet, 2):
        assert not (a[1] < b[1] + b[3] and b[1] < a[1] + a[3] and a[2] < b[2] + b[4] and b[2] < a[2] + a[4]), (a, b)
    sizes = [tuple(sorted(s[3:], reverse=True)) for s in sheet]
    assert {k: sizes.count(k) for k in sizes} == {k: n for k, (n, _) in c.cut_list().items()}
