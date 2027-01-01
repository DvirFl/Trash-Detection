"""The drawn parts fit together and the arm can hold itself up. Needs build123d and python-fcl."""
import pytest

pytest.importorskip("build123d")
pytest.importorskip("fcl")
from cad import check  # noqa: E402
from cad.build import PARTS  # noqa: E402


def test_every_part_is_one_valid_solid_that_fits_a_220_mm_printer():
    for name, (make, *_) in PARTS.items():
        p = make()
        assert p.is_valid and len(p.solids()) == 1, name
        assert max(p.bounding_box().size) < 220, name


def test_parts_fit_and_loads_are_within_the_rating():
    r = check.report()
    assert r["overlaps"] == [] and r["hits"] == set()
    assert max(v for (s, _), v in r["peak"].items() if s != "no springs") < 1


@pytest.mark.parametrize("travel", [0, 0.8, 5, 15])
def test_pinion_and_racks_mesh_without_overlap(travel):
    from math import degrees

    from build123d import Pos, Rot
    from cad import tweezer as z
    gear = Pos(z.XP, 0, 0) * Rot(0, 0, degrees(travel / z.RP)) * Pos(-z.XP, 0, 0) * z.pinion()
    for jaw, side in ((z.jaw(), 1), (z.jaw_right(), -1)):
        common = gear.intersect(Pos(0, side * travel, 0) * jaw)
        assert sum(s.volume for k in (common or []) for s in k.solids()) < 0.5
