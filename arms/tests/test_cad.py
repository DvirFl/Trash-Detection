"""The drawn parts fit together, stay clear of the cart, and the arm can hold itself up. Needs build123d and python-fcl."""
from math import degrees

import pytest

pytest.importorskip("build123d")
pytest.importorskip("fcl")
from build123d import Pos, Rot  # noqa: E402

from cad import aim, check, needle as n, rake as k, tweezer as z  # noqa: E402
from cad import hand, joints  # noqa: E402
from cad.build import PARTS  # noqa: E402

from cad.common import FRONT, HORN, SX0, SX1, SY, SZ, box, rod  # noqa: E402


def shared(a, b) -> float:
    x = a.intersect(b)
    return sum(s.volume for p in (x if isinstance(x, list) else [x] if x else []) for s in p.solids())


@pytest.mark.parametrize("name", PARTS)
def test_part_is_one_valid_solid_that_fits_a_220_mm_printer(name):
    p = PARTS[name][0]()
    assert p.is_valid and len(p.solids()) == 1
    assert max(p.bounding_box().size) < 220


@pytest.mark.parametrize("hand", check.HANDS)
def test_arm_fits_the_cart_and_the_camera_sees_the_target(hand):
    r = check.reports()[hand]
    assert (r["overlaps"], r["hits"], r["view"]) == ([], {}, set())


@pytest.mark.parametrize("hand", ["tweezer", "needle"])
def test_arm_holds_a_butt_within_the_servo_rating(hand):
    r = check.reports()[hand]
    assert max(v for (case, _), v in r["peak"].items() if case == "empty can or butt") < 0.95
    assert max(v for (case, _), v in r["rms"].items() if case == "empty can or butt") < 0.6


def test_calculated_aim_suits_each_hand():
    *_, (_, fixed) = aim.steps()
    assert aim.error(fixed)[1] < 5                       # the tweezer forgives 10 mm in simulation
    assert aim.error(aim.full())[1] < 3


@pytest.mark.parametrize("travel", [0, 0.8, 5, 14])
def test_tweezer_racks_mesh(travel):
    gear = Pos(z.XP, 0, 0) * Rot(0, 0, degrees(travel / z.RP)) * Pos(-z.XP, 0, 0) * z.pinion()
    assert shared(gear, Pos(0, travel, 0) * z.jaw()) + shared(gear, Pos(0, -travel, 0) * z.jaw_right()) < 1


@pytest.mark.parametrize("back", [0, 2, 5, 7.5])
def test_needles_slide_without_touching_the_nose_or_each_other(back):
    b = back / n.CO
    move = [n.crosshead(back), n.holder(1, b), n.holder(-1, b), n.needle(1, b), n.needle(-1, b)]
    gear = Pos(z.XP, 0, 0) * Rot(0, 0, degrees(back / z.RP)) * Pos(-z.XP, 0, 0) * z.pinion()
    nose, cover = n.nose(), n.cover()
    assert all(shared(p, nose) + shared(p, cover) < 0.2 for p in move)
    assert shared(move[0], gear) < 0.5 and shared(move[3], move[4]) < 0.05


@pytest.mark.parametrize("pushed", [0, 5, z.FLOAT])
def test_foot_sensor_slides_clear_of_its_magnet(pushed):
    slide = Pos(-pushed, 0, 0) * (z.carriage() + n.nose() + n.cover())
    assert shared(slide, z.magnet_ring()) + shared(slide, z.slide_screws()) < 0.5
    gap = z.magnet().bounding_box().min.X - (Pos(-pushed, 0, 0) * z.sensor()).bounding_box().max.X
    assert gap == pytest.approx(0.9 + pushed)


def test_open_tweezer_clears_the_magnet():
    d = z.TRAVEL[1] - z.TRAVEL[0]
    assert shared(Pos(0, d, 0) * z.jaw(), z.magnet_ring()) < 0.1


def test_elbow_blank_bolts_in_like_a_servo():
    blank, rotor, bearing = joints.blank(), joints.blank_rotor(), rod(16, (0, 0, joints.RECESS - 5), 5) - rod(8, (0, 0, 0), 30)
    envelope = box(SX0, SX1, -SY, SY, -SZ, FRONT)
    assert shared(blank, envelope) == pytest.approx(blank.volume, rel=1e-3)
    assert shared(blank, rotor) + shared(blank, bearing) + shared(rotor, bearing) + shared(rotor, joints.retainer()) < 0.01
    assert rotor.bounding_box().max.Z == pytest.approx(HORN)
    for pose in joints.PAIR[1:]:
        assert shared(pose * blank, joints.pair_housing(tube=25)) < 0.01


@pytest.mark.parametrize("tilt", [-hand.TILT, 0, hand.TILT])
def test_camera_tilts_between_its_arms(tilt):
    target = (z.BLADE[2], 0, 0)
    frame, board = hand.camera_frame(target, tilt=tilt), hand.camera(target, tilt=tilt)
    assert shared(frame, z.base()) + shared(board, z.base()) + shared(board, frame) < 0.01


def test_tweezer_opens_30_mm_and_its_pads_do_not_meet_first():
    assert 2 * (z.TRAVEL[1] - z.TRAVEL[0]) == pytest.approx(30.4)
    lip, pads = z.blade().bounding_box().min.Y, z.pad().bounding_box().min.Y
    assert 0 < lip < pads


def test_needle_tips_stay_inside_the_guide():
    assert max(n.needle(k).bounding_box().max.X for k in (1, -1)) < n.GUIDE - 0.9
    assert max(n.needle(k, n.STROKE / n.CO).bounding_box().max.X for k in (1, -1)) < n.FACE - 1.5


@pytest.mark.parametrize("angle", [0, 5, 11, 25, 45])
def test_rake_jaws_mesh_and_clear_the_frame(angle):
    turn = lambda p, s: Pos(k.PX, s * k.PY, 0) * Rot(0, 0, s * angle) * Pos(-k.PX, -s * k.PY, 0) * p  # noqa: E731
    left, right, frame = turn(k.jaw_left(), 1), turn(k.jaw_right(), -1), k.frame()
    assert shared(left, right) < 0.5 and shared(left, frame) + shared(right, frame) < 0.5
    assert shared(turn(k.wires(True), 1), turn(k.wires(False), -1)) < 0.1


def test_open_tweezer_leaves_the_tip_camera_a_free_view(tmp_path):
    pytest.importorskip("mujoco")
    from cad import tip_view
    scene = tip_view.Scene("tweezer", tip_view.parts("tweezer"), tmp_path)
    try:
        seen, gap = scene.measure(25)
    except Exception as e:                                # no graphics on this machine
        pytest.skip(f"cannot render: {e}")
    assert seen > 0.99 and gap > 20
