import cv2
import numpy as np

from rover_vision.outline import Follow, filter_part, find
from rover_vision.servo import Glide, Look


def scene(at, angle, seed=0, scale=5.0):
    """A cork-and-white butt, 27 x 8 mm, on speckled paving."""
    rng = np.random.default_rng(seed)
    img = np.clip(cv2.GaussianBlur(rng.normal(128, 40, (600, 600, 1)), (0, 0), 2)[..., None] * [0.95, 1, 1.02], 0, 255).astype(np.uint8)
    u = np.array([np.cos(angle), np.sin(angle)])
    for a, b, colour in ((-13.5, 7.5, (225, 230, 235)), (-13.5, -3, (70, 140, 205))):
        mid = at + u * (a + b) / 2 * scale
        cv2.fillPoly(img, [cv2.boxPoints((tuple(map(float, mid)), ((b - a) * scale, 8 * scale), np.degrees(angle))).astype(np.int32)], colour)
    return img


def test_outline_finds_the_item_from_a_wrong_start():
    at = np.array([310.0, 290.0]) - [0, 0]
    o = find(scene(at, 0.5), at + [45, -30], 5.0)
    assert o and np.linalg.norm(o.centre - at) < 20 and abs(o.yaw - 0.5) < 0.1
    assert abs(o.length / 5 - 21) < 4


def test_follow_survives_a_darker_picture():
    f = Follow(scene(np.array([300.0, 300.0]), 0.5, 1), (300, 300), 5.0)
    later = (scene(np.array([312.0, 291.0]), 0.5, 2) * 0.6).astype(np.uint8)
    at, like = f.update(later, (300, 300), 5.0)
    assert np.linalg.norm(at - [312, 291]) < 4 and like > 0.5


def test_glide_lands_on_the_item_with_late_pictures():
    item, dt = np.array([0.51, 0.208]), 1 / 15
    g = Glide((0.50, 0.20), 0.0, 0.03)
    hand, late = np.array([0.50, 0.20]), []
    for k in range(60):
        late.append((k * dt, Look(item - hand - [0.003, 0.002], 0.0)))           # the arm is 3 and 2 mm off its command
        taken, seen = late[k - 2] if k >= 2 else (k * dt, None)
        xy, _, h, ground = g.step(k * dt, dt, seen, taken)
        hand = hand + 0.5 * (xy - hand)
        if ground:
            break
    assert ground and abs((hand + [0.003, 0.002] - item)[1]) < 0.002 and k * dt < 3


def test_needles_go_to_the_filter():
    at, u = np.array([300.0, 300.0]), np.array([np.cos(0.5), np.sin(0.5)])
    img = scene(at, 0.5)                                   # cork from -13.5 to -3 mm, paper up to 7.5 mm
    box = cv2.boxPoints((tuple(map(float, at + u * -3 * 5)), (21 * 5, 8 * 5), np.degrees(0.5)))
    e = box if np.linalg.norm(box[1] - box[0]) > np.linalg.norm(box[2] - box[1]) else np.roll(box, -1, 0)
    a, b = (e[0] + e[3]) / 2, (e[1] + e[2]) / 2
    f = filter_part(img, e)
    along = ((a + f.at * (b - a)) - at) @ u / 5
    assert f.sure and f.end != 0 and abs(along + 8.25) < 1.5
    assert (f.end < 0) == ((a - b) @ u < 0)


def street(seed=0):
    """A butt with a cork end on paving, 6 px per mm, its own shadow beside it, and a dark hand over one end."""
    rng = np.random.default_rng(seed)
    img = np.clip(cv2.GaussianBlur(rng.normal(130, 40, (540, 720, 3)), (0, 0), 2) + rng.normal(0, 4, (540, 720, 3)), 0, 255).astype(np.uint8)
    cv2.rectangle(img, (285, 300), (450, 325), (45, 45, 45), -1)
    cv2.rectangle(img, (280, 255), (442, 303), (232, 235, 238), -1)
    cv2.rectangle(img, (280, 255), (370, 303), (70, 140, 205), -1)
    return img


def test_finds_a_butt_beside_its_shadow_and_partly_under_the_hand():
    from rover_vision.outline import find
    img = street()
    o = find(img, (375, 262), 6.0)
    assert np.hypot(*(o.centre - [361, 279])) < 9 and abs(np.sin(o.yaw)) < 0.15
    hand = np.zeros(img.shape[:2], bool)
    hand[:330, 405:470] = True
    img[hand] = (20, 20, 20)
    o = find(img, (375, 262), 6.0, hand=hand)
    assert np.hypot(*(o.centre - [361, 279])) < 15 and abs(np.sin(o.yaw)) < 0.15


def test_hand_mask_from_pictures_over_changing_ground():
    from rover_vision.hand_mask import hand_mask
    hand = np.zeros((540, 720), bool)
    hand[:200, 250:470] = True
    hand[200:330, 250:275] = True
    pictures = []
    for k in range(10):
        p = street(seed=k)
        p = np.roll(p, 37 * k, axis=1)
        p[hand] = (40, 90, 200)
        pictures.append(p)
    m = hand_mask(pictures)
    assert m[hand].mean() > 0.97 and m[~hand].mean() < 0.06


def test_a_light_leaf_that_touches_the_butt_is_cut_off():
    at, u = np.array([300.0, 300.0]), np.array([np.cos(0.5), np.sin(0.5)])
    img, v = scene(at, 0.5), np.array([-u[1], u[0]])
    middle = at - 3 * 5 * u                                # the drawn butt is 21 mm long
    cv2.line(img, *(tuple(map(int, middle + 5 * q)) for q in (4 * u + 3 * v, 7 * u + 17 * v)), (222, 228, 232), 12)
    o = find(img, at, 5.0, size=(21.0, 8.0))
    d = (o.centre - middle) / 5
    assert abs(d @ v) < 1.5 and abs(d @ u) < 3 and abs(o.yaw - 0.5) < 0.15


def test_a_short_butt_is_not_drawn_past_a_finger():
    at, u = np.array([300.0, 300.0]), np.array([np.cos(0.5), np.sin(0.5)])
    hand = np.zeros((600, 600), bool)
    x = (np.stack(np.meshgrid(np.arange(600), np.arange(600)), -1) - at) @ u / 5
    hand[(x > 7) & (x < 9)] = True                         # 2 mm wide, over the end of a 21 mm butt: 27 mm would reach past it
    img = scene(at, 0.5)
    img[hand] = 40
    o = find(img, at, 5.0, hand=hand)
    end = (o.centre - at) @ u / 5 + o.length / 10
    assert end < 10.5 and abs(o.length / 5 - 22) < 3
