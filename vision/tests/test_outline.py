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
