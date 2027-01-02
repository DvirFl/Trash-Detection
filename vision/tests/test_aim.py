import numpy as np
import cv2

from rover_vision.calibrate import COLS, CROSSES, ROWS, SQUARE, Lens, draw, solve
from rover_vision.camera import Camera
from rover_vision.servo import HandCamera, Look, centre, guide


def picture(cam, lens, at, turn):
    """The printed page, lying flat at `at` on the ground z = 0 of the tool frame."""
    page = draw(150)
    k = 150 / 0.0254
    x0, y0 = (page.shape[1] - round(COLS * SQUARE * k)) // 2, round(0.018 * k)
    c, s = np.cos(turn), np.sin(turn)
    place = lambda p: np.column_stack([at[0] + c * p[:, 0] + s * p[:, 1], at[1] + s * p[:, 0] - c * p[:, 1], np.zeros(len(p))])
    page_px = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32) * page.shape[::-1]
    H = cv2.getPerspectiveTransform(page_px.astype(np.float32), cam.project(place((page_px - [x0, y0]) / k))[0].astype(np.float32))
    img = cv2.warpPerspective(page, H, (lens.width, lens.height), flags=cv2.INTER_AREA, borderValue=120)
    return cv2.GaussianBlur(img, (3, 3), 0), {n: place(np.array([q]) * SQUARE)[0] for n, q in CROSSES.items()}


def test_camera_is_found_from_touched_crosses():
    rng = np.random.default_rng(0)
    cam = Camera.mast(pos=(0.02, -0.03, 0.77)).perturbed(np.radians([1.5, -2, 3]), 0)
    lens = Lens(cam.width, cam.height, cam.f, cam.f, *cam.c)
    shots = []
    for at, turn in (((0.45, 0.1), 0.2), ((0.60, 0.25), 1.4)):
        img, crosses = picture(cam, lens, at, turn)
        shots.append((img, {n: p + rng.normal(0, 0.0005, 3) for n, p in crosses.items()}))
    r = solve(shots, lens)
    assert r.rms_mm < 1.5 and r.left_out_mm < 3
    spot = np.array([[0.5, -0.1, 0.0]])
    assert np.linalg.norm(r.camera().on_plane(cam.project(spot)[0], np.array([0, 0, 1.0]), 0.0) - spot) < 0.003


def test_hand_camera_learns_its_mounting():
    real = HandCamera(1478, (960, 540), tilt=np.radians(21), turn=0.02, lean=-0.02)
    h = np.linspace(0.005, 0.06, 6)
    cam = HandCamera(1478, (960, 540)).calibrate(real.to_pixel(np.column_stack([np.zeros((6, 2)), -h])), h)
    p = np.array([[0.006, -0.004, -0.03]])
    assert np.linalg.norm(cam.to_ground(real.to_pixel(p), 0.03) - p[:, :2]) < 5e-4


def test_centring_settles_or_gives_up():
    at, yaw = np.array([0.009, -0.006]), [0.4]

    def move(xy, turn):
        at[:] -= 0.8 * np.array(xy)                # an arm that moves less than it is told to
        yaw[0] -= turn
    aim = centre(lambda: Look(at.copy(), yaw[0]), move)
    assert aim.ok and abs(at[1]) < 0.0015 and abs(at[0]) < 0.003
    at[:] = 0.05, 0.0
    assert not centre(lambda: Look(at.copy(), 0.0), move).ok
    assert centre(lambda: None, move).reason == "item not in view"


def test_far_part_keeps_full_detail():
    from rover_vision.detect import FarNear, near_row
    from rover_vision.types import Detection
    cam = Camera.mast(4056, 3040)
    img = np.zeros((3040, 4056, 3), np.uint8)
    marks = [(1000, 600), (3000, 1300), (2000, 2600)]
    for m in marks:
        cv2.circle(img, m, 20, (255, 255, 255), -1)

    def blobs(view):
        n, _, stats, at = cv2.connectedComponentsWithStats((view[..., 0] > 128).astype(np.uint8))
        return [Detection(np.array([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], np.float32), 0.9, "cigarette_butt")
                for x, y, w, h, _ in stats[1:]]
    found = sorted(tuple(d.centre) for d in FarNear(blobs, near_row(cam))(img))
    assert len(found) == 3 and np.abs(np.array(found) - sorted(marks)).max() < 3


def test_guide_lifts_and_lands_again_after_a_shift():
    at, heights = np.array([0.004, 0.006]), []

    def lower(h):
        heights.append(h)
        if h == 0 and heights.count(0) == 1:
            at[1] += 0.005                         # the first landing pushes the jaws aside

    def move(xy, turn):
        at[:] -= xy
    aim = guide(lambda: Look(at.copy(), 0.0), move, lower)
    assert aim.ok and abs(at[1]) < 0.0025 and heights.count(0) == 2
