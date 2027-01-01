# Correcting the aim with a small camera at the tip

Two tools are planned: **two angled needles with a V guide** (the main one, tolerates about 6 mm across if the V works as hoped, which is still being
checked), and the tweezer (3 mm). All errors here are 95 % values. Nothing has been measured on a real arm.

**Finding the butt up close** (`outline.py`): its place is already known within 15 mm, so its outline is found by colour against the pavement,
backed up by the detector. After that it is only followed from picture to picture. On butts in real photos, scaled to this camera's view (`scripts/close_up.py`),
right places:

| | Photos | As photographed | Hard sun and the jaws' shadow, drawn in |
|---|---|---|---|
| Outline alone, photos it was **not** tuned on | 117 butts | 73 % | 59 % |
| Outline alone, photos it was tuned on | 93 | 76 % | 57 % |
| Detector alone, photos it never saw | 93 | 58 % | 60 % |
| Both together, outline tuned on these | 93 | 83 % | 68 % |
| Followed down without losing it, once found | 117 | 100 % | 92 % |

The detector was trained on the 117, so "both together" has no clean figure yet; the close-up clips will give one.
Right means within 3 mm across and 7 mm along. In 9 to 24 % of the tries the outline gave a wrong place (6 to 13 % with both together), which the check after landing may not catch.
The way down is made from one photo, moved, turned and enlarged, so real clips are needed to confirm the last row.

**Hitting the filter** (`outline.filter_part`, `scripts/filter_end.py`): looks for cork colour against white paper, or for the end away from the ash. Scored on 63
butts it was not tuned on, filter spans labelled by eye by Claude. Another 11 or so were all white or unclear and are left out; there it aims at the middle.

| | Result |
|---|---|
| Needles land on the filter, 2 mm or more from its end, arm error included | 98 % (95 % if they simply aim at the butt's middle) |
| The same with 5 mm to spare | 89 % (83 %) |
| Distance from the filter's middle, picture only | 0.9 mm median, 4.8 mm at 95 % |
| Which end is the filter (39 butts with a visible other end) | right 56 to 58 %, wrong 8 to 9 %, not told about 35 % |

**Most butts in these photos are burnt down almost to the filter, so their middle is on it.** The wrong end is therefore mostly harmless, but don't use the
direction alone. Longer stubs, common in some places, would make this harder.

**Coming down** (`servo.py`): the camera is fixed to the hand, so the point where the jaws close stays on one line in its picture.

- `Glide` corrects while the jaws go down, 15 pictures per second, and allows for pictures that arrive late. It waits 3 mm up until the butt lies
  between the jaws, lands, checks, and lifts and lands again if needed.
- `guide` stops for each look. Slower, slightly more exact. Use it as the second try.

**Expected error when the jaws close** (`scripts/aim_error.py`, arm v1.4, kinematics only, no bending or contact, nothing measured on a real arm).
"Across" is the direction in which the jaws close, and the one that matters. 95 % values. Delay from light to result 0.12 s, servo lag 0.1 s
(both estimates; with 0.2 and 0.15 s it takes 0.3 s longer and is as exact).

| Joints, all with springs | No camera, across | `Glide`, across | Time | Gave up |
|---|---|---|---|---|
| Play as published (0.43 deg STS3250, 0.87 deg ST3215) | 7.6 mm | **3.1 mm** | 2.0 s | 2 % |
| The same, and servos ignore moves under 0.9 deg (ST3215) and 0.45 deg (STS3250) | 9.5 mm | **3.2 mm** | 2.4 s | 12 % |
| 0.9 deg play and 0.9 deg dead band in every joint | 8.0 mm | **3.2 mm** | 2.5 s | 15 % |

- With a cord on the turret and a controller that adds up small moves (0.2 deg of dead band left): 3.3 mm, 2.1 s, gave up 6 %.
- `guide` reaches 2.9 mm in 4 to 5 s. Accepting only 1.5 mm after landing brings `Glide` to 2.8 to 3.0 mm, but it gives up more often (5 to 20 %).
- In hard sun, with the detector's larger error there: 3.7 mm.
- **For needles** (6 mm across), landing may accept 4 mm: 3.9 mm across, 4.7 mm along, 1.5 s, gave up under 0.5 % with the cord and that controller; 4.6 mm, 1.8 s and
  0.5 % without them. If servos ignore moves up to 0.9 deg to either side: 4.7 mm across but 14 mm along, and 6 % gave up, so the controller is needed.
- "Gave up" means a new approach, not a wrong grip.

**Springs or another steady pull against the play.** How far the full play of one joint moves the tips at 0.5 m reach: elbow 7.1 mm, shoulder 3.2 mm sideways and 2.9 mm up or down,
turret 2.9 mm, wrist 2.6 mm, roll 0.9 deg of turn only. So the elbow comes first, then shoulder, turret and wrist. The roll needs none.

**The jaws' shadow.** An LED ring does little in full sun, by calculation: shaded ground still gets about 25,000 lux from the sky, and a 1 W
ring gives roughly 4,000 lux at 15 cm. It would take a 5 W ring with narrow lenses to match the shade. Cheaper: a short fixed exposure set
for the sunny ground, and the two steps above. Keep a small ring as an option for dusk.

**Using it on the arm** (`pick.py`): `Picker.step(picture, joints, taken, now)` returns the next joint positions and the small move to get there.
`run` does the whole pick. What the real arm's code must supply:

```python
class Servos:
    def read(self): ...          # joint positions, rad: turret, upper, fore, wrist, roll
    def write(self, q): ...      # where to go

def take_picture(): ...          # newest picture, and when it was taken (same clock as time.monotonic)

picker = Picker(hand_camera, ArmKinematics(arm, gripper, ik.solve, ground=z), start=(x, y, yaw))
servos.write(picker.first())     # then wait until the arm rests
end = run(picker, take_picture, servos, Recorder("picks/0001", start=(x, y, yaw)))
```

- It ends with `ready` (close the tool) or `gave up` and a reason: butt not found or lost, blocked joint, out of reach, landing keeps slipping, too slow.
- The servo code must add up small moves that the servo ignores, and keep its own limits for load, heat and the stop button. `pick.py` has none of these.
- Every picture, joint reading and move is saved. `replay(folder, Picker(...))` runs a recorded pick again, for example with changed settings.
- Tested with a made-up tool, drawn pictures, a dead band and a 5 mm calibration error. Not yet with a real arm, real pictures in motion, or contact.

**Mount** (arm thread's design): lens 45 mm from the tool's axis and about 100 mm from the needle tips (140 mm for the rake), tilted towards the tips,
fixed to the part that turns with the tool. That is the maker's shortest focus. Lock the focus at about 11 cm: by calculation the blur then stays
under 0.2 mm from 10 to 13 cm, and the picture covers about 125 x 70 mm.

**With the field arm's figures** (ST3215 in every joint, 0.87 deg play, 0.26 deg of dead band left by the controller, needles, landing accepted at 4 mm), 95 %:

| | Across | Along | Gave up |
|---|---|---|---|
| Servo pairs pushed against each other, cords on turret and wrist | 3.0 mm | 3.3 mm | 0 % |
| The same, butt hidden for the last 5 mm / 10 mm | 3.1 / 3.2 mm | 3.3 / 3.4 mm | 1 / 2 % |
| No push | 4.4 mm | 8.8 mm | 0.4 % |
| No push, hidden for the last 5 mm / 10 mm | 6.0 / 5.7 mm | 9.1 / 9.6 mm | 1 / 9 % |

**So the push matters, and the V guide may hide the butt at the end** (set `Settings.blind`), as long as the push works. Sag under load is not in this model.

**Cameras** (seen January 2027, focus from 10 cm; the lens sits 10 to 14 cm from the tips):

| Camera | Price | Size | For |
|---|---|---|---|
| [Raspberry Pi Camera Module 3](https://www.pishop.us/product/raspberry-pi-camera-module-3/) | $29.25 | 25 x 24 x 11.5 mm | not for the Jetson: the [free driver](https://developer.ridgerun.com/wiki/index.php/Raspberry_Pi_Camera_Module_3_IMX708_Linux_driver_for_Jetson) needs a kernel build, has one mode (14 pictures per second), and lists no focus control |
| [Arducam IMX219 autofocus, USB](https://www.arducam.com/4k-8mp-imx219-autofocus-usb-camera-module-with-microphone-1080p-mini-uvc-usb2-0-webcam-standard-module.html) | $34.99 | 38 x 38 mm | 1080p at 30 per second; round USB cable, focus can be locked in software |

**Take the USB one.** It works as a standard webcam, and its cable survives a turning wrist better. No page gives its weight: plan 20 g with cable
(a guess) and weigh it. One shop says it focuses from 4 cm, the maker says 10 cm, so 10 cm is the limit. Lock the focus.
The RealSense D405 ($325) is only worth it later, for butts deep in cracks.
