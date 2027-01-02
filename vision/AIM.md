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

- `ready` means **aimed**, not "the tool may close". The pick sequence decides that, and needs the foot sensor pressed as well. With the butt hidden at the end, `ready` rests on the last picture that showed it.
- Pass the foot sensor as `run(..., foot=...)` or `step(..., pressed=...)`. Once pressed, no sideways move. If the landing is off by more than `land`, it lifts straight up until clear, and only then corrects.
- It ends with `ready` or `gave up` and a reason: butt not found or lost, blocked joint, out of reach, landing keeps slipping, ground not where expected, too slow.
- The servo code closes small errors that the servo ignores (then set `controller=True`), and keeps its own limits for load, heat and the stop button. `pick.py` has none of these.
- Every picture, joint reading and move is saved. `replay(folder, Picker(...))` runs a recorded pick again, for example with changed settings.
- Tested with a made-up tool, drawn pictures, a dead band and a 5 mm calibration error. Not yet with a real arm, real pictures in motion, or contact.

**Mount** (arm thread's design): lens 45 mm from the tool's axis and about 100 mm from the needle tips (140 mm for the rake), tilted towards the tips,
fixed to the part that turns with the tool. That is the maker's shortest focus. Lock the focus at about 11 cm: by calculation the blur then stays
under 0.2 mm from 10 to 13 cm, and the picture covers about 125 x 70 mm.

**With the field arm's figures** (ST3215 in every joint: 0.87 deg play, 0.88 deg dead band, of which a controller leaves 0.26; needles, landing accepted at 3 mm), 95 %:

| Butt visible until | the ground, across / along | 12 mm above it, across / along |
|---|---|---|
| Servo pairs pushed against each other, cords, controller | 2.5 / 3.2 mm | 2.4 / 3.1 mm |
| The same without a controller for small moves | 4.3 / 4.5 mm | 5.2 / 6.1 mm |
| Controller, but no push | 4.4 / 5.7 mm | 5.1 / 6.8 mm |

Time 1.7 to 2.1 s, gave up in at most 0.5 % of tries, hardly any second landing (1.03 on average at most). The foot hides the butt below 12 mm
(arm thread's drawing): set `Settings.blind = 0.012`. Sag under load and contact are not in this model.

**So both the push and the controller are needed.** The V needs about 4 mm across or better.

**One look instead (the default in the pick sequence):** `Settings(looks=4, height=0.025)` averages 4 pictures at 25 mm, corrects once, waits until the joints have
stopped and reports `ready` up there. The way down by feel belongs to the pick sequence. In the simulation with sag and dead band, an earlier `Glide`
(before the foot sensor and `controller=True`) gripped with the tweezer on the first try in 133 of 185 cases, one look in 174. In that simulation the aim is about 7 mm across,
so the table above, without sag, is too good. In 200 drawn picks, before the way down (95 %, across): 0.6 mm with a controller, 3.1 mm without; 1 was not found.

**The hand in its own picture.** From 25 mm up the needle hand hides part of the butt. `hand_mask.py` makes a mask of the hand from 10 or more pictures of the
empty hand over changing ground, in even light; `replace(camera, hand=mask)` leaves those pixels out. Measured with the drawn hands rendered over 117 photos of real
butts that nothing was tuned on, with hard sun and the hand's shadow. Right means within 3 mm across, 7 mm along and 25 deg:

| | Before | Now, no mask | Now, with mask |
|---|---|---|---|
| Tweezer, from 25 / 60 mm | 73 / 70 % | 84 / 84 % | 84 / 84 % |
| Needles, from 25 / 60 mm | 27 / 74 % | 68 / 85 % | 78 / 85 % |

So look from 40 to 60 mm. The mask is then a safeguard. The other gains: white and cork parts are joined by colour, shadows and joints count less, and the filter is
still found when a shadow edge crosses it.

**Things that touch the butt** are now cut off, and a butt's end is no longer guessed past the finger that hides it. With the lens aimed 45 mm below the tips and the mask,
average of both hands from 40 and 60 mm: 82 to 87 % right on 59 butts (28 photos) that nothing was tuned on. They are the second half of the 117 above; the misses of the first half were looked at.
In the camera loop, 100 new butts per hand (seeds 9000 to 9049, look from 40 mm): tweezer 97 first tries, needles 92. What is left: blades and reeds across the butt, two butts side by side,
and some wrong labels (a cigarette packet, a patch with many butts).

**Needles and height.** Their lens looks from the side, so an error in the arm's height moves the aim across the butt by about 0.35 of it. In the simulation the height is off by 4.4 mm (1 sigma).
Told the height within 1 mm, first tries went from 86 to 90 of 100. So keep `picker.floor` from one pick to the next instead of starting at 0.
On one simulated arm it changes by only 0.3 to 0.6 mm from pick to pick on concrete and 1.8 mm on paving stones; a cart that tilts at each stop is not in that model. With the needles set
`Settings(foot=0.0065)`: the V guide touches 6.5 mm before the tips would, and the learned ground would otherwise be that much too high. Turning the needles along the filter of a
bent butt was tried and dropped: 40 of 58 first tries, against 44 without.

**Is it a butt at all?** `Picker(..., check=ButtCheck())` looks at the first picture, before the grab ([butt_check.py](rover_vision/butt_check.py), 3 ms). It gives up with "not a butt".
One look decides, at the "no" limit below. With `limits=TWO_LOOKS` it can also give up with "not sure that it is a butt": then look again from the other side with a new
`Picker(..., before=old.score)`, which decides on the mean. In the simulation that took 7 s and turned only 1 of 6 unsure butts into a yes, and 3 of 9 look-alikes, so it is off. Real photos behind the drawn hands, kept out of training:

| One look | Real butts turned away (432 pictures) | Other ground let through | The detector's own mistakes let through (13 photos) |
|---|---|---|---|
| **"no" only (in use)** | 1.6 % | 4.8 % | 34 % |
| Middle limit | 2.1 % | 2.6 % | 26 % |
| "yes" only | 3.5 % | 1.0 % | 17 % |

With a second view of the same photo when unsure: 1.9 %, 1.3 % and 26 %. Two views of one photo are more alike than two real looks.
White, dirty and crushed butts are among them. The goals were 3 % and 10 %: met on ordinary ground, not on the things that already fooled the detector (road marks, bars on a manhole cover,
pale bark). In the simulated street, which it was not trained on: of 48 butts 38 yes, 9 unsure, 1 no (a flat, crushed one); of 48 look-alikes 4 yes, 6 unsure, 38 no. The simulated twigs are smooth, brown and rounded, like a filter without paper.
More real butts would help most: it learned from about 180. Train: `scripts/tip_photos.py`, then `scripts/train_check.py`.

**What to aim at:** `Settings(part="filter")` for needles, `part="middle"` for the tweezer, which otherwise grips one end. This was the main cause of its misses.
With it, and all of the above, the tweezer picked 98 of 100 new butts at the first try in the simulation with the camera in the loop (seeds 7000 to 7049, paving and
concrete), instead of 84. Without mask, and with the lens aimed at the tips, 96. The simulated pictures are not photorealistic.

**Mount.** Aim the lens about 45 mm below the tips, not at them. From 60 mm up the butt is then no longer at the picture's lower edge. On the needle hand the lens sits beside
the butt: turn `HandCamera` by 90 deg (`lens` and `turn`), so that its x axis runs along the butt. Hand colour: matt dark grey, never orange or white.

**The controller and the aiming must not correct the same error.** Without care they overshoot. With `Settings(controller=True)` the butt is placed
relative to where the joint readings say the hand was, so the aiming only corrects what the readings cannot see. In 200 drawn picks with
the butt hidden below 12 mm and the ground up to several mm off (95 %, across): controller and aiming by commands 2.8 mm, by readings 1.1 mm, no controller 2.0 mm.
The controller must stop adding while the foot is on the ground.

**Cameras** (seen January 2027, focus from 10 cm; the lens sits 10 to 14 cm from the tips):

| Camera | Price | Size | For |
|---|---|---|---|
| [Raspberry Pi Camera Module 3](https://www.pishop.us/product/raspberry-pi-camera-module-3/) | $29.25 | 25 x 24 x 11.5 mm | not for the Jetson: the [free driver](https://developer.ridgerun.com/wiki/index.php/Raspberry_Pi_Camera_Module_3_IMX708_Linux_driver_for_Jetson) needs a kernel build, has one mode (14 pictures per second), and lists no focus control |
| [Arducam IMX219 autofocus, USB](https://www.arducam.com/4k-8mp-imx219-autofocus-usb-camera-module-with-microphone-1080p-mini-uvc-usb2-0-webcam-standard-module.html) | $34.99 | 38 x 38 mm | 1080p at 30 per second; round USB cable, focus can be locked in software |

**Take the USB one.** It works as a standard webcam, and its cable survives a turning wrist better. No page gives its weight: plan 20 g with cable
(a guess) and weigh it. One shop says it focuses from 4 cm, the maker says 10 cm, so 10 cm is the limit. Lock the focus.
The RealSense D405 ($325) is only worth it later, for butts deep in cracks.
