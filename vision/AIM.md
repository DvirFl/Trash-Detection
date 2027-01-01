# Correcting the aim with a small camera at the tip

For the printed arm with the tweezer: bring the jaws within 3 mm of the butt's middle. 

**Finding the butt up close** (`outline.py`): its place is already known within 15 mm, so its outline is found by colour against the pavement,
backed up by the detector. After that it is only followed from picture to picture. On 93 butts in real photos, scaled to this camera's view
(`scripts/close_up.py`; the finder's settings were adjusted on these same photos, so expect a little less):

| | As photographed | Hard sun and the jaws' shadow, drawn in |
|---|---|---|
| Detector alone, right place | 58 % | 60 % |
| Outline alone | 76 % | 57 % |
| Both together | 83 % | 68 % |
| Both, for butts that the detector also finds at the body camera's distance (53) | 94 % | 81 % |
| Followed down without losing it, once found | 100 % | 94 % |

Right means within 3 mm across and 7 mm along. With both together, 6 to 13 % of the tries gave a wrong place, which the check after landing may not catch.
The way down is made from one photo, moved, turned and enlarged, so real clips are needed to confirm the last row.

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

- `guide` reaches 2.9 mm in 4 to 5 s. Accepting only 1.5 mm after landing brings `Glide` to 2.8 to 3.0 mm, but it gives up more often (5 to 20 %).
- In hard sun, with the detector's larger error there: 3.7 mm.
- "Gave up" means a new approach, not a wrong grip.

**Springs or another steady pull against the play.** How far the full play of one joint moves the tips at 0.5 m reach: elbow 7.1 mm, shoulder 3.2 mm sideways and 2.9 mm up or down,
turret 2.9 mm, wrist 2.6 mm, roll 0.9 deg of turn only. So the elbow comes first, then shoulder, turret and wrist. The roll needs none.

**The jaws' shadow.** An LED ring does little in full sun, by calculation: shaded ground still gets about 25,000 lux from the sky, and a 1 W
ring gives roughly 4,000 lux at 15 cm. It would take a 5 W ring with narrow lenses to match the shade. Cheaper: a short fixed exposure set
for the sunny ground, and the two steps above. Keep a small ring as an option for dusk.

**Mount:** lens 15 cm from the tips and 45 mm from the tool's axis, in the plane midway between the jaws, tilted 19 deg inwards, fixed to the part
that turns with the jaws. The view from lens to tips must stay clear with the jaws open and closed.

**Cameras** (seen January 2027, focus from 10 cm; the lens sits 15 cm from the tips):

| Camera | Price | Size | For |
|---|---|---|---|
| [Raspberry Pi Camera Module 3](https://www.pishop.us/product/raspberry-pi-camera-module-3/) | $29.25 | 25 x 24 x 11.5 mm | not for the Jetson: the [free driver](https://developer.ridgerun.com/wiki/index.php/Raspberry_Pi_Camera_Module_3_IMX708_Linux_driver_for_Jetson) needs a kernel build, has one mode (14 pictures per second), and lists no focus control |
| [Arducam IMX219 autofocus, USB](https://www.arducam.com/4k-8mp-imx219-autofocus-usb-camera-module-with-microphone-1080p-mini-uvc-usb2-0-webcam-standard-module.html) | $34.99 | 38 x 38 mm | 1080p at 30 per second; round USB cable, focus can be locked in software |

**Take the USB one.** It works as a standard webcam, and its cable survives a turning wrist better. No page gives its weight: plan 20 g with cable
(a guess) and weigh it. One shop says it focuses from 4 cm, the maker says 10 cm, so keep 15 cm. Lock the focus at that distance.
The RealSense D405 ($325) is only worth it later, for butts deep in cracks.
