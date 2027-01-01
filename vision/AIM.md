# Correcting the aim with a small camera at the tip

For the printed arm with the tweezer: bring the jaws within 3 mm of the butt's middle. 

**Method** (`rover_vision/servo.py`, `guide`): the camera is fixed to the hand, so the point where the jaws close stays on one line in its picture.

1. 30 mm up, jaws open: take three pictures at rest, measure how far the butt is from that point, move by that much, repeat.
2. Go down to 3 mm, where the jaws already stand on both sides of the butt, and centre again, now to 1.5 mm.
3. Touch down and look once more. If landing shifted the jaws by more than 2.5 mm across, lift 3 mm, centre and land again.

Moves add up, so a servo that ignores small commands gets a larger one each time until it follows. Arm calibration, play and dead band
drop out, because the last look comes after the last move. Video speed isn't needed.

**Expected error when the jaws close** (`scripts/aim_error.py`, arm v1.4, kinematics only, no bending or contact, nothing measured on a real arm).
"Across" is the direction in which the jaws close, and the one that matters. 95 % values:

| Joints | Body camera only, across | Corrected, across | Corrected, along | Looks | Time (at 0.7 s per look, estimate) | Gave up |
|---|---|---|---|---|---|---|
| Play as published (0.43 deg STS3250, 0.87 deg ST3215) | 7.7 mm | **2.9 mm** | 4.3 mm | 7 | 5 s | 7 % |
| The same, and servos ignore moves under 0.9 deg (ST3215) and 0.45 deg (STS3250) | 9.6 mm | **3.0 mm** | 4.7 mm | 8 | 5 s | 16 % |
| 0.9 deg play and 0.9 deg dead band in every joint | 8.9 mm | **2.9 mm** | 4.5 mm | 8 | 6 s | 28 % |
| The worst case, with springs that always load the gears to one side | 8.0 mm | **2.8 mm** | 4.0 mm | 7 | 5 s | 7 % |

- Correcting only once, 30 mm up, is not enough: 6 to 9 mm across, because the way down brings the play back.
- Most of what is left is the detector, not the arm. On 81 butts in real photos its centre is off by 1.7 mm across and 2.1 mm along (95 %).
- "Gave up" means a new approach, not a wrong grip. Springs that always pull one way cut it most.
- Assumed: joint calibration 0.3 deg, a 20 % chance per move that the load pushes a joint across its play, tip height known to 3 mm.

**Hard sun and the jaws' shadow:** real butt photos, overexposed and with blade and hand shadows drawn across the butt. The box centre is then off by 2.6 mm
across (95 %), and the corrected aim by 3.6 mm. Today's detector finds 56 % of the butts up close, and 49 % in this light. **That is the real
weak spot, and the GPU training is what should improve it.** Lock the exposure so that pale paving isn't white.

**Mount:** lens 15 cm from the tips and 45 mm from the tool's axis, in the plane midway between the jaws, tilted 19 deg inwards, fixed to the part
that turns with the jaws. The view from lens to tips must stay clear with the jaws open and closed.

**Cameras** (seen January 2027, both focus from 10 cm; the lens sits 15 cm from the tips):

| Camera | Price | Size | For |
|---|---|---|---|
| [Raspberry Pi Camera Module 3](https://www.pishop.us/product/raspberry-pi-camera-module-3/) | $29.25 | 25 x 24 x 11.5 mm | smallest; 1080p at 50 per second; ribbon cable, which must not twist with the roll joint |
| [Arducam IMX219 autofocus, USB](https://www.arducam.com/4k-8mp-imx219-autofocus-usb-camera-module-with-microphone-1080p-mini-uvc-usb2-0-webcam-standard-module.html) | $34.99 | 38 x 38 mm | 1080p at 30 per second; round USB cable, focus can be locked in software |

I would take the USB one: its cable survives a turning wrist better. That is a judgement, not a test.
Neither page gives the weight, so weigh it before sizing the wrist. The RealSense D405 ($325) is only worth it later, for butts deep in cracks.
