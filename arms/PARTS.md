# Parts list: one arm with one hand, and its options

Prices were read on 1 January 2027, at ₪3.3 to the dollar. "Guess" means that no price was looked up. **Order nothing before its step in [TEST_PLAN.md](TEST_PLAN.md).**

## Order from abroad

| Part | Count | Price each | Seller |
|---|---|---|---|
| ST3215 servo, **12 V, 30 kg.cm** | 7 | up to $22 | [Waveshare](https://www.waveshare.com/st3215-servo.htm), [ships to Israel](https://waveshare.com/shipping) |
| Bus servo adapter (A) | 1 | $5 | [Waveshare](https://waveshare.com/bus-servo-adapter-a.htm) |
| USB colour camera, IMX219, autofocus | 1 | $35 | [Arducam](https://www.arducam.com/4k-8mp-imx219-autofocus-usb-camera-module-with-microphone-1080p-mini-uvc-usb2-0-webcam-standard-module.html), check shipping |
| Bearing 6810-2RS, 50 x 65 x 7 mm | 2 | $10, guess | [AliExpress](https://www.aliexpress.us/item/3256808950352455.html) or a bearing shop |
| Bearing 688-2RS, 8 x 16 x 5 mm, for the elbow blank | 1 | $2, guess | bearing shop |
| Extension spring, wire 1.0, outside 9, body 40 mm (about 0.39 N/mm) | 2 | $2, guess | spring shop |
| Compression spring, wire 0.4, outside 7, length 45 mm, 10 turns (about 0.08 N/mm) | 2 | $1, guess | spring shop |

Servos: turret 1, shoulder 2, elbow 1, wrist 1, roll 1, hand 1. The options below need more. Each joint needs a 20 mm metal horn with four M3 threads, and the wrist also the free-turning horn on the back. Ask if horns and screws are included: the pages I read do not say.

## Buy locally

| Part | Count | Price |
|---|---|---|
| 12 V, 10 A supply | 1 | ₪128, [Powercon](https://powercon.co.il/) |
| ASA filament, light colour, 1 kg | 1 | ₪88 to ₪109, [Eolas Prints](https://eolasprints.com/en-il/products/asa-filament) |
| Aluminium tube, outside 25 mm, wall 1.5 mm | 175 mm | ₪25, guess |
| Aluminium tube, outside 20 mm, wall 1.5 mm | 132 mm | ₪20, guess |
| Front parts of the hand: see Options | | ₪35, guess |
| Steel rod, 3 mm | 2 x 82 mm | ₪10, guess |
| Analogue Hall sensor 49E ([SS49E](https://uk.farnell.com/honeywell/ss49e/sensor-hall-effect-linear/dp/1225624) or similar) and a 5 x 2 mm magnet | 1 each | ₪15, guess |
| **Required for the field test:** Raspberry Pi Pico board, for the needle lock | 1 | ₪35 with VAT for the [Pico W at Piitel](https://piitel.co.il/shop/raspberry-pi-pico-w/), stock not checked. The plain Pico does too |
| Matt dark grey paint for plastic, for the parts that the tip camera sees | 1 can | ₪30, guess |
| Emergency stop button and 10 A fuse, in the 12 V line | 1 | ₪40, guess |
| Screws, nuts and heat-set inserts, below | | ₪100, guess |

## Fasteners

| Fastener | Count | Where |
|---|---|---|
| M2 x 6 self-tapping | 36 | servo fronts and elbow blank, 4 each |
| M3 x 12 cap, with washer | 1 | elbow blank's rotor |
| M2 x 8 self-tapping | 5 | needle cover 1, camera 4 |
| M2 x 20 self-tapping | 2 | needle hand, wide end of the cover. Measure first |
| M3 x 8 cap, cut into the plastic | 4 | tip camera's holder, each hand |
| M3 x 6 cap | 8 | each hand to the roll horn |
| M3 x 8 cap | 4 | wrist yoke to horn |
| M3 x 8 grub | 4 | pinion to the needle hand's horn |
| M3 x 8 countersunk | 34 | servo plates 24, turret clamp 4, roll plate 4, wrist plate 2 |
| M3 x 10 cap | 24 | cheeks 16 (1 mm washer), rotor to horn 4 (0.5 mm washer), shoulder housing to rotor 4 |
| M3 x 14 cap | 12 | wrist yoke through the puck 4, rake jaw to horn 4, rake puck 4. Measure the rake ones first |
| M4 x 12 cap | 20 | cheeks 16, spring masts 4 |
| M4 x 20 | 4 | spring hooks |
| M4 x 25 | 2 | pivots of the right rake |
| M4 x 30 cap | 8 | tube clamps |
| M4 x 40 cap | 8 | through the tubes 4, turret to deck 4 |
| M4 x 60 cap, **partly threaded** | 2 | slide of the needle hand |
| M4 nuts | 20 | clamps, tube bolts, turret, slide, spring hooks |
| Heat-set inserts, M3 (4.2 mm hole) | 32 | housings 24, rotor 4, yoke 4 |
| Heat-set inserts, M4 (5.6 mm hole) | 24 | cross blocks 20, housing feet 4 |

Insert holes differ by brand. Change `M3_INSERT` and `M4_INSERT` in `cad/common.py` to match yours, then run the build again.

## Total

| | |
|---|---|
| Servos and adapter (7) | $159 |
| Camera | $35 |
| Everything else | about $190, mostly guesses |
| Shipping and 18% VAT on the foreign orders | about $65, guess |
| **Standard arm with one hand and camera** | **about $450** |

## Options

Prices with VAT. All but the servos are guesses. Decide after [the hand test](TEST_PLAN.md). The needles need no extra servo and no cords, but the two shoulder servos must push against each other, which is software.

| Option | Parts | Price |
|---|---|---|
| Tweezer front parts | spring steel strip 4 x 0.9 mm, liquid rubber, 4 countersunk screws M3 x 8 | $12, one front is in the total above |
| Needle front parts | 2 sewing needles 0.8 mm thick and at least 37 mm long, 2 steel pins 2 x 8 mm | $6, one front is in the total above |
| Rake hand | 1 ST3215, 0.6 m spring steel wire 1.6 mm | $35 |
| **With the rake:** second elbow servo, required | 1 ST3215 | $26 |
| Second complete tweezer or needle hand, for quick swaps | 1 ST3215, slide, sensor, camera mount | $45 |

- The older list came to $660 **without** a camera. The saving is the three strong servos, one elbow servo and the plywood stand.
- Orders above $75 pay VAT, and [up to $500 there is no customs duty](https://www.vtaxlaw.co.il/en/insights/tax-regulation-news/personal-import-vat-exemption).
- The cart is not included.
