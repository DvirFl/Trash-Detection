# Collecting arm

One printed arm with hands that swap by four screws: two angled needles or a tweezer for cigarette butts, and a rake for cans, cups and bags. It bolts to the cart's deck or to any flat plate.

![Arm on the cart, and the needle hand](cad_arm.png)

**Nothing here has been printed or tested on real hardware.** Start with [TEST_PLAN.md](TEST_PLAN.md). Its first test needs only two sewing needles and some dry butts.

| File | What it is |
|---|---|
| [TEST_PLAN.md](TEST_PLAN.md) | What to test and buy, in which order, with pass limits |
| [PARTS.md](PARTS.md) | What to buy and what it costs |
| [BUILD.md](BUILD.md) | Printing, tubes, needles, assembly |
| `cad/` | The parts, drawn in Python |
| [docs/](docs/rover_v1.3.md) | Earlier four-arm design for the JPL rover, which `rover_arms/` and `models/` belong to, and the comparison with other machines |

```
pip install build123d python-fcl
python3 -m cad.build cad_files     # STL turned for printing, and STEP
python3 -m cad.check               # fit, collisions, loads: about a minute
python3 -m cad.aim                 # aim error
```

## Hands

| Hand | For | How |
|---|---|---|
| Needle | dry butts | A V-shaped guide centres the butt. Two 0.8 mm needles enter the filter 8 mm apart along the butt, each leaning 35 degrees, and meet 5.5 mm deep. Pulling them back through the foot pushes the butt off |
| Rake | cans, cups, cartons, bags, and damp butts if the test allows | Two combs of spring wire close under the item |
| Tweezer | dry and damp butts, caps, foil | Two spring steel blades with 0.5 mm of rubber at the tips, opening 30 mm |

- **Needles or tweezer is open.** In the final simulation of the standard arm, the tweezer picked 97 of 100 butts at the first try, and the needles 91. That assumed a tip camera that always finds the butt. With rendered pictures of the drawn hands from the tip camera, on 100 new butts, it is 86 and 88, so neither is clearly better. The simulation can't show how well needles hold in a real butt, so [the hand test](TEST_PLAN.md) compares both.
- The tweezer uses the needle hand's base, slide, servo, pinion and sensor. To change one into the other, swap the front parts, which takes a few minutes. The simulated tweezer has the same 4 x 0.9 mm blades, but opens 38 mm instead of 30, and its blades are free over 50 mm instead of 46, so they are about a fifth softer.
- The needle tips always stay 1 mm behind the guide's edges, so they never touch flat ground. Without power the servo holds them where they are. Put a cap on the hand whenever it is not working.
- The software may push the needles out only when the foot rests on something. A small magnetic sensor on the slide measures that. Rules for the software:
  1. In the air the sensor must read "up". If it does not, stop: the magnet, sensor or wire is broken.
  2. Push the needles out only between 2 and 12 mm of slide travel.
  3. A reading outside the calibrated range means "up" and an error.
- On the table, with the cap on, this lock may run on the main computer. **Before any test in public it moves to the Pico board** that reads the sensor. The needle servo is wired to that board alone, not to the arm's servo bus. The board refuses "out" unless the foot is pressed, and pulls the needles in when the main computer goes silent. Its program is not written yet.
- The lock is not in the power line. A switch in the servo's power line would also stop the needles from pulling back, which is needed to drop the butt.
- A spring that pulls the needles in without power does not fit: it would have to turn the servo's gearbox backwards.
- The V guide is too wide for narrow cracks.
- The rake picked all seven kinds of litter tried in an earlier simulation on pavement (6 of 6 each), but not a 2 mm thick card (0 of 6). On 30 mm grass it failed with a full bottle.

## The standard arm and its options

The standard arm has **one servo in the elbow**, and a printed blank with a bearing (`elbow_blank`) where a second one can go. It needs no elastic cords. Simulated first-try picks of 100 butts: tweezer 97, needles 91. With the second elbow servo and cords: 96 and 85.

| For | Add | Why |
|---|---|---|
| Tweezer | nothing | |
| Needles | nothing to buy. **Required in software:** the two shoulder servos push against each other | without that push, the needles drop from 91 to 66 of 100 |
| Rake | second elbow servo, about $26 | one servo would work at 119% of its rating with an empty can, and 106% on average, so it would overheat |

The tip camera and the foot sensor stay in every version: without the camera the arm can't tell if it holds a butt. To fit the second servo, unscrew the blank, then set `ELBOW_SERVOS = 2` in `cad/assembly.py` for the checks.

## Aim

| 95% of picks are closer than | Standard arm | With second elbow servo and cords |
|---|---|---|
| My calculation, no fixes | 15.7 mm | 12.8 mm |
| + software adds the known sag | 7.2 mm | 6.4 mm |
| + software nudges each joint until its sensor reads right | 4.9 mm | 3.6 mm |
| + tip camera, good to 1 mm | 4.0 mm | 2.6 mm |
| Physics simulation, dead band 0.8 degrees | | 5.6 mm |
| Physics simulation, dead band 0.2 degrees | | 3.4 mm |

- The simulation is less optimistic than my calculation, so trust it more. The error depends on how small the real servo's dead band can be set, which [step 2 of the test plan](TEST_PLAN.md) measures.
- In simulation the tweezer still picked 37 of 40 butts at 10 mm off centre, so the standard arm is good enough for it. The needles need about 4 mm.
- The software that corrects each joint matters most: without it, the tweezer on the full arm got 65 of 85 picks instead of 80.
- All servos are ST3215. The stronger STS3250 has the same outline and can replace any of them later, for about $63 more each. Play, sag and dead band are published measurements of one [STS3215, the same servo family,](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) and one [STS3250](https://robonine.com/feetech-sts3250-smart-actuator-evaluation-of-accuracy-torque-and-backlash/).

## Simulation model

`models/field_arm_needle.xml` and `models/field_arm_tweezer.xml` are MuJoCo models made from the drawn parts, with their real shapes, weights and springs: `python3 -m cad.mjcf needle`. They have one elbow servo. Play, dead band and cords are not in them. Damping and friction are guesses.

## Tip camera's view

`python3 -m cad.tip_view` renders what the tip camera sees past each hand, and writes the hand's shape and the camera's position. Worst of five ways a butt can lie, butt in view and gap to the hand in a 960 x 540 picture:

| Hand, height above the ground | 25 mm | 40 mm |
|---|---|---|
| Tweezer, open | 100%, 36 px | 100%, 55 px |
| Needles | 59%, touching | 99%, touching |

The needle hand's 59 and 99% are for the worst position, a butt lying 6 mm to the side or across. Under the guide it is 96 and 100%.

- **Camera angle:** it points 45 mm beyond the tips, 19 degrees from the tool axis, and can be set 5 degrees either way and locked. The software looks from 40 mm above the ground. In simulation this did best, and a longer holder that moves the lens out did worse. On the rake it points at the tips.
- **Colour:** everything of the hand that the camera sees is matt dark grey. Orange looks like a filter, and white like cigarette paper.
- **Every butt direction:** the needles lie along the butt and the tweezer closes across it, so the roll joint stands a quarter turn apart for the two hands. Both reach every direction with the roll between -90 and 90 degrees, and nothing collides there.

## Loads

Share of the torque the servos can hold all day, worst moment and average over a pick:

| Hand and item | Shoulder | Elbow, one servo | Elbow, two servos |
|---|---|---|---|
| Tweezer, butt | 72%, 43% | 83%, 50% | 41%, 25% |
| Needles, butt | 74%, 45% | 89%, 53% | 45%, 27% |
| Rake, empty can | 88%, 60% | **119%, 106%** | 59%, 53% |

- The moving arm weighs 1.19 kg with the tweezer. The shoulder needs both of its servos, and the springs: without them it is far over its rating.
- Pushing the two shoulder servos lightly against each other closes their play. It is required for the needles. It is software only, and adds about 25% per servo. Do it only for the last few centimetres down.

What the rake may lift, with two elbow servos and the worst moment at or below 100%:

| Servos | Item up to | Examples, my estimates of weight |
|---|---|---|
| All ST3215 | 70 g | empty cans, cups, cartons and 0.5 L bottles, bags, wrappers |
| STS3250 in the shoulder, about $125 more | 300 g | a can or bottle that is half full |
| STS3250 in shoulder and elbow, about $250 more, with stronger springs | 450 g | most items. A full 0.5 L bottle still reaches 106% |

## Where it works

- One arm covers a strip about 0.3 m wide, so 3 x 10 m of sidewalk takes about ten passes.
- Ground 130 to 280 mm ahead of the cart, from 25 mm right of the turret's centre line to 270 mm left of it, further right when further out. The turret can turn 18 degrees right before the arm meets the camera mast. A second, mirrored arm covers the rest, but two arms have not been checked against each other.
- The rake reaches 370 mm from the turret, the needle hand 445 mm.
- Deck 356 mm above the ground. Turret 70 mm behind the front edge and 90 mm left of the middle.
- Software limits: shoulder -190 to 30, elbow 0 to 150, wrist -95 to 110, roll -150 to 150, turret -18 to 200 degrees.
