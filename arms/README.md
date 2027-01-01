# Collecting arm

One printed arm that stabs dry cigarette butts with two angled needles, and swaps hands by four screws to rake up cans, cups and bags. It bolts to the cart's deck or to any flat plate.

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
| Tweezer, optional | damp butts, caps, foil | Two spring steel blades |

- The needle tips always stay 1 mm behind the guide's edges, so they never touch flat ground. Without power the servo holds them where they are. Put a cap on the hand whenever it is not working.
- The software may push the needles out only when the foot rests on something. The slide gives 14 mm for that. A switch for it is not drawn yet.
- The V guide is too wide for narrow cracks.
- The rake picked all seven kinds of litter tried in an earlier simulation on pavement (6 of 6 each), but not a 2 mm thick card (0 of 6). On 30 mm grass it failed with a full bottle.

## Aim

Goal: 3 mm in 95% of picks without the guide. Calculated, not measured, for eight ST3215 servos:

| Fixes, added one after another | Error in 95% of picks |
|---|---|
| None | 12.2 mm |
| Elastic cord on turret and wrist, paired servos pushed lightly against each other | 12.8 mm |
| Software adds the known sag | 6.4 mm |
| Software nudges each joint until its sensor reads right | 3.6 mm |
| Colour camera at the tip, good to 1 mm | **2.6 mm** |

The cords alone gain nothing, because sag dominates at that point. Later they matter: without pushing the paired servos against each other, the last row is 3.7 mm. Close to the cart, the weight on the shoulder and elbow changes direction, so gravity does not hold their play closed.

| Servos | Extra cost with VAT | Camera 1 mm | Camera 2 mm |
|---|---|---|---|
| **All ST3215** | | 2.6 mm | 3.4 mm |
| STS3250 in the elbow | $125 | 2.3 mm | 3.2 mm |
| STS3250 in turret and elbow | $188 | 2.1 mm | 3.0 mm |
| STS3250 in turret, shoulder and elbow | $313 | 1.5 mm | 2.5 mm |

**Choice: all ST3215.** The STS3250 has the same outline, so a joint can be upgraded later without new prints. Play, sag and dead band are published measurements of one [STS3215, the same servo family,](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) and one [STS3250](https://robonine.com/feetech-sts3250-smart-actuator-evaluation-of-accuracy-torque-and-backlash/). How much play a push closes is my assumption, and the first servo test measures it.

## Loads

Share of the torque the servos can hold all day, worst moment and average over a pick:

| Hand and item | Shoulder | Elbow |
|---|---|---|
| Needle, butt | 76%, 49% | 46%, 28% |
| Rake, empty can | 106%, 64% | 60%, 55% |
| Rake, full 0.5 L bottle, with four STS3250 and stronger springs | 115%, 78% | 76%, 70% |

- The peaks above 100% last about a second, at the can box. Pick one item at a time and watch the servo temperature.
- Pushing the paired servos against each other adds about 25% per servo. Do it only for the last few centimetres down.
- With ST3215 servos, don't lift full bottles.

## Where it works

- Ground 130 to 280 mm ahead of the cart, from 25 mm right of the turret's centre line to 270 mm left of it, further right when further out. The turret can turn 18 degrees right before the arm meets the camera mast. A second, mirrored arm covers the rest, but two arms have not been checked against each other.
- The rake reaches 370 mm from the turret, the needle hand 445 mm.
- Deck 356 mm above the ground. Turret 70 mm behind the front edge and 90 mm left of the middle.
- Software limits: shoulder -190 to 30, elbow 0 to 150, wrist -95 to 110, roll -150 to 150, turret -18 to 200 degrees.
