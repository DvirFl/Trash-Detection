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

- **Needles or tweezer is open.** In simulation the tweezer picked 179 of 185 butts outside cracks at the first try, and the needles 167. With the play left open it was 167 and 128. The simulation can't show how well needles hold in a real butt, so [the hand test](TEST_PLAN.md) compares both.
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

## Aim

Goal: 3 mm in 95% of picks without the guide. Calculated, not measured, for eight ST3215 servos:

| Fixes, added one after another | Error in 95% of picks |
|---|---|
| None | 12.2 mm |
| Elastic cord on turret and wrist, paired servos pushed lightly against each other | 12.8 mm |
| Software adds the known sag | 6.4 mm |
| Software nudges each joint until its sensor reads right | 3.6 mm |
| Colour camera at the tip, good to 1 mm | **2.6 mm** |

**The physics simulation is less optimistic:** 5.6 mm with the dead band at 0.8 degrees, and 3.4 mm at 0.2. So the 3 mm goal depends on how small the real servo's dead band can be set, which [step 2 of the test plan](TEST_PLAN.md) measures.

The cords alone gain nothing, because sag dominates at that point. Later they matter: without pushing the paired servos against each other, the last row is 3.7 mm. Close to the cart, the weight on the shoulder and elbow changes direction, so gravity does not hold their play closed.

| Servos | Extra cost with VAT | Camera 1 mm | Camera 2 mm |
|---|---|---|---|
| **All ST3215** | | 2.6 mm | 3.4 mm |
| STS3250 in the elbow | $125 | 2.3 mm | 3.2 mm |
| STS3250 in turret and elbow | $188 | 2.1 mm | 3.0 mm |
| STS3250 in turret, shoulder and elbow | $313 | 1.5 mm | 2.5 mm |

**Choice: all ST3215.** The STS3250 has the same outline, so a joint can be upgraded later without new prints. Play, sag and dead band are published measurements of one [STS3215, the same servo family,](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) and one [STS3250](https://robonine.com/feetech-sts3250-smart-actuator-evaluation-of-accuracy-torque-and-backlash/). How much play a push closes is my assumption, and the first servo test measures it.

## If the tweezer wins: a simpler arm

Loads calculated with the tweezer.

**Simulated, one try each on 85 butts on and between bricks.** A difference of 5 is within chance.

| Arm | Picked at the first try |
|---|---|
| As drawn | 80 |
| One elbow servo | 82 |
| No cords | 83 |
| No tip camera | 78 |
| No foot sensor, ground felt by servo load | 81 |
| All four left out | 71, and 80 within three tries (as drawn: 83) |
| As drawn, but the software does not correct until the joint sensor shows that the joint arrived | 65 |

- **Stays:** the tip camera, because without it the arm can't tell if it holds a butt, and the foot sensor.
- **May go,** if a last check of both together agrees: the cords and the second elbow servo. `elbow_blank` bolts in where that servo goes, so it can be added later.

Each part can go on its own, but all four together cost picks. The correcting software matters most. The simulation used the weights of the full arm.

| | Arm as drawn | Simpler arm |
|---|---|---|
| Servos | 8 | 7: a blank replaces the second elbow servo |
| Cords | yes | no |
| Tip camera and foot sensor | yes | yes |
| Moving weight | 1.23 kg | about 1.17 kg |
| Shoulder, worst moment | 74% | about 71% |
| Elbow, worst moment | 41% | about 83% |
| Price | about $465 | about $440 |

- The shoulder needs both servos: one would reach 133%. One STS3250 would do, at 83%, but costs more than two ST3215.
- The springs stay. Without them the shoulder is far over its rating.
- It can push paired servos against each other only in the shoulder. That push is software and costs nothing.

## Simulation model

`models/field_arm_needle.xml` and `models/field_arm_tweezer.xml` are MuJoCo models made from the drawn parts, with their real shapes, weights and springs: `python3 -m cad.mjcf needle`. Play, dead band and cords are not in them. Damping and friction are guesses.

## Loads

Share of the torque the servos can hold all day, worst moment and average over a pick:

| Hand and item | Shoulder | Elbow |
|---|---|---|
| Needle, butt | 76%, 49% | 46%, 28% |
| Rake, empty can | 93%, 61% | 60%, 54% |
| Rake, full 0.5 L bottle, with four STS3250 and stronger springs | 106%, 78% | 78%, 70% |

- The rake folds in before it turns, and lets go 40 mm ahead of the can box's middle. That brought the shoulder down from 106%.
- Pushing the paired servos against each other adds about 25% per servo. Do it only for the last few centimetres down.
- What the rake may lift, calculated with the worst moment at or below 100%:

| Servos | Item up to | Examples, my estimates of weight |
|---|---|---|
| All ST3215 | 70 g | empty cans, cups, cartons and 0.5 L bottles, bags, wrappers |
| STS3250 in the shoulder, $125 more | 300 g | a can or bottle that is half full |
| STS3250 in shoulder and elbow, $250 more, with stronger springs | 450 g | most items. A full 0.5 L bottle still reaches 106% |

## Where it works

- One arm covers a strip about 0.3 m wide, so 3 x 10 m of sidewalk takes about ten passes.
- Ground 130 to 280 mm ahead of the cart, from 25 mm right of the turret's centre line to 270 mm left of it, further right when further out. The turret can turn 18 degrees right before the arm meets the camera mast. A second, mirrored arm covers the rest, but two arms have not been checked against each other.
- The rake reaches 370 mm from the turret, the needle hand 445 mm.
- Deck 356 mm above the ground. Turret 70 mm behind the front edge and 90 mm left of the middle.
- Software limits: shoulder -190 to 30, elbow 0 to 150, wrist -95 to 110, roll -150 to 150, turret -18 to 200 degrees.
