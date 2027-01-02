# Garbage pickup simulation

Headless MuJoCo simulation of the arms in `../arms` picking up litter, on a fixed stand or on a JPL Open Source Rover chassis.

![Trash among leaves, stones and plants](preview.jpg)

**Why MuJoCo, not Blender:** Blender's rigid-body engine (Bullet) has no servo actuators or sensors and is made for animation. MuJoCo is built for robot contact, runs without a display or GPU, is scripted from Python, and renders RGB, depth and labels.

## Use

```bash
pip install -r requirements.txt                       # rendering needs EGL: apt install libegl1
python -m garbage_sim trials -n 100 -o results/trials.csv
python -m garbage_sim real-arm -n 100                 # one arm with play, bending, sag and calibration errors
python -m garbage_sim needles arm -n 50 -o new.jsonl   # needles against tweezers, field arm. Or: needles off
python -m rover_control.bench info --port fake        # one real servo, or a fake one
python -m garbage_sim sweep crack                     # or: sweep aim --scene crack
python -m garbage_sim frames out_dir -n 20            # labelled mast-camera images
python -m garbage_sim video crack 3 out.mp4
pytest
```

Needs arms v1.1 or later, read from `../arms` or `$ROVER_ARMS_DIR`. `Effects(glide=True)` also needs the vision package on the Python path. Each result row stores a hash of the arm model.

| Module | Purpose |
|---|---|
| `rover.py` | chassis with live suspension, or a fixed stand; arms; `drive_command(v, omega)` |
| `terrain.py`, `litter.py` | cracked sidewalk, paving stones, curb, shrub; butts and other items |
| `scenes.py` | random scenes for one pickup: `make(name, seed)` |
| `nature.py`, `shapes.py` | hard scenes: 31 kinds of trash among rocks, leaves, twigs and plants, on five surfaces |
| `tools.py`, `planner.py` | gripper geometry; collision-checked choice of grasp |
| `control.py` | one arm's behaviour as generators: pickup with retries and aim error, gripper change |
| `real_arm.py` | play, bending, servo sag, reading, calibration and ground-height errors |
| `needle.py`, `needle_hand.py` | stabbing with two needles, and the hand that does it |
| `tools_study.py`, `budget.py` | needles against tweezers; which arm errors matter |
| `guard.py`, `reach.py` | keeps arms apart; where each arm can work |
| `field.py` | areas of litter |
| `trials.py` | parallel batches, sweeps, confidence intervals |
| `render.py`, `dataset.py`, `video.py` | cameras, labelled frames, MP4 |
| `real_run.py` | runs `rover_control`'s pick sequence on the simulated arm |
| `../rover_control/` | the real arm, see below. Tried only on fake servos and in this simulation so far |

## Single pickups with an ideal arm (arms v1.1)

100 random scenes each, up to 3 tries, in `results/trials.csv`. Success means the item ends up in its container. The tweezer looks twice: from the mast camera (2.5 mm standard deviation per axis), then from the wrist camera (1 mm).

| Scene | Success (95 % CI) | First try |
|---|---|---|
| Butt on flat sidewalk | 100% (96%-100%) | 100% |
| Butt in a crack, 10-30 mm wide | 98% (93%-99%) | 91% |
| Butt against a curb, 0-20 mm gap | 98% (93%-99%) | 85% |
| Can, bottle, cup, cap, wrapper, stick | 100% (96%-100%) | 100% |
| Same, under a shrub | 59% (49%-68%) | 41% |
| Crack with grit and a slab raised up to 8 mm | 96% (90%-98%) | 82% |

These figures are for an arm without play, bending or sag, so a real arm will do worse. `real_arm.py` adds those effects, and the next section uses them.

## Needles or tweezer, on bricks

Field arm with the sizes, masses and tweezer of `arms-field/`, all servos ST3215, 50 butts per cell (35 in a joint). Same butts and same errors for both tools. Bricks are 10 x 20 cm, with sandy joints 2 to 8 mm wide, and one in five stands up by up to 5 mm. The arm has sag, a dead band, bending, 4 mm of calibration error and a wrong ground height of 4 mm. It corrects its aim with the tip camera at 25 mm, then goes down until it feels the ground. First try / within 3 tries:

| Butt | Tweezer | Needles with V guide | Tweezer, play open | Needles, play open |
|---|---|---|---|---|
| Flat concrete | 49 / 50 | 46 / 49 | 48 / 49 | 30 / 38 |
| On a brick | 48 / 50 | 44 / 50 | 45 / 50 | 28 / 39 |
| Across a joint | 47 / 49 | 41 / 49 | 42 / 49 | 26 / 37 |
| In a joint (of 35) | 32 / 33 | 29 / 33 | 31 / 34 | 21 / 26 |

- **The tweezer is a little better, and much more tolerant.** With play closed it got 176 of 185 at the first try, the needles 160. With play open, 166 against 105. The needles depend on small details of the controller: versions of it that differ only in when they wait gave them 160 to 167 and 105 to 128, and the tweezer 176 to 179 and 166 to 167. Play is "closed" by cords and by servo pairs that push against each other. The roll joint always has play.
- **Aim error that each tool survives** (perfect arm, one try, on a brick, across the butt): tweezer as drawn, 30 mm open, 38 of 40 at 8 mm, 37 at 10 mm, 28 at 12 mm. Needles with guide 17 of 20 at 4 mm, 10 of 20 at 6 mm. Needles without guide 20 of 20 at 2 mm, 6 of 20 at 4 mm.
- **A V twice as wide is worse** at the same depth: 25 of 40 at 4 mm and 2 of 40 at 6 mm, against 35 and 19. Its flanks are flatter, so the butt doesn't slide to the middle.
- **The needles with guide never touched brick** in these runs.
- **Cracks 10 to 30 mm wide:** a perfect arm that knows the ground gets 44 of 50 within 3 tries with the tweezer, and 15 with the guide, which doesn't fit. The field arm believes that the ground is flat and doesn't reach into cracks yet.

**Assumed, not simulated:** the needles go into the filter without pushing the butt away. A butt is held if both needles are 3 mm or more inside the filter, up to a pull of 0.2 N. Butts are dry, and the camera can tell the filter from the tobacco end. Only a test with real needles can confirm this. Structure stiffness and the reading, calibration and ground-height errors are guesses.

*Corrected on 2 January 2027.* The first version of this table gave the needles 142 of 185 and the tweezer 174. Those numbers were wrong: my simulated controller ran away during fast moves, the arm started down before it had stopped, and it used the older, heavier-loaded arm. `tests/test_real_arm.py` now checks that the arm has stopped and arrived before it goes down. The vision thread's `Glide` has not been run again since.

15 of 50 butts meant for a joint are not counted: they rolled out before the pick. Data: `results/needles.jsonl`; perfect arm: `needles_perfect_arm.jsonl`, `needles_aim_error.jsonl` (older 38 mm tweezer). Video: `results/needles_on_bricks.mp4`.

## Which arm errors matter

`python -m garbage_sim.budget 50 out.jsonl` with `ROVER_ARM=field`: the tweezer, one try, one change at a time, on the same 85 butts (50 on a brick, 35 in a joint). The aim before the tip camera's look is off by 4.5 mm in 95% of cases, the vision thread's figure for the mast camera, plus the calibration error. A difference of 5 picks or less is within chance.

| Arm | Picked of 85 | Tip error, 95% |
|---|---|---|
| Field arm | 81 | 5.8 mm |
| No sag and no dead band | 82 | 2.5 mm |
| No dead band | 83 | 2.3 mm |
| Dead band 0.2 instead of 0.8 degrees | 83 | 3.5 mm |
| Play open on all joints | 78 | 7.6 mm |
| Structure doesn't bend | 82 | 5.8 mm |
| Right ground height, and the planner sees each stone | 70 | 5.3 mm |
| **Sag not corrected by the controller** | 65 | 14.2 mm |
| One elbow servo instead of two | 83 | 7.1 mm |
| No cords | 81 | 6.5 mm |
| **No cords and one elbow servo** | 83 | 6.8 mm |
| No tip camera | 78 | 9.1 mm |
| No foot switch, feels the ground by servo load | 83 | 5.8 mm |
| No foot switch, goes 6 mm deeper blindly | 79 | 8.7 mm |
| **No cords, one elbow servo, no tip camera, no foot switch; feels by load** | 71 | 11.8 mm |

I have not looked into why a planner that sees the stones does worse in joints.

Within three tries the simplest arm got 80 of 85 and the full one 83, before the last small change to the controller.

**Cheaper arm, no cords and one elbow servo** (`results/cheaper_arm.jsonl`), first try / within 3 tries, of 85: tweezer 83 / 84, full arm 81 / 84. Needles with guide 64 / 80, full arm 72 / 82. So the tweezer doesn't need the cords or the second servo. The needles probably do.

A controller that corrects the joints until they arrive is a must, and lowering the servos' dead band helps the aim most. Cords, the second elbow servo, the foot switch and the tip camera can each be left out, but not all together without losing first tries. Feeling by load is my guess of what an ST3215 reports: 1% of stall as noise, and no friction in the gears, which could hide the touch.

## Code for the real arm

`rover_control/` is the code meant to drive the real arm. The simulation runs the same code, with its own servos, foot sensor and camera behind the same interfaces.

| Module | Purpose |
|---|---|
| `bus.py`, `servos.py`, `fake.py`, `bench.py` | ST3215 bus; limits on load, heat, speed and angle; fake servos; bench tests |
| `follow.py` | moves the joints without stopping at corners, and corrects them until they arrive |
| `pick.py` | approach, aim at 25 mm, go down until the foot feels the ground, grab, lift, check, drop, retry up to 3 times |
| `hand.py` | tweezer, needles, foot sensor, and the lock that lets the needles out only when the foot is pressed |
| `pico/` | the same lock for a separate board, which pulls the needles in if the main computer goes silent |

100 butts on paving stones that no setting was tuned on, same arm errors as above, play closed (`ROVER_ARM=field python -m garbage_sim.real_run`, rows in `results/real_arm_code.jsonl`):

| Arm, hand | First try | Within 3 tries | Time per butt |
|---|---|---|---|
| Field arm, tweezer | 97 | 98 | 9.2 s |
| Without cords, one elbow servo, tweezer | 98 | 100 | 9.5 s |
| Field arm, needles | 94 | 97 | 9.5 s |
| Without cords, one elbow servo, needles | 95 | 99 | 9.6 s |

The first version took about 27 s from the parked pose and back, and picked 97 / 100 (tweezer) and 94 / 99 (needles) of the same butts with the cheaper arm. The time is now from in front of the tin and back to it, as between two butts. Where a first-try pick spends it, cheaper arm with tweezer: 1.7 s there, 2.1 s aiming, 1.1 s down, 0.5 s closing, 0.4 s lift and check, 2.6 s to the tin, 0.3 s opening, 0.7 s back.

- Joints turn at up to 1.2 rad/s, a quarter of the servo's no-load speed. Load stays below 35% of stall except for moments under 0.05 s.
- The code leads each target by the servo's lag, a guess of 0.1 s. With a true lag of 0.05 or 0.15 s, an earlier version still picked 38 and 37 of 40 at the first try. Measure it on the first servo.
- The arm settles 14 mm above the ground before it touches down. Without that, the elbow crosses its dead band on the way down and the tip drifts 5 to 10 mm.
- Not counted: driving, and the time the camera program needs for a picture.
- The tweezer needs no Pico. Only the needles do.

Not done: `pico/main.py` has never run on a board and refuses to start until the foot table and needle positions are measured. The circuit that joins its UART to the one-wire servo bus is not drawn. In the simulation the camera sees the butt's true place with a small error; vision's picker is not connected yet.

## Two or four arms: no result

An early claim that a second pair of arms adds little was **withdrawn**: the test was unfair. The fair comparison stopped before a scored run, because the project now plans for two arms on a simpler base. Its code, test runs and known faults are in pull request #9. `guard.py`, which keeps arms from touching, stays for two arms side by side.

## What is not real yet

- Outside `real_arm.py`, the planner knows the exact terrain, and each look draws a fresh error.
- The wrist camera's aim error is assumed. Only a clear line of sight is checked; no detector runs on the image.
- The planner knows each item's true length and width, with 0.5 mm of error.
- "Is it held?" is read from the simulation, standing in for a camera check.
- Items are rigid with a soft surface. Butt stiffness, friction and chassis masses are estimates. Butt mass (0.37-0.44 g dry) is from PMC8077228.
- While a butt is gripped it gets extra inertia, not weight, because MuJoCo's contact stiffness scales with mass.
- No wind, wet paper sticking to the ground, chewing gum, or blade bending. Grass in the hard scenes is a surface to look at, not a model of pushing through grass.
