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
python -m garbage_sim collect --setups two_passes two_roam -n 2     # whole areas, minutes per run
pytest
```

Needs arms v1.1 or later, read from `../arms` or `$ROVER_ARMS_DIR`. The `*_roam` crews also need the vision package, from `../vision` or `$ROVER_VISION_DIR`. Each result row stores a hash of the arm model.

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
| `field.py`, `collect.py`, `dispatch.py`, `roam.py` | areas of litter; crews that drive and share the work, in lanes or with the vision thread's stop planner |
| `quick.py`, `throughput.py` | fast timing model; rate comparison in physics |
| `trials.py` | parallel batches, sweeps, confidence intervals |
| `render.py`, `dataset.py`, `video.py` | cameras, labelled frames, MP4 |
| `../rover_control/` | the real arm: servo bus, limits, bench tests. Tried only on a fake servo so far |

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
| Flat concrete | 50 / 50 | 49 / 50 | 46 / 49 | 35 / 47 |
| On a brick | 49 / 50 | 45 / 49 | 47 / 50 | 35 / 46 |
| Across a joint | 47 / 49 | 44 / 47 | 42 / 50 | 32 / 46 |
| In a joint (of 35) | 33 / 34 | 29 / 34 | 32 / 34 | 26 / 30 |

- **The tweezer is a little better, and much more tolerant.** With play closed it got 179 of 185 at the first try, the needles 167. With play open, 167 against 128. Play is "closed" by cords and by servo pairs that push against each other. The roll joint always has play.
- **Aim error that each tool survives** (perfect arm, one try, on a brick, across the butt): tweezer as drawn, 30 mm open, 38 of 40 at 8 mm, 37 at 10 mm, 28 at 12 mm. Needles with guide 17 of 20 at 4 mm, 10 of 20 at 6 mm. Needles without guide 20 of 20 at 2 mm, 6 of 20 at 4 mm.
- **A V twice as wide is worse** at the same depth: 25 of 40 at 4 mm and 2 of 40 at 6 mm, against 35 and 19. Its flanks are flatter, so the butt doesn't slide to the middle.
- **The needles with guide never touched brick** in these runs.
- **Cracks 10 to 30 mm wide:** a perfect arm that knows the ground gets 44 of 50 within 3 tries with the tweezer, and 15 with the guide, which doesn't fit. The field arm believes that the ground is flat and doesn't reach into cracks yet.

**Assumed, not simulated:** the needles go into the filter without pushing the butt away. A butt is held if both needles are 3 mm or more inside the filter, up to a pull of 0.2 N. Butts are dry, and the camera can tell the filter from the tobacco end. Only a test with real needles can confirm this. Structure stiffness and the reading, calibration and ground-height errors are guesses.

*Corrected on 2 January 2027.* The first version of this table gave the needles 142 of 185. My simulated controller ran away during fast moves, and the arm started down before it had stopped. Both are fixed. The vision thread's `Glide` has not been run again since.

15 of 50 butts meant for a joint are not counted: they rolled out before the pick. Data: `results/needles.jsonl`; perfect arm: `needles_perfect_arm.jsonl`, `needles_aim_error.jsonl` (older 38 mm tweezer). Video: `results/needles_on_bricks.mp4`.

## Which arm errors matter

`python -m garbage_sim.budget 50 out.jsonl` with `ROVER_ARM=field`: the tweezer, one try, one change at a time, on the same 85 butts (50 on a brick, 35 in a joint). The aim before the tip camera's look is off by 4.5 mm in 95% of cases, the vision thread's figure for the mast camera, plus the calibration error. A difference of 5 picks or less is within chance.

| Arm | Picked of 85 | Tip error, 95% |
|---|---|---|
| Field arm | 80 | 5.6 mm |
| No sag and no dead band | 82 | 2.5 mm |
| No dead band | 80 | 3.4 mm |
| Dead band 0.2 instead of 0.8 degrees | 83 | 3.4 mm |
| Play open on all joints | 79 | 7.4 mm |
| Structure doesn't bend | 81 | 5.5 mm |
| Right ground height, and the planner sees each stone | 72 (23 of 35 in joints) | 5.1 mm |
| **Sag not corrected by the controller** | **65** | **14.6 mm** |
| One elbow servo instead of two | 82 | 7.1 mm |
| No cords | 83 | 6.3 mm |
| No tip camera | 78 | 9.1 mm |
| No foot switch, feels the ground by servo load | 81 | 5.6 mm |
| No foot switch, goes 6 mm deeper blindly | 79 | 9.6 mm |
| **All four left out, feels by load** | **71** | 11.8 mm |

I have not looked into why a planner that sees the stones does worse in joints.

Within three tries the simplest arm gets 80 of 85, and the full one 83. So a controller that corrects the joints until they arrive is a must, and lowering the servos' dead band helps the aim most. Cords, the second elbow servo, the foot switch and the tip camera can each be left out, but not all together without losing first tries. Feeling by load is my guess of what an ST3215 reports: 1% of stall as noise, and no friction in the gears, which could hide the touch.

## Two or four arms: no result

An earlier version of this page said that a second pair of arms adds little. **That conclusion is withdrawn.** The test was unfair: strips at most 0.8 m wide, a rover that drove straight ahead without sharing the work out, and rear arms limited to about a seventh of their true reach.

The fair comparison was stopped before any scored run, because the project now plans for two arms. What the test runs showed, unscored, one run each, on 4 x 3.6 m with 72 mixed items:

- Two arms, stops chosen by the vision thread's planner: 6.1 items per minute, 71 of 72 binned. In lanes: 5.3 per minute, 68 of 72.
- Four arms with the same planner: 4.8 per minute, 62 of 72. In this run arms touched each other, and the cause was not found, so it says nothing about what four arms could do.
- Problems that were fixed: arms that waited for each other for up to 30 s, resting arms in the way to the container, and space reserved without the shoulder and the held item.
- Known fault: a resting front arm blocks a rear arm's gripper change, so `four_passes` stops with an error.

## What is not real yet

- Outside `real_arm.py`, the planner knows the exact terrain, and each look draws a fresh error.
- The wrist camera's aim error is assumed. Only a clear line of sight is checked; no detector runs on the image.
- The planner knows each item's true length and width, with 0.5 mm of error.
- "Is it held?" is read from the simulation, standing in for a camera check.
- Items are rigid with a soft surface. Butt stiffness, friction and chassis masses are estimates. Butt mass (0.37-0.44 g dry) is from PMC8077228.
- While a butt is gripped it gets extra inertia, not weight, because MuJoCo's contact stiffness scales with mass.
- No wind, wet paper sticking to the ground, chewing gum, or blade bending. Grass in the hard scenes is a surface to look at, not a model of pushing through grass.
