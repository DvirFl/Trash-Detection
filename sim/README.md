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
| `tools_study.py` | needles against tweezers |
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

Field arm (270 + 250 mm, all ST3215), one butt at a time, 50 per cell (35 in a joint). Same butts and same errors for each tool. Bricks are 10 x 20 cm, with sandy joints 2 to 8 mm wide, and one in five stands up by up to 5 mm. The arm has sag, bending, 4 mm of calibration error and a wrong ground height of 4 mm. It corrects its aim once with the tip camera at 25 mm, then goes down until it feels the ground. Play is closed on all joints but the roll.

| Butt | Tweezer: first try / within 3 | Two needles with V guide | Two needles, no guide |
|---|---|---|---|
| Flat concrete | 48 / 50 | 40 / 48 | 29 / 43 |
| On a brick | 49 / 50 | 42 / 47 | 28 / 40 |
| Across a joint | 48 / 49 | 40 / 47 | 22 / 36 |
| In a joint (of 35) | 29 / 34 | 20 / 27 | 12 / 23 |
| In a crack 10-30 mm wide | 0 / 1 | 10 / 17 | 20 / 30 |

- **On pavement the tweezer wins.** Over the 185 butts outside cracks, 32 were picked at the first try by the tweezer alone and none by the needles with guide alone.
- **Cracks need a better plan, not a better tool.** This arm believes that the ground is flat and stops at the crack's edge. The perfect arm, which knows the ground, gets 44 of 50 within 3 tries with either the tweezer or the needles without guide, and 15 with the guide, which doesn't fit into the crack.
- **Aim error that each tool survives** (perfect arm, one try, on a brick, 20 butts): the tweezer 95% at 10 mm. Needles with guide 85% at 4 mm across the butt, 50% at 6 mm. Needles alone 100% at 2 mm, 30% at 4 mm.
- **The needles touched brick** in 61% of tries without the guide, and in none of 675 with it. The guide stood more than 1 mm down in a joint in 8 of 675.
- **A V twice as wide is worse:** 25 of 40 at 4 mm and 2 of 40 at 6 mm, against 35 and 19. Its flanks are flatter, so the butt doesn't slide to the middle. Steeper flanks need a higher foot.
- **Correcting all the way down** with the vision thread's `Glide` did worse than one look: 133 first-try picks of 185 with the tweezer, against 174. Probably the arm's sag and dead band respond too late to each correction. With the last 10 mm hidden it was 165.

**Assumed, not simulated:** the needles go into the filter without pushing the butt away. A butt is held if both needles are 3 mm or more inside the filter, up to a pull of 0.2 N. Butts are dry, and the camera can tell the filter from the tobacco end. Only a test with real needles can confirm this. Structure stiffness and the reading, calibration and ground-height errors are guesses.

15 of 50 butts meant for a joint are not counted: they rolled out before the pick. Data: `results/needles.jsonl`, `results/needles_aim_error.jsonl`. Video: `results/needles_on_bricks.mp4`.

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
