# Garbage pickup simulation

Headless MuJoCo simulation of the arms in `../arms` picking up litter, on a fixed stand or on a JPL Open Source Rover chassis.

![Trash among leaves, stones and plants](preview.jpg)

**Why MuJoCo, not Blender:** Blender's rigid-body engine (Bullet) has no servo actuators or sensors and is made for animation. MuJoCo is built for robot contact, runs without a display or GPU, is scripted from Python, and renders RGB, depth and labels.

## Use

```bash
pip install -r requirements.txt                       # rendering needs EGL: apt install libegl1
python -m garbage_sim trials -n 100 -o results/trials.csv
python -m garbage_sim real-arm -n 100                 # one arm with play, bending, sag and calibration errors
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
| `guard.py`, `reach.py` | keeps arms apart; where each arm can work |
| `field.py`, `collect.py`, `dispatch.py`, `roam.py` | areas of litter; crews that drive and share the work, in lanes or with the vision thread's stop planner |
| `quick.py`, `throughput.py` | fast timing model; rate comparison in physics |
| `trials.py` | parallel batches, sweeps, confidence intervals |
| `render.py`, `dataset.py`, `video.py` | cameras, labelled frames, MP4 |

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

These figures are for an arm without play, bending or sag, so a real arm will do worse. `real_arm.py` adds those effects. Its study is in progress, and no result is quoted here yet.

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
