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
python -m garbage_sim.cracks -n 60 -o new.jsonl        # the real arm's code on cracks
python -m garbage_sim sweep crack                     # or: sweep aim --scene crack
python -m garbage_sim frames out_dir -n 20            # labelled mast-camera images
python -m garbage_sim video crack 3 out.mp4
pytest
```

The tests and the newer runs simulate the printed arm (`ROVER_ARM=field`). `ROVER_ARM= pytest` tests the arms package's own, stronger arm, for which the pick code is not tuned.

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
| `tip_camera.py`, `camera_loop.py` | tip camera with the drawn hands in view; whole picks with the vision thread's picker |
| `rake_hand.py`, `trash.py` | the rake as drawn, and the cart with its can box; picks of cans, cups, bags and bottles |
| `street.py`, `field_test.py` | pavement with look-alikes; the first field test on it |
| `cracks.py` | butts in cracks, with three ways of knowing the depth |
| `real_run.py` | runs `rover_control`'s pick sequence on the simulated arm |
| `../rover_control/` | the real arm, see below. Tried only on fake servos and in this simulation so far |

## Main figure: whole picks with the camera in the loop

The vision thread's picker finds the butt in rendered pictures, the real arm's code moves the arm, and the arm has play, bending and sag. One elbow servo, no cords. Each arm picks five butts in a row and remembers how high it felt the ground. Butts that nothing was tuned on, in `results/camera_loop.jsonl`:

<!-- table camera_loop -->
| Hand | Ground | First try | Within 3 | Butts | Mean time |
| --- | --- | --- | --- | --- | --- |
| tweezer | paving stones | 50 | 50 | 50 | 9.4 s |
| tweezer | flat concrete | 49 | 50 | 50 | 9.5 s |
| needles | paving stones | 45 | 48 | 50 | 10.5 s |
| needles | flat concrete | 48 | 49 | 50 | 9.6 s |

Made with: model printed arm, arms 8276f3cedb, look 0.04, search 0.02, code 6fc07bc76f, seeds 12000 to 12049.
<!-- end -->

```bash
export PYTHONPATH=../vision ROVER_HANDS_DIR=.../models      # rover_vision whose picker knows `part`, and the folder with field_arm_tweezer.xml and field_arm_needle.xml
python -m garbage_sim.camera_loop --hand tweezer needles --look 0.04 -n 40 --misses out_dir
```

`--look`, `--search`, `--lens` and `--ahead` set the look height, the search radius, the camera's place and where it points. Tune on `--first 6000`, and test only the final choice on seeds that nobody has used. Used up so far: 7000 to 7049, 8000 to 8049, 8100 to 8249 (cracks), 9000 to 9049, 10000 to 10049, 11000 to 11049, 12000 to 12049 and 13000 to 13099.

- **Camera place:** the lens stays where it is drawn (45 mm off the tool, 87 mm above the tips), but points 45 mm beyond the tips, so 18.8 instead of 27 degrees from the tool. Aimed at the tips, the butt lies near the picture's lower edge. These tuning runs pointed it 50 mm beyond, with the picker's first version. First tries on 64 butts per hand, hand painted dark grey:

  | Lens | Points at | Look from | Tweezer | Needles |
  |---|---|---|---|---|
  | as drawn | the tips | 40 mm | 52 | 53 |
  | as drawn | the tips | 60 mm | 56 | 46 |
  | **as drawn** | **50 mm beyond** | **40 mm** | **56** | **54** |
  | as drawn | 50 mm beyond | 60 mm | 57 | 48 |
  | 30 mm further out, 13 mm lower | 50 mm beyond | 40 mm | 49 | 45 |
  | 30 mm further out, 13 mm lower | 50 mm beyond | 60 mm | 55 | 44 |

- **The needle hand sits a quarter turn from the tweezer on the roll joint,** because its needles stab along the butt and the jaws grip across it. So its lens looks at the butt from the side. An earlier version had this wrong.
- **Where to grip:** the tweezer aims at the middle of the butt, the needles at its filter. Before, both aimed at the filter, and the tweezer got 86 of 100 first tries.
- **Remembering the ground height helps the needles.** The arm is wrong about the height by about 4 mm, which moves the camera's aim sideways. The foot measures that error at each pick, and it hardly changes on one arm: 0.3 to 0.6 mm on flat concrete, 1.8 mm on paving stones. The same 100 butts, needles (`results/ground_height.jsonl`):

<!-- table ground_height -->
| Ground | First try, height unknown | First try, height remembered | Lost by remembering | Gained | Butts |
| --- | --- | --- | --- | --- | --- |
| paving stones | 42 | 48 | 1 | 7 | 50 |
| flat concrete | 40 | 45 | 0 | 5 | 50 |
<!-- end -->

  `rover_control/ground.py` counts touches within 20 cm, forgets everything when a touch differs by more than 6 mm, and must be told when the base drives (`moved`), because the tilt changes then. The simulation gives each arm one fixed height error and the base never drives, so a real rover will gain less at the first butt of each stop. The needles' foot stands 6.5 mm below the tips' nominal height (`Needles.foot`): measure it on the real hand.
- **The tin** has the size and place of the drawn one, 70 x 82 mm straight ahead of the turret. Before, these runs used a much wider one, with 95 and 86 first tries on the same butts.
- Light, butts and ground are still simple models, so a real camera may do better or worse. Nothing has run on a real arm.

## Cracks, if the camera sees the butt perfectly

Butts lying in cracks 10 to 30 mm wide and 5 to 30 mm deep, tweezer, arm with play and sag (one elbow servo, no cords). No setting was tuned on these seeds. Rows in `results/cracks.jsonl`:

<!-- table cracks -->
| How the depth is known | Crack width | First try | Within 3 | Butts | Mean time |
| --- | --- | --- | --- | --- | --- |
| tip camera from two places | under 15 mm | 5 | 7 | 41 | 45.5 s |
| tip camera from two places | 15 to 20 mm | 20 | 26 | 34 | 30.3 s |
| tip camera from two places | over 20 mm | 63 | 74 | 75 | 21.1 s |
| body camera | under 15 mm | 5 | 7 | 41 | 43.6 s |
| body camera | 15 to 20 mm | 17 | 23 | 34 | 33.6 s |
| body camera | over 20 mm | 58 | 69 | 75 | 22.5 s |
| not at all | under 15 mm | 4 | 5 | 41 | 47.8 s |
| not at all | 15 to 20 mm | 14 | 18 | 34 | 39.2 s |
| not at all | over 20 mm | 53 | 64 | 75 | 25.3 s |

Made with: model printed arm, arms 8276f3cedb, code 7120bb764c, seeds 8100 to 8249.
<!-- end -->

- **Cracks under about 13 mm are too narrow** for this tweezer: two blades of 1.4 mm and a butt of 8 mm leave almost no room for error. Thinner blades or another tool would be needed.
- **How it works:** the blades open only as wide as the crack allows, the arm looks again 10 mm above the ground and goes down slowly. If a blade lands on the edge, it lifts, moves 1.5 to 4.5 mm sideways and feels again.
- **Assumed:** the camera finds the butt and the crack's direction. Width is known to 1 mm. Depth from the tip camera is known to 1.5 mm, from the body camera to 5 mm and 3 mm too shallow. These are the vision thread's estimates, not measurements. The body camera's rows for cracks under 20 mm are too good, because it can't measure those at all.
- The second picture for the depth is not in the times. It should add about 1 s.
- In 5 of the 150 picks the hand reported a butt that never reached the tin, counted here as failures.
- Edges are straight and the crack is clean. No sand, roots or dirt. Needles were not run with this version.

## Israeli pavement

`street.py`: interlocking concrete stones of 10 x 20 cm, sandy joints of 2 to 8 mm, one stone in five raised by up to 5 mm, hard sun, weeds, and look-alikes within a few millimetres of the butt: sunflower shells, olive stones, pine needles, eucalyptus bark, carob pods, dry leaves, butt-sized twigs, pebbles. Camera in the loop, butts that nothing was tuned on (seeds 13000 to 13099, `results/street.jsonl`):

<!-- table street -->
| Hand | First try | Within 3 | Wrong things in the tin | Butts | Mean time |
| --- | --- | --- | --- | --- | --- |
| tweezer | 96 | 99 | 0 | 100 | 9.9 s |
| needles | 94 | 97 | 0 | 100 | 10.1 s |
<!-- end -->

- The tweezer's lasting misses on tuning butts came mostly from a pebble or a raised stone right beside the butt, on which a blade lands. Opening the blades less on later tries didn't help.
- `python -m garbage_sim.camera_loop --ground street --decoy` sends the arm to a look-alike on purpose. Without `--check` the arm does not notice the mistake: the tip camera's finder looks for an outline, not for a butt.
- Sizes and colours are general knowledge, to be replaced after the first clips. Labelled pictures: `street.make` and `dataset.write(names=("street",))`.

## The first field test

`python -m garbage_sim.field_test`: one arm with the tweezer on a hand cart, 50 butts and 100 look-alikes on 3 x 8.3 m. Every pick is simulated with its tip camera, in slow mode, and a butt that is missed three times gets a second visit. What the body camera misses or mistakes is drawn from the vision thread's measured rates. Before the hand goes down, the tip camera can check that the thing is a butt (`rover_vision.butt_check`). One look decides. Three layouts that nothing was tuned on, goal 45 of 50. All counts except the third column are for the three together:

<!-- table field_test -->
| Body camera's detector | Butt check | Butts in the tin, of 50 | Not seen | Turned away | Missed by the arm | False alarms | Wrong things in the tin | Minutes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| real photos, one picture | no | 36, 25, 30 | 57 | 0 | 2 | 118 | 101 | 22 to 25 |
| real photos, one picture | yes | 35, 23, 26 | 57 | 7 | 2 | 118 | 22 | 16 to 20 |
| rendered, 7 pictures averaged | yes | 40, 36, 43 | 21 | 9 | 1 | 19 | 7 | 13 to 14 |
| sees every butt, no false alarms | yes | 50, 44, 45 | 0 | 10 | 1 | 0 | 1 | 14 to 15 |
<!-- end -->

- **The check stops most false alarms and costs some butts.** Twigs pass it most often.
- **What the body camera doesn't see is now the largest loss.**
- **A second look was tried and dropped.** When unsure, the hand turned by 145 to 180 degrees and looked again (`TWO_LOOKS` in `rover_vision.butt_check`). On tuning seeds that saved 1 of 6 butts, let 3 of 9 look-alikes through and took 7 s. With one look, 76 instead of 71 of 80 butts pass on these seeds, and 18 instead of 12 of 80 look-alikes or bare spots. The field test shows no clear difference. Other layouts, with the second look:

<!-- table two_looks -->
| Body camera's detector | Butt check | Butts in the tin, of 50 | Not seen | Turned away | Missed by the arm | False alarms | Wrong things in the tin | Minutes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| real photos, one picture | no | 30, 31, 29 | 58 | 0 | 2 | 116 | 98 | 22 to 26 |
| real photos, one picture | yes | 29, 30, 27 | 58 | 6 | 0 | 116 | 23 | 16 to 20 |
| rendered, 7 pictures averaged | yes | 35, 37, 38 | 28 | 11 | 1 | 18 | 11 | 12 to 14 |
| the same, half as many mistakes again | yes | 34, 40, 40 | 28 | 7 | 1 | 24 | 11 | 12 to 15 |
| sees every butt, no false alarms | yes | 45, 47, 47 | 0 | 9 | 2 | 0 | 0 | 15 to 16 |
<!-- end -->

- **Assumed:** walking at 0.5 m/s and 6 s to place the cart and take a picture, so the minutes are rough. Cart height and tilt change by 3 mm and 0.5 degrees from stop to stop, and the arm forgets the ground height each time. Four look-alikes per m2. The detector misses or mistakes the same thing at every stop.
- The real-photo case has 54% of butts found and 44% of alarms right, in single pictures. How much averaging helps on real video is not known. The kinds of mistakes are those from rendered pictures.
- The check was trained on real photos but sees rendered pictures here, so its figures may differ on a real pavement.
- Not simulated: wind, people, a full tin, and the cart touching a butt.

## General trash with the rake hand, if the camera sees the item perfectly

The printed arm with the second elbow servo and the rake as drawn picks up one item and drops it into the can box behind it, with the real arm's code. Peaks are the largest torque a joint's servos gave at any moment, as a share of what they can hold all day (0.98 N m for one ST3215, and stall is at three times that).

<!-- table trash -->
| Item | Ground | First try | Within 3 | Items | Mean time | Peak, turret | Peak, shoulder | Peak, elbow | Peak, wrist | Peak, roll |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| can | paving stones | 29 | 29 | 30 | 16.0 s | 151% | 122% | 203% | 238% | 23% |
| can | flat concrete | 30 | 30 | 30 | 16.2 s | 98% | 112% | 67% | 55% | 24% |
| cup | paving stones | 30 | 30 | 30 | 16.1 s | 151% | 115% | 76% | 151% | 24% |
| cup | flat concrete | 30 | 30 | 30 | 16.2 s | 98% | 111% | 66% | 34% | 24% |
| bag | paving stones | 30 | 30 | 30 | 16.1 s | 148% | 107% | 94% | 132% | 23% |
| bag | flat concrete | 30 | 30 | 30 | 16.2 s | 87% | 107% | 66% | 30% | 24% |
| bottle | paving stones | 29 | 29 | 30 | 16.1 s | 151% | 122% | 154% | 179% | 23% |
| bottle | flat concrete | 30 | 30 | 30 | 16.2 s | 98% | 123% | 72% | 35% | 24% |

Mean load over a pick: turret 9%, shoulder 40%, elbow 38%, wrist 7%, roll 4%. Made with: model printed arm, arms 3c91246cce, code d50573d379, seeds 7000 to 7029.
<!-- end -->

```bash
python -m garbage_sim.trash -n 30 --first 7000 -o results/trash.jsonl      # or: --film out.mp4
```

- **How it picks:** it opens, goes down to 6 mm above the expected ground, and closes in 1 s while the arm rises by up to 18 mm, because the wires swing down as the rakes close. There is no foot sensor on this hand.
- **Don't press it on the ground.** Lower settings also picked everything, but the joints worked harder. At 3 mm the wires catch on raised stones more often, and the turret, elbow and wrist come close to stall for a moment. From 3 mm below to 12 mm above the ground, 128 of 128 tuning items were picked at the first try.
- **The two misses** are a can and a bottle in the same place on a slanting stone. They rolled out of reach before the arm got there. The simulation has no rolling resistance and no wind.
- **Weights:** can 14 g, cup 10 g, bag 5 g, bottle 18 to 60 g, all empty. Items are rigid, so a soft bag or a dented cup may behave differently. The wires are rigid too.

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

<!-- table needles -->
| Butt | Tweezer | Needles with V guide | Tweezer, play open | Needles, play open |
| --- | --- | --- | --- | --- |
| Flat concrete | 49 / 50 | 46 / 49 | 48 / 49 | 30 / 38 |
| On a brick | 48 / 50 | 44 / 50 | 45 / 50 | 28 / 39 |
| Across a joint | 47 / 49 | 41 / 49 | 42 / 49 | 26 / 37 |
| In a joint | 32 / 33 | 29 / 33 | 31 / 34 | 21 / 26 |
| **All 185** | 176 / 182 | 160 / 181 | 166 / 182 | 105 / 140 |
<!-- end -->

- **The tweezer is a little better, and much more tolerant.** With play closed it got 176 of 185 at the first try, the needles 160. With play open, 166 against 105. The needles depend on small details of the controller: versions of it that differ only in when they wait gave them 160 to 167 and 105 to 128, and the tweezer 176 to 179 and 166 to 167. Play is "closed" by cords and by servo pairs that push against each other. The roll joint always has play.
- **Aim error that each tool survives** (perfect arm, one try, on a brick, across the butt): tweezer as drawn, 30 mm open, 38 of 40 at 8 mm, 37 at 10 mm, 28 at 12 mm. Needles with guide 17 of 20 at 4 mm, 10 of 20 at 6 mm. Needles without guide 20 of 20 at 2 mm, 6 of 20 at 4 mm.
- **A V twice as wide is worse** at the same depth: 25 of 40 at 4 mm and 2 of 40 at 6 mm, against 35 and 19. Its flanks are flatter, so the butt doesn't slide to the middle.
- **The needles with guide never touched brick** in these runs.
- **Cracks 10 to 30 mm wide:** a perfect arm that knows the ground gets 44 of 50 within 3 tries with the tweezer, and 15 with the guide, which doesn't fit. The printed arm's own code is tested in [Cracks](#cracks-if-the-camera-sees-the-butt-perfectly).

**Assumed, not simulated:** the needles go into the filter without pushing the butt away. A butt is held if both needles are 3 mm or more inside the filter, up to a pull of 0.2 N. Butts are dry, and the camera can tell the filter from the tobacco end. Only a test with real needles can confirm this. Structure stiffness and the reading, calibration and ground-height errors are guesses.

*Corrected on 2 January 2027.* The first version of this table gave the needles 142 of 185 and the tweezer 174. Those numbers were wrong: my simulated controller ran away during fast moves, the arm started down before it had stopped, and it used the older, heavier-loaded arm. `tests/test_real_arm.py` now checks that the arm has stopped and arrived before it goes down. The vision thread's `Glide` has not been run again since.

15 of 50 butts meant for a joint are not counted: they rolled out before the pick. Data: `results/needles.jsonl`; perfect arm: `needles_perfect_arm.jsonl`, `needles_aim_error.jsonl` (older 38 mm tweezer). Video: `results/needles_on_bricks.mp4`.

## Which arm errors matter

`python -m garbage_sim.budget 50 out.jsonl` with `ROVER_ARM=field`: the tweezer, one try, one change at a time, on the same 85 butts (50 on a brick, 35 in a joint). The aim before the tip camera's look is off by 4.5 mm in 95% of cases, the vision thread's figure for the mast camera, plus the calibration error. A difference of 5 picks or less is within chance.

<!-- table arm_errors -->
| Arm | Picked | Butts | Tip error, 95% |
| --- | --- | --- | --- |
| Field arm | 81 | 85 | 5.8 mm |
| No sag and no dead band | 82 | 85 | 2.5 mm |
| No dead band | 83 | 85 | 2.3 mm |
| Dead band 0.2 instead of 0.8 degrees | 83 | 85 | 3.5 mm |
| Play open on all joints | 78 | 85 | 7.6 mm |
| Structure doesn't bend | 82 | 85 | 5.8 mm |
| Right ground height, and the planner sees each stone | 70 | 85 | 5.3 mm |
| **Sag not corrected by the controller** | 65 | 85 | 14.2 mm |
| One elbow servo instead of two | 83 | 85 | 7.1 mm |
| No cords | 81 | 85 | 6.5 mm |
| **No cords and one elbow servo** | 83 | 85 | 6.8 mm |
| No tip camera | 78 | 85 | 9.1 mm |
| No foot switch, feels the ground by servo load | 83 | 85 | 5.8 mm |
| No foot switch, goes 6 mm deeper blindly | 79 | 85 | 8.7 mm |
| **No cords, one elbow servo, no tip camera, no foot switch; feels by load** | 71 | 85 | 11.8 mm |
<!-- end -->

I have not looked into why a planner that sees the stones does worse in joints.

Within three tries the simplest arm got 80 of 85 and the full one 83, before the last small change to the controller.

**Cheaper arm, no cords and one elbow servo** (`results/cheaper_arm.jsonl`), first try / within 3 tries:

<!-- table cheaper_arm -->
| Arm | Tweezer | Needles with V guide | Butts |
| --- | --- | --- | --- |
| Field arm | 81 / 84 | 72 / 82 | 85 |
| No cords, one elbow servo | 83 / 84 | 64 / 80 | 85 |
<!-- end -->

So the tweezer doesn't need the cords or the second servo. These runs used the simulation's own pick code. With the real arm's code below, the needles don't need them either.

A controller that corrects the joints until they arrive is a must, and lowering the servos' dead band helps the aim most. Cords, the second elbow servo, the foot switch and the tip camera can each be left out, but not all together without losing first tries. Feeling by load is my guess of what an ST3215 reports: 1% of stall as noise, and no friction in the gears, which could hide the touch.

## Code for the real arm

`rover_control/` is the code meant to drive the real arm. The simulation runs the same code, with its own servos, foot sensor and camera behind the same interfaces.

| Module | Purpose |
|---|---|
| `bus.py`, `servos.py`, `fake.py`, `bench.py` | ST3215 bus; limits on load, heat, speed and angle; fake servos; bench tests |
| `follow.py` | moves the joints without stopping at corners, and corrects them until they arrive |
| `pick.py` | approach, aim, go down until the foot feels the ground, grab, lift, check, drop, retry up to 3 times |
| `eye.py` | the vision thread's picker as the tip camera (needs `rover_vision` with `pick.py`) |
| `ground.py` | remembers the felt ground height for the next butts |
| `hand.py` | tweezer, needles, rake, foot sensor, and the lock that lets the needles out only when the foot is pressed |
| `pico/` | the same lock for a separate board, which pulls the needles in if the main computer goes silent |

**If the camera sees the butt perfectly:** 100 butts on paving stones that no setting was tuned on, same arm errors as above (`ROVER_ARM=field python -m garbage_sim.real_run real_arm_code`, rows in `results/real_arm_code.jsonl`):

<!-- table pick_code -->
| Hand | Elbow servos | Cords | Joints with open play | First try | Within 3 | Butts | Mean time |
| --- | --- | --- | --- | --- | --- | --- | --- |
| tweezer | 2 | yes | roll | 97 | 100 | 100 | 9.5 s |
| tweezer | 1 | no | turret+elbow+wrist+roll | 96 | 100 | 100 | 9.7 s |
| tweezer | 1 | no | turret+shoulder+elbow+wrist+roll | 97 | 100 | 100 | 9.6 s |
| needles | 2 | yes | roll | 91 | 94 | 100 | 10.0 s |
| needles | 1 | no | turret+elbow+wrist+roll | 92 | 97 | 100 | 9.8 s |
| needles | 1 | no | turret+shoulder+elbow+wrist+roll | 77 | 92 | 100 | 11.5 s |

Made with: model printed arm, arms 8276f3cedb, ground pavers, code 4949293c84, seeds 5000 to 5099.
<!-- end -->

- **The needles need a shoulder without play**, which its two servos give by pushing against each other. A second elbow servo and cords don't help them here.
- The first, slow version of this code took about 27 s from the parked pose and back. On the same 100 butts, cheaper arm, it picked 95 / 100 with the tweezer and 78 / 90 with the needles. The time is now from in front of the tin and back to it, as between two butts.
- Joints turn at up to 1.2 rad/s, a quarter of the servo's no-load speed. Load stayed below 35% of stall.
- **Measure the servo's lag first.** The code leads each target by 0.1 s, a guess. If the true lag is 0.05 s, the needles drop to 41 of 80 at the first try and the tweezer to 68. At 0.1 s they get 75 and 76, at 0.15 s 78 and 77 (80 butts used for tuning, cheaper arm).
- The arm settles 14 mm above the ground before it touches down. Without that, the elbow crosses its dead band on the way down and the tip drifts 5 to 10 mm.
- Not counted: driving, and the time the camera program needs for a picture.
- The tweezer needs no Pico. Only the needles do.

*Corrected on 2 January 2027.* A table here showed the needles level with the tweezer (95 and 98 of 100). Those runs simulated the stronger v1.1 arm by mistake. The study now refuses to run on it, every row stores its settings, and `python -m garbage_sim.tables` builds all tables in this section and the two before it from the result files.

Not done: `pico/main.py` has never run on a board and refuses to start until the foot table and needle positions are measured. The circuit that joins its UART to the one-wire servo bus is not drawn.

**Slow mode is the default.** `Settings()` keeps the hand at 0.25 m/s or less. The runs above use `FAST`. It costs about 2 s per butt, here with the camera seeing the butt perfectly:

<!-- table more_picks -->
| Run | Ground | Hand | First try | Within 3 | Butts | Mean time |
| --- | --- | --- | --- | --- | --- | --- |
| slow mode | paving stones | tweezer | 47 | 50 | 50 | 11.4 s |
| slow mode | paving stones | needles | 45 | 49 | 50 | 11.9 s |
<!-- end -->

**Servo lag:** `python -m rover_control.bench lag` measures it on one servo, apart from the dead band. Tried only on a fake servo.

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
