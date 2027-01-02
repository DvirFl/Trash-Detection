# Rover vision and navigation (v0.3)

Finds litter of 11 types, butts first, aims the arms at it, and drives the JPL Open Source Rover (OSR) over an area.
Message formats: [INTERFACE.md](INTERFACE.md).

```
camera -> detect -> localize -> garbage_map -> mission -> drive command
                       |             ^            |
                    terrain        fleet      GraspBatch -> arms -> GraspResult -> learn
```

| Module | Job |
|---|---|
| `detect.py` | rotated boxes from a YOLO26n-OBB model, in full-resolution tiles |
| `localize.py` | box + depth -> position, yaw, size and height in `base_link`; filter end of a butt; cracks up close |
| `taxonomy.py` | TACO names -> the 11 types |
| `garbage_map.py` | fuses sightings, forgets ghosts, remembers failed grasps |
| `terrain.py` | blocks steps, curbs and posts from depth |
| `crew.py` | where to stop so that every arm has work, and which arm takes what |
| `plan.py` | arm reach areas, best place to stop, coverage lanes, A*, docking, 0.45 m turning radius, wheel-footprint safety check |
| `mission.py` | search, approach, look (5 stopped frames), grasp |
| `trust.py` | is it trash? Grab, look closer with the arm camera, or leave |
| `calibrate.py` | body camera to any tool that can touch a mark ([CALIBRATION.md](CALIBRATION.md)) |
| `pick.py` | pictures and joint positions in, small joint moves out, down to touch-down; records and replays each pick |
| `outline.py`, `servo.py` | find the item up close and guide the jaws down with a camera at the tip ([AIM.md](AIM.md)) |
| `fleet.py` | shares locations and claims between rovers; accepts drone reports in GPS coordinates |
| `learn.py` | saves unsure and failed cases for labelling |
| `ros_node.py` | ROS 2 adapter for `osr-rover-code`. **Never run yet** |
| `sim.py` | light camera and drive simulation for closed-loop tests |

## Hardware

| Part | Why | Price seen Jan 2027 |
|---|---|---|
| Luxonis OAK-D Pro, 66 deg lens, on a mast at (0.165, 0, 0.50) m, 50 deg down | a 27 mm butt is about 45 px long at 0.9 m; depth from 20 cm | $429 |
| RealSense D405 on each front arm's roll joint | second look for butts in cracks; works from 7 cm | $325 |
| Jetson Orin Nano Super, next to the OSR's Raspberry Pi | runs the detector; speed on it not measured yet | $399 |

Flat sidewalk needs only the mast camera. Buy the D405 when cracks are next.

## Results

**Trash against nature** (`scripts/tradeoff.py`): 278 real photos with 910 items on vegetation, sand, soil or stones, and 210 photos of
nature without trash, all kept out of training. Target: at most 5 wrong grabs in 100.

| Confidence limit | Trash missed in one photo | Detections not on labelled trash | The same, with the nature photos |
|---|---|---|---|
| 0.1 | 50 % | 46 of 100 | 55 of 100 |
| 0.2 | 70 % | 30 of 100 | 36 of 100 |
| 0.3 | 87 % | 26 of 100 | 33 of 100 |

A hand check of 100 of the wrong detections at 0.2 showed at least 22 to be trash that nobody had labelled, so the true rate is
about 20 to 23 of 100. A second look at the item in a zoomed crop (`scripts/close_look.py`) lowers wrong ones from 25 to 20 of 100 when
half of the detections are kept. These crops add few new pixels; a real arm camera should do better, but that is not measured.

Typical mistakes: torn dry leaves and bark taken for butts, shells and round stones taken for bottles.

**Rendered Israeli paving** (`scripts/confusion.py <frames>`): 24 frames from the simulation with 120 butts and 768 look-alikes, at confidence 0.25. Found 71 of 120 butts,
and 71 of 110 things called a butt are one. Taken for butts: 29 of 78 butt-sized twigs, 3 of 89 pieces of bark, 3 of 94 olive stones, 1 of 201 sunflower shells, and no carob pod,
leaf, pine needle or pebble. The shapes are simple, so this shows what gets confused, not how often it will happen outdoors.

**Several pictures while the cart rolls up** (`scripts/roll_up.py`, 16 simulated streets, 80 butts, a picture every 10 cm): the map averages the log odds over all pictures that show a place, and a picture
without the item counts against it (`GarbageMap(patient=True)`, detector limit 0.05, then `likely(least)`). These streets hold 6 look-alikes per butt.

| Butts found | False alarms per butt, last picture only | Average of 7 pictures | `least` |
|---|---|---|---|
| 60 % | 0.33 | 0.23 | 0.33 |
| 70 % | 0.46 | 0.34 | 0.20 |
| 80 % | 1.28 | 0.80 | 0.12 |
| 90 % | 2.21 | 2.67 | 0.04 |

Use 0.12: 80 % of the butts. Below it, false alarms grow fast. The limits were read off these same streets, and not checked on real video yet.

**Distance:** butts are found as well at 45 px as at 55 px long. At 35 px (about 1 m ahead) 49 % instead of 54 % are found, at 28 px
(1.3 m ahead) 35 %. So search lanes should be at most 1.3 m apart.

**Full resolution:** the OAK-D Pro's colour sensor has [4056 x 3040 pixels](https://docs.luxonis.com/hardware/products/OAK-D%20Pro.md), 2.1 times
our 1920 x 1440 in each direction. A butt then covers as many pixels at 1.65 m ahead as now at 0.95 m, if the lens is sharp enough, which
the 4K phone clips will show. `detect.FarNear` uses full detail only for the far part: 32 tiles instead of 48 (now 12), about 0.23 s per picture
on the Jetson going by published speed.

**Strong sun** (made by editing 105 test photos, 38 butts, so differences under about 15 points mean little): butts found 45 % as taken, 34 % when
overexposed, 47 % overexposed with hard shadows. Shadows do no visible harm; keep the exposure low enough that pale paving isn't white.

Type detector (`models/litter.onnx`) on 349 real photos it never saw, at confidence 0.2. **Not usable for choosing
grippers yet.** It had 5 passes on a CPU; `train_colab.ipynb` trains a larger model for up to 4 hours on a GPU, with all TACO photos
and 1,590 photos of nature.

| | Found | Found with the right type | Detections of this type that are right |
|---|---|---|---|
| Any litter (1,211 items) | 29 % | 15 % | |
| Cigarette butt (146) | 54 % | 54 % | 44 % |
| Can (45) | 58 % | 13 % | 30 % |
| Bottle (113) | 41 % | 8 % | 36 % |
| Wrapper (258) | 31 % | 27 % | 24 % |

Most mistakes call a can, bottle or carton a wrapper. Length, width and height do not depend on the type, so the arms
can fall back on size. On the same photos, an older butt-only model (no longer in the repository) finds 60 % of butts, but only
21 % of its butt detections are right: learning other litter halved the false alarms.

In 20 mixed frames from `garbage_sim` (simple solid shapes, confidence 0.1), size and position hold up although the
types do not: butts 58 of 65 found, 1.1 mm median position error; cans 14 of 15 (3.0 mm); cups 14 of 15 (2.2 mm);
bottles 10 of 13 (5.4 mm). Measured heights were 55, 59 and 63 mm, close to the modelled sizes. No can or cup got the
right type. Glass shards were mostly missed (2 of 13).

**Two or four arms** (`scripts/compare_arms.py`): general garbage, 5 items per m2 on 3.6 x 5 m, 8 layouts, stops planned by `crew.py`,
gripper changes and 2 % odometry drift included. One mast camera: small items are seen up to 0.95 m ahead. Items per minute:

| How the rover learns where items are | Two front arms | Four arms | Gain |
|---|---|---|---|
| Looks as it goes | 6.8 | 8.5 | 1.26x |
| Drives all lanes once, then picks | 7.4 | 9.7 | 1.31x |
| Gets a free map, for example from a drone | 8.4 | 12.8 | 1.53x |
| Looks as it goes, sight 1.8 times longer | 7.9 | 11.3 | 1.43x |

Four arms wait for work most of the time (each is busy 24 to 30 % when the rover looks as it goes). Sight is the limit, not reach.

**Driving loop** (`run_sim.py --share --arms 4`, perfect detector, 12 butts and 8 other items on 4 x 2 m, 6 layouts): 118 of 120 picked with
2 grabs at nothing, and 117 of 120 with none when it scans first. Litter already on the map serves as landmarks against drift. An item
is grabbed from memory only if it was seen within the last 3 m of driving.

Earlier tests, with the mast 115 mm further back:

| Test | Result |
|---|---|
| Butt-only detector on 20 `garbage_sim` frames | 15 of 15 on flat sidewalk, 15 of 26 in scenes with cracks, 3 false alarms |
| Position error in those frames, perfect camera mounting | 1.2 mm median, 4.8 mm at 95 % |
| Closed loop, butt-only detector, 4 runs | 20 of 20 butts picked, 12 grasps at something else |
| Closed loop, perfect detector, 12 runs, half with a post in the way | 120 of 120 picked, no contact with post or curb |
| Aiming error there, mounting error 0.1 deg and 1 mm | 2.3 mm median, 4.3 mm at 95 % |
| Wrist look into a 15 mm crack, jaw tips in view | about 0.3 mm spread plus 0.5 mm offset |

In the closed loop, a grasp succeeds when the aim is close enough; the real grasp physics is in `garbage_sim`.

## Run it

```bash
pip install -e .[train,test] && pytest
python scripts/run_sim.py --seeds 0 1 --butts 20 --other 6 --arms 2       # perfect detector, under a minute each
python scripts/run_sim.py --model models/litter.onnx --length 2.5 --butts 5
```

Score phone clips ([RECORDING.md](RECORDING.md)):

```bash
python scripts/score_clips.py prepare --clips clips --out scored     # one flat picture of the ground per clip
# correct scored/*/truth.json by looking at scored/*/ground.jpg
python scripts/score_clips.py report --out scored                    # found per frame, found at least once, wrong, litter per m2
```

Training: [open the notebook in Colab](https://colab.research.google.com/github/DvirFl/Trash-Detection/blob/vision-navigation/vision/train_colab.ipynb),
choose a GPU and run all cells. The same steps run locally:
`download_data.py`, `prepare_data.py`, `train.py`, `mine_negatives.py`, `evaluate.py`.

## Before the first field test

1. Train on a GPU with all TACO photos, and add about 300 from the real mast camera on the real sidewalk.
2. Calibrate the mast camera to the arm to about 0.1 deg and 1 mm, by touching a printed marker with the picker.
3. Replace wheel odometry with a fused estimate (wheels, the camera's IMU, visual odometry).
4. Keep a person with a stop button next to the rover. People and animals are not detected as such, only as obstacles.

Later: outlines for bent butts, sidewalk/road/grass recognition, more litter classes, drone reports.

## Data and licences

- TACO photos and labels: Creative Commons (each photo's record) or ODbL (OpenLitterMap). One bad label is listed in `data/bad_labels.txt`.
- Nature photos: Open Images V7, CC BY 2.0. Author and page of each are in `data/nature_photos.json`.
- Dog poop, later: [ScatSpotter](https://arxiv.org/abs/2412.16473), about 9,300 phone photos with 6,600 outlines, CC BY 4.0, mostly one city. Not in the training yet.
- The public "CigWasteNet" set is described as real photos, but its 2,000 images are the same as a public synthetic set
  (github.com/pavolmarak/mask_rcnn_cig_butts). Only the butt-only model saw some of them.
- Ultralytics YOLO is AGPL-3.0. Fine for this open project; a closed product needs their paid licence or another model. Only `train.py` and `train_check.py` import it; `butt_check.onnx` started from its YOLO11n-cls weights.
