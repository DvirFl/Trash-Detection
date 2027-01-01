# Rover vision and navigation (v0.1)

Finds cigarette butts, aims the arm at them, and drives the JPL Open Source Rover (OSR) over an area.
Message formats: [INTERFACE.md](INTERFACE.md).

```
camera -> detect -> localize -> garbage_map -> mission -> drive command
                       |             ^            |
                    terrain        fleet      GraspTarget -> arm -> GraspResult -> learn
```

| Module | Job |
|---|---|
| `detect.py` | rotated boxes from a YOLO26n-OBB model, in full-resolution tiles |
| `localize.py` | box + depth -> position, yaw and size in `base_link`; crack direction and width up close |
| `garbage_map.py` | fuses sightings, forgets ghosts, remembers failed grasps |
| `terrain.py` | blocks steps, curbs and posts from depth |
| `plan.py` | coverage lanes, A*, docking, 0.45 m turning radius, wheel-footprint safety check |
| `mission.py` | search, approach, look (5 stopped frames), grasp |
| `fleet.py` | shares locations and claims between rovers; accepts drone reports in GPS coordinates |
| `learn.py` | saves unsure and failed cases for labelling |
| `ros_node.py` | ROS 2 adapter for `osr-rover-code`. **Never run yet** |
| `sim.py` | light camera and drive simulation for closed-loop tests |

## Hardware

| Part | Why | Price seen Jan 2027 |
|---|---|---|
| Luxonis OAK-D Pro, 66 deg lens, on a mast at (0.05, 0, 0.50) m, 50 deg down | a 27 mm butt is about 45 px long at 0.9 m; depth from 20 cm | $429 |
| RealSense D405 on the picker's roll joint | second look for butts in cracks; works from 7 cm | $325 |
| Jetson Orin Nano Super, next to the OSR's Raspberry Pi | runs the detector; speed on it not measured yet | $399 |

Flat sidewalk needs only the mast camera. Buy the D405 when cracks are next.

## Results

Detector on 117 real photos it never saw (42 with butts, 120 butts), shrunk to the scale the mast camera sees:

| Confidence | Butts found | Detections that are butts |
|---|---|---|
| 0.10 | 69 % | 25 % |
| 0.20 (used) | 62 % | 35 % |
| 0.50 | 39 % | 52 % |

This is not good enough for the field. It was trained for 12 passes on a CPU, on 78 real photos with butts.
Most false alarms are other litter, wood chips and paper. The rover also rejects anything of the wrong real
size, which photos can't show. `results/unseen_photos.jpg`: 8 random test photos, green = true, red = found.

| Simulated test | Result |
|---|---|
| 20 frames from `garbage_sim`, which the detector never trained on | 15 of 15 on flat sidewalk, 15 of 26 in scenes with cracks, 3 false alarms |
| Position error in those frames, perfect camera mounting | 1.2 mm median, 4.8 mm at 95 % |
| Closed loop, trained detector, 4 runs | 20 of 20 butts picked, 12 grasps at something else |
| Closed loop, perfect detector, 12 runs, half with a post in the way | 120 of 120 picked, no contact with post or curb |
| Aiming error there, mounting error 0.1 deg and 1 mm | 2.3 mm median, 4.3 mm at 95 % |
| Wrist look into a 15 mm crack, jaw tips in view | about 0.3 mm spread plus 0.5 mm offset |

In the closed loop, a grasp succeeds when the aim is close enough; the real grasp physics is in `garbage_sim`.

## Run it

```bash
pip install -e .[train,test] && pytest
python scripts/run_sim.py --seeds 0 1                         # perfect detector, seconds
python scripts/run_sim.py --model models/butts.onnx --length 2.5 --butts 5
python scripts/download_data.py taco
python scripts/prepare_data.py --repo-data ../data --taco taco --synthetic SYN --exclude data/bad_labels.txt --out ds
python scripts/train.py --data ds/data.yaml --epochs 100 --device 0       # on a GPU, e.g. Colab
python scripts/mine_negatives.py --model runs/butts/weights/best.onnx --data ds   # then train again
python scripts/evaluate.py --model runs/butts/weights/best.onnx --photos ds/photos.json
```

`SYN` is `datasets/cig_butts/train` of github.com/pavolmarak/mask_rcnn_cig_butts.

## Before the first field test

1. Train on a GPU with more photos, including about 300 from the real mast camera on the real sidewalk.
2. Calibrate the mast camera to the arm to about 0.1 deg and 1 mm, by touching a printed marker with the picker.
3. Replace wheel odometry with a fused estimate (wheels, the camera's IMU, visual odometry).
4. Keep a person with a stop button next to the rover. People and animals are not detected as such, only as obstacles.

Later: outlines for bent butts, sidewalk/road/grass recognition, more litter classes, drone reports.

## Data and licences

- TACO photos and labels: Creative Commons (each photo's record) or ODbL (OpenLitterMap). One bad label is listed in `data/bad_labels.txt`.
- The public "CigWasteNet" set is the same 2,000 synthetic images as the set above, although it is described as real photos. Scores on it say little about real sidewalks.
- Ultralytics YOLO is AGPL-3.0. Fine for this open project; a closed product needs their paid licence or another model. Only `train.py` imports it.
