# Build guide: one arm with a tweezer

![The arm on its test stand](cad_arm.png)

```
pip install build123d python-fcl
python3 -m cad.build cad_files     # STL (turned for printing) and STEP
python3 -m cad.check               # fit, collisions, loads
```

**These parts have never been printed.** The servo outline comes from a [published STS3215 model](https://github.com/TheRobotStudio/SO-ARM100). Measure your servos first, and print one `servo_plate` and the `wrist_housing` as a fit test before the rest.

## Material

Print in **ASA**, in white or light grey: 4 walls, 30% infill, 0.2 mm layers.
- [ASA resists sunlight and heat up to about 93 C](https://help.prusa3d.com/article/asa_5078). It needs an enclosed printer and fresh air, because it smells.
- One ASA maker gives [75 C as the limit under light load](https://eolasprints.com/en-il/products/asa-filament).
- Do not use PLA: it softens at about 60 C, which a part in strong sun can reach. PETG is good enough for indoor tests.
- No printer? Send the STEP files to a print shop. The cheeks and servo plates can also be cut from aluminium.

## Printed parts

| Part | Count | Size as printed, mm | Plastic, g each | Supports |
|---|---|---|---|---|
| turret_plate | 1 | 92 x 92 x 9 | 35 | servo pocket |
| turret_ring | 1 | 92 x 92 x 26 | 45 | no |
| bearing_spacer | 1 | 65 x 65 x 6 | 2 | no |
| turret_rotor | 1 | 55 x 55 x 27 | 32 | no |
| turret_clamp | 1 | 55 x 55 x 2 | 4 | no |
| shoulder_housing | 1 | 42 x 59 x 97 | 74 | lower pocket, foot |
| elbow_housing | 1 | 81 x 59 x 76 | 99 | lower pocket, clamp |
| servo_plate | 4 | 54 x 42 x 2 | 3 | no |
| cheek | 4 | 124 x 32 x 7 | 13 | no |
| cross_block_25 | 1 | 34 x 84 x 32 | 47 | no |
| cross_block_20 | 1 | 34 x 84 x 32 | 51 | no |
| spring_mast | 2 | 42 x 120 x 7 | 13 | no |
| wrist_housing | 1 | 85 x 38 x 34 | 33 | yes |
| wrist_plate | 1 | 36 x 31 x 2 | 2 | no |
| wrist_puck | 1 | 18 x 18 x 8 | 1 | no |
| wrist_yoke | 1 | 54 x 54 x 72 | 48 | yes |
| roll_plate | 1 | 52 x 48 x 2 | 3 | no |
| tweezer_base | 1 | 28 x 82 x 8 | 8 | no |
| tweezer_carriage | 1 | 38 x 82 x 29 | 19 | yes |
| jaw_left | 1 | 44 x 38 x 22 | 5 | yes |
| jaw_right | 1 | 44 x 38 x 22 | 5 | yes |
| blade_cover | 2 | 9 x 18 x 3 | 0 | no |
| pinion | 1 | 22 x 22 x 8 | 1 | no |
| butt_tin | 1 | 93 x 85 x 122 | 60 | no |

Total plastic about 0.66 kg, without supports.

"Yes" means normal supports. Print the two housings with one servo pocket facing up. The butt tin can be any box of about 90 x 82 x 120 mm.

## Tubes, blades and stand

| Part | Length | Holes, 4.5 mm, straight through, from the shoulder end |
|---|---|---|
| Upper tube, 25 mm | 224.8 mm | 13.8 and 199.8 mm |
| Forearm tube, 20 mm | 182.1 mm | 13.8 and 165.8 mm |

- **Blades:** 4 x 0.9 mm spring steel, 56 mm long after bending. Bend each one inward by about 3 degrees, so that the tips meet first, and add a 0.8 mm lip at the tip. `blade` in `cad/tweezer.py` has the exact outline. Round the corners and edges.
- **Stand:** the turret bolts to an 18 mm plywood tower, 356 mm above the board, which is the height of the rover's deck. The arm works above the board, so its weight cannot tip the stand. Saw a 57 x 37 mm slot in the top for the turret servo, and use `turret_plate` as the drill template. For a test on a real pavement, leave the board off and put at least 10 kg on a shelf in the tower.

## Assembly order

1. **Set the servo IDs one at a time**, before building: 1 turret, 2 and 3 shoulder, 4 and 5 elbow, 6 wrist, 7 roll, 8 tweezer. Centre each servo.
2. The two servos of a pair face away from each other, so they turn in opposite directions. Set that in software, and **test each pair without load first**. Otherwise they fight each other and overheat.
3. Turret: bearings and spacer into the ring from below, rotor from above, clamp from below. Screw the servo under the plate, then bolt ring and plate to the deck.
4. Bolt the shoulder housing to the rotor, then the rotor to the servo horn, with a long key through the hole in the housing. Put in the shoulder servos last.
5. Cheeks, cross blocks and tubes. Then the elbow, wrist and roll.
6. Tweezer: servo and pinion first, then the jaws at equal distance from the middle, then the guide rods.
7. Springs last. Hook them on the top hole of the masts with the arm pointing up, when they are loose. Keep fingers away from the cheeks.

## Loads

Worst case over the field test area with the real part sizes, as a share of the torque the servos can hold all day:

| Joint | With springs | Without springs |
|---|---|---|
| Shoulder, 2 x STS3250 | 84% | 117% |
| Elbow, 2 x ST3215 | 64% | 64% |
| Wrist, ST3215 | 6% | 6% |

- The moving arm weighs about 1.3 kg. This assumes that printed parts are 70% solid.
- Without springs the arm still moves, but hold it stretched out for a few seconds only.
- Waiting pose: shoulder -80, elbow 150, wrist 0 deg. The simulated carry pose would push this tweezer into the deck.
- Limits for the software: shoulder -190 to 30, elbow 0 to 150, wrist -95 to 110 deg.

## Differences from the simulated arm

- The elbow and shoulder are 94 mm wide, not 50 to 70 mm. That is fine for one arm. Check collisions again before mounting two or four.
- The tweezer bolts on directly: there is no gripper change, and it is 89 mm wide across the slide.
- Blades reach 46 mm beyond their clamps, not 50 mm.

## Dust

Nothing has to be added for the first test. For longer use:

| Place | Protection |
|---|---|
| Turret bearings | Sealed type (2RS), so nothing |
| Servo output shafts | A felt ring, 20 mm inside, 1.5 mm thick, in the gap between plate and cheek. No dust rating is published for these servos |
| Cable windows in the housings | Cloth tape over the gap |
| Tweezer racks, rods and slide | No cover and **no grease**, which holds sand. Use dry PTFE spray and brush them after each session |
| Gripper coupling, later | A printed cap when no gripper is on, and a brush at the rack |

Log servo temperature from the bus. Stop at 65 C, and keep the arm in the shade between runs.
