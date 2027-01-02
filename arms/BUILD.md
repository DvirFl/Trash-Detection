# Build guide: one arm with needle hand and rake

![The arm on the cart](cad_arm.png)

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

**Arm**

| Part | Count | Size as printed, mm | Plastic, g each | Supports |
|---|---|---|---|---|
| turret_plate | 1 | 92 x 92 x 9 | 34.9 | servo pocket |
| turret_ring | 1 | 92 x 92 x 26 | 45.4 | no |
| bearing_spacer | 1 | 65 x 65 x 6 | 1.6 | no |
| turret_rotor | 1 | 55 x 55 x 27 | 31.6 | no |
| turret_clamp | 1 | 55 x 55 x 2 | 3.5 | no |
| shoulder_housing | 1 | 42 x 59 x 97 | 74.3 | lower pocket, foot |
| elbow_housing | 1 | 81 x 59 x 76 | 98.7 | lower pocket, clamp |
| elbow_blank | 1 | 45 x 25 x 30 | 16.9 | bearing seat |
| elbow_blank_rotor | 1 | 20 x 20 x 12 | 1.8 | no |
| servo_plate | 4 | 54 x 42 x 2 | 2.6 | no |
| cheek | 4 | 124 x 32 x 7 | 13.4 | no |
| cross_block_25 | 1 | 34 x 84 x 32 | 47.4 | no |
| cross_block_20 | 1 | 34 x 84 x 32 | 51.5 | no |
| spring_mast | 2 | 42 x 120 x 7 | 13.3 | no |
| wrist_housing | 1 | 85 x 38 x 34 | 33.0 | yes |
| wrist_plate | 1 | 36 x 31 x 2 | 1.5 | no |
| wrist_puck | 1 | 18 x 18 x 8 | 1.3 | no |
| wrist_yoke | 1 | 54 x 54 x 72 | 48.2 | yes |
| roll_plate | 1 | 52 x 48 x 2 | 3.1 | no |
| butt_tin | 1 | 73 x 85 x 122 | 52.1 | no |

Together about 638 g, without supports.

**Needle hand**

| Part | Count | Size as printed, mm | Plastic, g each | Supports |
|---|---|---|---|---|
| hand_base | 1 | 77 x 82 x 28 | 11.3 | camera frame |
| camera_frame | 1 | 38 x 38 x 7 | 2.2 | no |
| hand_carriage | 1 | 38 x 82 x 29 | 18.7 | yes |
| pinion | 1 | 22 x 22 x 8 | 1.3 | no |
| magnet_ring | 1 | 18 x 11 x 4 | 0.4 | no |
| needle_nose | 1 | 90 x 60 x 25 | 28.8 | yes |
| needle_cover | 1 | 45 x 60 x 5 | 5.1 | no |
| needle_crosshead | 1 | 58 x 62 x 10 | 2.2 | rack |
| needle_holder_l | 1 | 19 x 16 x 6 | 0.4 | no |
| needle_holder_r | 1 | 19 x 16 x 6 | 0.4 | no |

Together about 71 g, without supports.

**Rake hand**

| Part | Count | Size as printed, mm | Plastic, g each | Supports |
|---|---|---|---|---|
| rake_frame | 1 | 87 x 51 x 55 | 29.0 | yes |
| rake_left | 1 | 126 x 45 x 60 | 25.1 | yes |
| rake_right | 1 | 126 x 45 x 60 | 25.6 | yes |
| rake_puck | 1 | 18 x 18 x 8 | 1.3 | no |

Together about 81 g, without supports.

**Tweezer front parts**

| Part | Count | Size as printed, mm | Plastic, g each | Supports |
|---|---|---|---|---|
| jaw_left | 1 | 44 x 38 x 22 | 4.7 | yes |
| jaw_right | 1 | 44 x 38 x 22 | 4.7 | yes |
| blade_cover | 2 | 9 x 18 x 3 | 0.3 | no |

Together about 10 g, without supports.

"Yes" means normal supports. Print the two housings with one servo pocket facing up. The butt tin can be any box of about 70 x 82 x 120 mm, and the can box any open box of 200 x 400 x 150 mm.

**Time:** my guess is 25 hours of your work without the cart, against 30 for the older version. The printer runs for another 30 to 40 hours.

## Tubes, needles and wires

| Part | Length | Holes, 4.5 mm, straight through, from the shoulder end |
|---|---|---|
| Upper tube, 25 mm | 174.8 mm | 13.8 and 149.8 mm |
| Forearm tube, 20 mm | 132.1 mm | 13.8 and 115.8 mm |

- **Needles:** cut the eye off, 36.5 mm long from the tip. Glue each one into its `needle_holder` with 22 mm sticking out, and press a 2 x 8 mm pin into the holder. Use pliers and glasses, because needles snap.
- **Rake wires:** ten pieces of 1.6 mm spring steel, 50 mm long. 16 mm goes into the jaw, then bend the rest inwards to the line in `wires` in `cad/rake.py`. Round the ends and glue them in.
- **Deck:** 356 mm above the ground. Turret centre 70 mm behind the front edge and 90 mm left of the middle. Four M4 holes on a 72 mm square and a 57 x 37 mm slot, with `turret_plate` as the drill template.
- **Without the cart:** bolt the turret to any table edge 356 mm above the test ground, with at least 10 kg behind it. `cad/stand.py` has a plywood stand.

## Assembly order

1. **Set the servo IDs one at a time**, before building: 1 turret, 2 and 3 shoulder, 4 and 5 elbow, 6 wrist, 7 roll, 8 needle hand, 9 rake. Centre each servo.
2. The two servos of a pair face away from each other, so they turn in opposite directions. Set that in software, and **test each pair without load first**. Otherwise they fight each other and overheat.
3. Turret: bearings and spacer into the ring from below, rotor from above, clamp from below. Screw the servo under the plate, then bolt ring and plate to the deck.
4. Bolt the shoulder housing to the rotor, then the rotor to the servo horn, with a long key through the hole in the housing. Put in the shoulder servos last.
5. Cheeks, cross blocks and tubes. Then the elbow, wrist and roll.
   - **Elbow blank:** the standard arm has one elbow servo, with ID 4. In the other pocket goes the printed `elbow_blank`, with the same screws. Press a 688-2RS bearing (8 x 16 x 5 mm) into it and put `elbow_blank_rotor` through, held from behind by an M3 x 12 screw and washer. The cheek screws to the rotor as to a servo horn. For the rake, fit servo 5 there instead.
6. Needle hand: servo and pinion first. Then the nose on its two guide rods, holders and crosshead, and the cover last. Slide it by hand: the tips must stay inside the V. Check that the needles do not touch each other.
   - **Tip camera:** screw the board to the back of `camera_frame`, and the frame between the two arms of the base with four M3 x 8 screws. Set the screws in the curved slots to the middle, which points the camera 45 mm beyond the tips, and tighten. Calibrate the camera again after every change, because the lens moves by about 1 mm.
   - **Paint:** matt dark grey on everything below the base plate that the camera sees: carriage, nose, cover, V guide, jaws and blades. Not the needles, the rubber tips, or sliding faces. Hide the needles behind the foot while you paint.
   - **Foot sensor:** glue the 49E into the pocket in the carriage, wires up, and the magnet into `magnet_ring`. Glue the ring onto the head of the left slide screw. Write down the reading at 0, 2, 7 and 14 mm of travel. If 0 and 2 mm look alike, turn the magnet over or use a stronger one.
   - **Needle servo cable:** run it on its own to the Pico board, not in the chain with the other servos. Ground is shared. The servo bus is one wire for both directions, so the board needs a small joining circuit. That circuit is not drawn yet.
   - **Tweezer instead of needles:** take off the cover, crosshead, holders and nose. Slide the two jaws onto the same guide rods, at equal distance from the middle. Blades: 4 x 0.9 mm spring steel, outline in `blade` in `cad/tweezer.py`. Round the corners, and dip the last 8 mm in liquid rubber, 0.5 mm thick on the inside.
7. Springs last, on the mast hole 50 mm above the shoulder axis. Hook them with the arm pointing up, when they are loose. Keep fingers away from the cheeks.
8. **Swapping hands:** power off, cap on the needles, undo four M3 screws and one servo plug.

## Dust

Nothing has to be added for the first test. For longer use:

| Place | Protection |
|---|---|
| Turret bearings | Sealed type (2RS), so nothing |
| Servo output shafts | A felt ring, 20 mm inside, 1.5 mm thick, in the gap between plate and cheek. No dust rating is published for these servos |
| Cable windows in the housings | Cloth tape over the gap |
| Needle racks, rods and slide | No cover and **no grease**, which holds sand. Use dry PTFE spray and brush them after each session |
| Camera glass | Wipe before each run |

Log servo temperature from the bus. Stop at 65 C, and keep the arm in the shade between runs.
