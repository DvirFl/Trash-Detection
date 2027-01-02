# Test and purchase plan

Stop at the first step that fails. Buy for a step only after the one before it has passed.

| Step | Cost | Pass |
|---|---|---|
| 1. Needles and tweezers by hand | free | 18 of 20 dry butts held by at least one of them |
| 2. One servo and a stick | $27 plus a 12 V supply | play closed to 0.2 degrees, 60 C or less |
| 3. One printed joint in the sun | about $10 of plastic | bends 0.5 mm or less |
| 4. Full arm, indoors | the rest of [PARTS.md](PARTS.md) | 3 mm in 19 of 20 tries |

## 1. Needles and tweezers by hand (under 45 minutes)

**You need:** two sewing needles about 0.8 mm thick, two corks, pliers, ordinary flat-tipped tweezers, gloves, 60 dry butts (20 round, 20 stepped on, 20 bent), a flat tile, two bricks or tiles with a 10 mm gap, a kitchen scale.

1. Put each needle in its own cork as a handle, with about 20 mm of the point free. Wrap ten spare butts in a damp cloth for later.
2. Lay half of each kind on the flat tile, and the other half in the gap between the bricks.
3. **Tweezers first,** because they don't damage the butt. Hold them upright, close them across the butt, lift, shake three times, hold for 5 seconds, and let go. Count only the first try.
4. **Needles on the same butts.** Push them into the top of the **filter**, 8 mm apart along the butt, each leaning about 35 degrees from vertical so that the points meet about 6 mm deep. Hold both corks together, and lift, shake and hold as before.
5. Pull the needles straight back out while a fork holds the butt down. Note if it comes off cleanly.
6. For five butts of each kind, lay the butt on the scale and read the push that one needle needs.
7. Repeat steps 3 and 4 with the ten damp butts.

| | Tweezers, flat /10 | Tweezers, gap /10 | Needles, flat /10 | Needles, gap /10 | Needles came off cleanly /20 | One needle's push, g |
|---|---|---|---|---|---|---|
| Round | | | | | | |
| Stepped on | | | | | | |
| Bent | | | | | | |
| Damp, flat only | | | | | | |

| Result | Decision |
|---|---|
| Needles hold 18 of 20 for each dry kind, and at most 2 stick | Needles pass. Try both hands on the arm in step 4 |
| Tweezers hold 18 of 20 for each dry kind, and needles don't | Build only the tweezer hand |
| Only bent or flat ones fail with needles | Repeat those at 25 and 45 degrees |
| One needle needs more than 150 g | Tell me: the slide spring presses the hand down with only about 120 to 330 g |
| Both fail | Stop, and tell me how they failed |

Your hand aims better than the arm will. So this test shows if a tool can hold a butt, not how often the arm will hit one. In the simulation, with rendered camera pictures, the tweezer picked 84 of 100 butts at the first try and the needles 72, and the tweezer forgave more aim error.

## 2. One servo (half a day)

**Buy:** one ST3215, its bus adapter and a 12 V, 10 A supply. All are used in the arm later.

1. Clamp the servo to a table and screw a 300 mm stick to its horn. At the end, 1 mm is 0.19 degrees.
2. **Play:** push the end up and down lightly. Expect about 4.6 mm.
3. **Play closed:** hang 35 g from the end, which is 0.1 N*m. Push again. Pass: 1 mm or less.
4. **Dead band under load:** hang 100 g from the end of the stick, about 0.3 N*m. Command 0.1 degree steps until the stick moves, in both directions. Repeat at smaller dead band settings, and find the smallest one at which the servo neither hums nor hunts back and forth. Write down the factory value and that one. About 0.2 degrees would be good. This is the most useful number of the whole step: in simulation, going from 0.8 to 0.2 degrees cuts the tip error from 5.6 to 3.4 mm. `rover_control/bench.py` in the simulation's pull request 12 has `steps` and `dead-band` commands for it, so far run only on a simulated servo.
5. **Lag:** with the 100 g weight still on the stick, run `python -m rover_control.bench lag` (in pull request 13, so far run only on a simulated servo). The servo swings 40 degrees to and fro at four speeds, so keep clear. Write down the seconds it prints, and put them into `Follower(lag=...)`. The simulation assumes 0.1 s. If the real figure is 0.05 s and nobody changes the setting, first-try picks of 80 butts drop from 75 to 41 with the needles, and from 76 to 68 with the tweezer.
6. **Heat:** hang 250 g at 200 mm, half the servo's rating, for 30 minutes. Keep hands and feet clear. Pass: 25 C or less above the room, so 60 C or less on a 35 C day. Stop at 65 C.

If step 3 or 4 fails, repeat with one STS3250 before buying the rest.

## 3. One printed joint (one sunny day)

Print a `cheek` in light ASA. Clamp one end flat, hang 1 kg from the other, and leave it in full sun from 11:00 to 15:00. Measure the height of the end before, and after it has cooled. Pass: 0.5 mm or less. Also check that a servo fits a printed `servo_plate`.

## 4. Full arm, indoors

1. Run the pair of shoulder servos without load first. Then let them push lightly against each other, and check that the play closes. The needles need this.
2. Lay paper on the floor, with 20 crosses over the work area. Move the tip to each and mark where it lands. First without the camera, then with it. Pass: 3 mm or less for 19 of 20 with the camera.
3. Foot sensor: lift the hand, unplug the sensor, and ask for the needles. Then pull the magnet away and ask again. Pass: they stay in every time.
4. Pick 20 dry butts with each hand that passed step 1, then 10 empty cans with the rake. Pass: 18 and 9 in the tin or box.
5. Run for 30 minutes. Pass: no servo above 60 C, corrected to a 35 C day, and no loose screws.

Then move the needle lock to the Pico board and repeat test 3, and also unplug the main computer: the needles must pull in by themselves. Only then go to the sidewalk.
