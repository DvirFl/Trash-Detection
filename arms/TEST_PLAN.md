# Test and purchase plan

Stop at the first step that fails. Buy for a step only after the one before it has passed.

| Step | Cost | Pass |
|---|---|---|
| 1. Needles by hand | free | 18 of 20 dry butts held |
| 2. One servo and a stick | $27 plus a 12 V supply | play closed to 0.2 degrees, 60 C or less |
| 3. One printed joint in the sun | about $10 of plastic | bends 0.5 mm or less |
| 4. Full arm, indoors | the rest of [PARTS.md](PARTS.md) | 3 mm in 19 of 20 tries |

## 1. Needles by hand (30 minutes)

**You need:** two sewing needles about 0.8 mm thick, two corks, pliers, gloves, 60 dry butts (20 round, 20 stepped on, 20 bent), a kitchen scale.

1. Put each needle in its own cork as a handle, with about 20 mm of the point free.
2. Lay a butt on concrete. Push the needles into the top of the **filter**, 8 mm apart along the butt, each leaning about 35 degrees from vertical so that the points meet about 6 mm deep. Hold both corks together, lift, shake three times, and hold for 5 seconds.
3. Pull the needles straight back out while a fork holds the butt down. Note if it comes off cleanly.
4. For five butts of each kind, lay the butt on the scale and read the push that one needle needs.
5. Repeat ten butts in the tobacco end, and ten after an hour in a damp cloth.

| | Held, of 20 | Came off cleanly | Push, grams |
|---|---|---|---|
| Round | | | |
| Stepped on | | | |
| Bent | | | |

| Result | Decision |
|---|---|
| 18 of 20 for each kind, and at most 2 stuck on the needles | Build the needle hand |
| Only bent or flat ones fail | Repeat at 25 and 45 degrees |
| Round ones fail | Build the tweezer instead. It fits the same slide |
| One needle needs more than 150 g | Tell me: the slide spring presses the hand down with only about 120 to 330 g |

Damp butts need no pass. They tell us when the rover should switch to the tweezer.

## 2. One servo (half a day)

**Buy:** one ST3215, its bus adapter and a 12 V, 10 A supply. All are used in the arm later.

1. Clamp the servo to a table and screw a 300 mm stick to its horn. At the end, 1 mm is 0.19 degrees.
2. **Play:** push the end up and down lightly. Expect about 4.6 mm.
3. **Play closed:** hang 35 g from the end, which is 0.1 N*m. Push again. Pass: 1 mm or less.
4. **Small steps:** command 0.1 degree steps until the stick moves. Then lower the servo's dead band setting and repeat. Write down both.
5. **Heat:** hang 250 g at 200 mm, half the servo's rating, for 30 minutes. Keep hands and feet clear. Pass: 25 C or less above the room, so 60 C or less on a 35 C day. Stop at 65 C.

If step 3 or 4 fails, repeat with one STS3250 before buying the rest.

## 3. One printed joint (one sunny day)

Print a `cheek` in light ASA. Clamp one end flat, hang 1 kg from the other, and leave it in full sun from 11:00 to 15:00. Measure the height of the end before, and after it has cooled. Pass: 0.5 mm or less. Also check that a servo fits a printed `servo_plate`.

## 4. Full arm, indoors

1. Run each pair of servos without load first.
2. Lay paper on the floor, with 20 crosses over the work area. Move the tip to each and mark where it lands. First without the camera, then with it. Pass: 3 mm or less for 19 of 20 with the camera.
3. Foot sensor: lift the hand, unplug the sensor, and ask for the needles. Then pull the magnet away and ask again. Pass: they stay in every time.
4. Pick 20 dry butts with the needle hand, then 10 empty cans with the rake. Pass: 18 and 9 in the tin or box.
5. Run for 30 minutes. Pass: no servo above 60 C, corrected to a 35 C day, and no loose screws.

Then move the needle lock to the Pico board and repeat test 3, and also unplug the main computer: the needles must pull in by themselves. Only then go to the sidewalk.
