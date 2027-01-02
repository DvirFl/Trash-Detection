# Rover design

Owner: design lead. Updated 2027-01-01, round 1 running.
**Main case:** general garbage in parks, curbs and event venues. **First field test:** cigarette butts on sidewalks. **Later:** dog poop, drone scouting.
Tests take place in Israel. Steps, costs and local conditions: [FIELD_TEST.md](FIELD_TEST.md).

## Priorities (Dvir, 1 January, evening)

1. **The collecting arms.** They are the weak spot: prove one real arm before anything else.
2. **A much simpler base** than the JPL rover. There are no JPL parts yet.
3. Arm count, hard scenes and the rest follow.

## Requirements

Numbers are targets set by the lead, not measurements, unless a source is given.

| # | Requirement | Target |
|---|---|---|
| R1 | Collect general garbage, from a butt to a 0.5 L bottle | at least 90% of the items in an area |
| R2 | Same on dry pavement, curb, short grass, and partly under shrubs | 90%, shrubs 65% for now |
| R3 | Work between emptying stops | at least 10 min at 5 items/m2 |
| R4 | First field test: butts on a dry, flat sidewalk, including cracks of 10 mm or wider | 90% on open ground; cracks reported separately |
| R5 | Safe around people | an operator with a wireless stop that works without the radio network; grippers closed or covered while driving |
| R6 | Works alone with no link; other machines' messages are hints | never grasp from a message |
| R10 | Tell trash from rocks, plants and other natural objects | at most 5 of 100 grabs are not trash; no pulling on living plants |
| R8 | Servo load in normal work | at most 80% of continuous rating, lifting a full 0.5 L bottle |
| R9 | Working time per battery | at least 2 h |
| R11 | Works in 35 C air, strong sun and dust, on dry ground | no part above its limit in a 30 min run |
| R7 | Dog poop can be added without a redesign | own gripper and sealed container, never shared; wheels avoid it |

## Measures that compare designs

1. **Net rate (decides):** items binned per minute, including driving, looking, gripper changes and emptying. Counts only if R1 is met.
2. **Share collected.**
3. **Wrong grabs:** non-trash items per 100 grabs, always reported together with the share of trash missed. Each wrong grab also costs its time in the net rate.
4. **Busy share of each arm:** shows whether a weak result comes from the arm or from rover positioning.
5. **Cost and mass added** per unit of net rate.
6. **Contacts** between arms, rover and surroundings.

Reference cases, flat ground: general garbage (half small, half large) at 1, 5 and 15 items/m2, and butts only at 5. **5 items/m2 general garbage decides.** These densities are guesses at "busy park" to "after a festival"; a photo count at a real site would replace them.

## Current design

| Part | Now | State |
|---|---|---|
| Base | hand cart first, 700 x 722 mm, deck at 356 mm, about $220. Later two hoverboard motors with added encoders in front and one rear caster | on paper; not bought before the arm works |
| Arms | our own printed arm, all ST3215 servos, colour camera at the tip, one first, then two. Covers a strip of about 0.3 m | drawn in CAD, nothing printed; about $450 and 25 hours (estimates). Full bottles need stronger servos |
| Grippers | two angled needles for dry butts (Dvir), a hand for cans, tweezer for damp butts | swapped by hand on the first arm; whether needles hold is untested |
| Container | bag-lined rear bin, 30 L inside, up to 6 kg (arms v1.3 draft); tins of 0.9 and 1.2 L | clears the wheels at full steering and suspension travel |
| Battery | two 256 Wh packs under the body for four arms (need: 410 Wh), one for two arms | 20 A continuous each, parallel use allowed (seller) |
| Cameras | one body camera on the mast, one per arm | decided (D12); cheaper arm cameras are being checked |
| Detector | 11 types, CPU-trained | on real photos among plants, soil and stones it misses 70% of trash, and 30 of 100 detections are not on labelled trash: **the weakest part of the system** |
| Communication | rovers claim ground blocks (10 m, or 5 m from about 8 rovers) over LoRa; marker at the drop point as shared reference; each works alone without a link | simulated, no radio hardware tested |

## Decisions

| # | Decision | Why |
|---|---|---|
| D1 | The result "four arms add little" is withdrawn | strips up to 0.8 m wide, straight driving, and rear areas 7 times smaller than true reach |
| D2 | Four arms would need a net rate at least **1.4 times** that of two arms | a second arm pair costs about 40% of a two-arm rover (estimate below) |
| D14 | Plan for two arms and stop the two-arm and four-arm physics runs | the timing model gives a net gain of 1.24 with one camera, below D2, and arms blocking each other could only lower it. The body it was run on may change. Provisional: look again if sight improves or a drone supplies the map |
| D15 | The arm is proven on a table, then on a cart pushed by hand, before a base is bought | separates arm problems from driving problems |
| D16 | Own flat frame with hoverboard motors instead of the JPL rover | about $490 to $670 for motors, battery, converter and wireless stop, on top of the cart; servo hub motors would be $1,240 and JPL about $1,890 for the base alone. Estimates. No curbs, no wet or steep grass |
| D17 | Build our own printed arm (Dvir), not a sliding rail or a ready-made arm | the rail was the lead's recommendation because of aim. The printed arm's tip is calculated to be 3 to 5 mm off after tuning, so a camera at the tip corrects the aim on the way down |
| D18 | (main tool: open again, see D21) Needles are the main tool for butts, with a foot that sets the depth and a V that centres the butt (Dvir) | they don't need room beside the butt. The first test is free: sewing needles in real dry butts |
| D19 | The needle lock (needles out only when the foot sensor reads pressed) may run in software for the table test with the cap. Before any test in public, it moves to a separate microcontroller that passes on the needle servo's commands, so a crash of the main computer can't push the needles out | the tips are a hazard to people and dogs; cutting the servo's power would also stop the needles pulling back |
| D20 | The rake with ST3215 servos lifts up to 70 g: empty cans, cups, bags, empty 0.5 L bottles | calculated, not measured. 300 g with an STS3250 in the shoulder (+$125), 450 g with two and stronger springs (+$250). A full 0.5 L bottle is still too heavy |
| D21 | Draw a tweezer hand beside the needle hand, test both by hand and on the table, then Dvir chooses | simulation with the camera in the loop favours the tweezer, 96 against 87 of 100, and it stands play in the shoulder better. The needles' hold in a real butt is assumed, so a real test decides |
| D22 | The first arm has the tip camera and the foot sensor, no cords and one elbow servo: about $450. The two shoulder servos push against each other. The second elbow servo ($26) is needed only with the rake, which would overload one (119% with an empty can) | 100 butts, first try: tweezer 96 against 97 for the full arm, needles 92 against 90. Without the camera the arm can't tell whether it holds a butt |
| D23 | Tip camera: lens as drawn, aimed 45 mm below the tips, tilt adjustable by 5 degrees either way, one look from 40 to 60 mm. Hand matt dark grey where the camera sees it | vision found 40 mm best and the simulation 50; moving the lens further out gave no gain |
| D24 | The tip camera must confirm that a thing is a butt before the hand closes. The body camera may then report more, less certain finds | 102 of 120 look-alikes that the body camera reported ended up in the tin. At a low threshold it finds 81% of butts instead of 59% |
| D3 | Reach comes from the arm model through `reach(arm, kind, xy)`, never from `design.AREAS` | the small hand-set areas caused D1 |
| D4 | Both crews use the same v1.1 model; the two-arm crew just has no rear arms. Each uses its own best lanes, stops and grippers, tuned on other layouts than the ones scored | otherwise arm count and arm design are mixed up |
| D5 | The container becomes at least 30 L | see below |
| D7 | Rear bin of 30 L inside with one sloping wall. The earlier 33 L shape hit the rear wheels | tips at 30 degrees or more with 6 kg; release point 60 mm higher, still in reach |
| D6 | With GPS error larger than item spacing, rovers claim ground areas, not single items | at 5 items/m2 items are about 0.45 m apart |
| D8 | Shared position between rovers comes from a printed marker at the drop point, not RTK GPS | simulated 123 min against 119 with RTK and 154 with plain GPS, if odometry drifts about 0.5 m or less between visits |
| D9 | Plan one drop point per 4 rovers on dense litter | simulated: with 6 rovers, a second drop point raises the group's rate from 19.8 to 29.9 items per min |
| D10 | No curbs with garbage aboard; empty, up to 10 cm at 30 to 45 degrees, after a real test. Until then curbs are obstacles and the rover uses ramps | in a 3D suspension model the loaded rover (29 kg) fails a 10 cm curb straight on with any gearbox, and when wet. Grip and weight on the rear wheels are the limit, not torque. Not checked against a real climb |
| D11 | Arms v1.3 is the candidate for round 2 | container, battery and springs included; worst servo load 79% of the assumed rating |
| D12 | One body camera, not three (Dvir) | two more cost about $430 each. Rear arms work from remembered positions and take a close look with their own camera |
| D13 | Thin flat items: a toothed spring-steel lip on the flat gripper (arms v1.4) | lips alone lifted rigid 0.5 to 2 mm cards in 48 of 48 simulated runs; wrappers need a hand test |

**D2 estimate:** rover $1,600 ([JPL](https://github.com/nasa-jpl/open-source-rover)), mast camera $429, computer $399, arm pair about $1,600 to $1,700 (EUR 670 ex VAT for 10 large servos, plus $900 for 8 small servos, two wrist cameras and a guessed $100 for frame and grippers; 1.05 to 1.2 $/EUR assumed). That is 39 to 41%, so the 1.4 threshold stays.

**D5 check** ([capacity.py](checks/capacity.py)): half-large garbage, uncrushed, 55% packing and 3 min per emptying are assumptions. Gross rate 8 per min for two arms.

| Container | Items until full | Two arms, net per min | Left of a 1.4 times gain |
|---|---|---|---|
| 8.6 L (now) | 27 | 4.3 | 1.18 |
| 30 L | 95 | 6.4 | 1.30 |
| 60 L | 190 | 7.1 | 1.34 |

So a faster crew is largely wasted until the container grows. Volume is the limit, not weight.

## What a base must do

| | Need |
|---|---|
| Payload | 20 kg: two arms 5, container 1.6 with 6 of garbage, battery 3, electronics and frame 3, rounded up |
| Ground | sidewalk, and paved slopes up to 10 degrees once it has a brake; short dry grass up to 5 degrees. No curbs |
| Speed | 0.1 to 0.25 m/s while working, stops within 5 cm with the position then known within 1 cm; 0.5 m/s for transfers |
| Stillness | doesn't rock while an arm reaches 0.6 m out with 0.5 kg |
| Room | open ground in front, about 1.2 m wide, for the arms and the camera at 0.77 m height; a 30 L bin within arm reach |
| Turning | on the spot, or a radius of 0.5 m or less |
| Control | speed commands from Python or ROS 2, wheel position feedback, a stop that cuts motor power |
| Power | 2 h of work; the arms need about 52 W for two |
| Cost and effort | goal: $800 or less and a weekend of assembly. Must be possible to ship to Israel |

## Interfaces

| Interface | Owner | Rule |
|---|---|---|
| Arm model (`rover_arms`, `reach`, `GRIPPERS`, `BINS`, `drop`) | Arms | new layouts go in a new folder and are frozen once announced |
| `GraspBatch`, `GraspResult`, camera data | Vision | size and height are the truth, `label` is a hint. Being added: `p_trash` per target and the outcome `not_trash` after a close look |
| `plan_stop(pose, items, reach, cycle, busy) -> Stop(pose, jobs)` | Vision | proposes arm and order; the arm controller may reassign within a stop |
| Simulation scenes, results, reference cases | Simulation | every row stores the arm model hash, planner version and seed |
| Rover and drone messages | Communication | carry position error; no message can start a grasp or a drive without the rover's own checks |

## Repository layout

`arms/`, `base/`, `sim/`, `vision/`, `comms/` and `design/` sit side by side, and each holds only its current version; git keeps the older ones.

- Code finds a neighbour through `$ROVER_ARMS_DIR` or `$ROVER_VISION_DIR`, otherwise next to its own folder (`../arms`). Nothing refers to `/mnt/project-files`.
- No generated frames, datasets, radio keys, or files over 10 MB. `python design/checks/layout.py` checks this.

Dependencies: `arms` and `design` need nothing, `vision` needs `arms` for its arm comparison, `sim` needs `arms` and the planner in `vision`, and the `comms` tests need `vision`.

## Rounds

**Round 1, closed early: two or four arms, and how large a container?** Two arms (D14, provisional) and 30 L on the JPL body (D7). No scored physics runs were made.

Vision's timing model (real sight distance, 2% memory drift, gripper changes included; no arms blocking each other, no missed grasps), general garbage at 5 items/m2, 8 layouts. Net counts 3 min per emptying of 30 L:

| Case | Two arms, per min | Four arms | Ratio | Net ratio |
|---|---|---|---|---|
| Looks as it goes | 6.8 | 8.5 | 1.25 | 1.20 |
| Drives all lanes once first | 7.4 | 9.7 | 1.31 | 1.24 |
| Sight 1.8 times longer | 7.9 | 11.3 | 1.43 | 1.32 |
| Free map, as from a drone | 8.4 | 12.8 | 1.52 | 1.37 |

**Sight limits four arms, not reach:** they wait for work most of the time. So with one camera, four arms look below the 1.4 limit. Cheaper arm cameras (about $50 instead of $325) would lower that limit to about 1.31. No physics run has confirmed this.

**Round 2, running: will a real arm do what the simulated one does?**

- Simulate one arm with what is missing so far: play in the gears, bending links, late and wrong joint angles, calibration error, and a planner that doesn't know the exact ground.
- Why it matters: 0.5 degrees of play in the turret alone moves the tip 5 mm at 0.6 m reach. The aim needed on flat ground is about 4 mm.
- Goal: 95% of tips within 3 mm across the butt. All aim errors are 95% figures. The 4 mm above is a standard deviation, so it allows more.
- Simulated with an ideal arm on a brick, 20 butts each, tool off centre across the butt by 4 / 6 / 8 mm: tweezer 100 / 100 / 95%, needles with V guide 85 / 50 / 5%, needles alone 30 / 0 / 0%. At 2 mm all reach 100%. So the V guide doesn't allow the 6 mm hoped for. Dry butts only.
- **First comparison**, older pick code, field arm with its errors, same 185 butts, first try / within three: tweezer 176 / 182, needles with V 160 / 181. With the play in the gears open: 166 / 182 and 105 / 140. Two earlier tables were wrong because of faults in the simulated controller, which now has a regression test. In 10-30 mm cracks both mostly fail, because the arm assumes flat ground.
- **Camera in the loop (the figure that counts)**, drawn hands, final camera holder, newest aim, 100 butts nobody had used, half on paving stones and half on concrete, and the printed arm's real tin, first try / within three: tweezer 96 / 96, needles 87 / 90, 10 to 12 s each. Rendered pictures. Half of the needles' first misses were bent butts.
- On real photos with the drawn hands rendered in, the aim is right on 87% of 59 butts that nothing was tuned on (82% before the last fixes). Left: blades and reeds across the butt, and two butts side by side. Expect less than the simulated figures on a real street.
- **Newest aim plus ground height remembered from the last touch** (not merged yet), 100 unused butts per hand, first try / within three: tweezer 99 / 100, needles 93 / 97. A real rover gains less at the first butt of each stop. The height is forgotten whenever it drives.
- **Cracks**, tweezer, camera assumed perfect, depth measured by the tip camera from two places, within three tries: wider than 20 mm 74 of 75, 15 to 20 mm 26 of 34, narrower 7 of 41, because the blades don't fit beside the butt. 21 to 30 s per pick. Limit: cracks under 15 mm need another tool. Not tested: needles, dirt in the crack.
- **First field test, simulated** (goal 45 of 50 butts), one arm on the stopped cart, tweezer, slow mode, 50 butts and 100 look-alikes, three layouts:
  - body camera sees every butt: 50, 50 and 49 in the tin, about 14 minutes
  - detector as measured on simulated street pictures: 34, 32 and 30, with 20 wrong things in the tin over the three
  - detector as measured on real photos: 22, 27 and 29, with 84 wrong things
- **Repeated with the tip camera's butt check**, three unused layouts, in the tin of 50, then wrong things over the three:
  - real-photo rates, one picture (main case): 29, 30 and 27, and 23 wrong things instead of 98. Without the check 30, 31 and 29
  - averaging 7 pictures while rolling up, rendered pictures: 35, 37 and 38, with 11 wrong things
  - body camera sees every butt: 45, 47 and 47, because the check turns away 6% of butts
- The check alone, on unseen real photos: turns away 1.6% of butts, lets through 4.8% of ordinary ground, but 34% of the things that already fooled the body camera (only 13 photos). The goal there was 10%, so it is missed. One look decides, because a second one took 7 s and hardly helped. The field test figures above used a slightly stricter limit and the second look.
- **So the body camera's detector is the weakest link, not the arm.** The goal of 45 needs the GPU training and local clips.
- **If the camera sees the butt perfectly**, same 100 butts on paving stones, first try / within three / seconds per pick, without driving and picture processing:
  - full arm: tweezer 97 / 99 / 9.9, needles 90 / 96 / 10.7
  - cheaper arm (chosen): tweezer 96 / 100 / 10.1, needles 92 / 98 / 10.4
  - cheaper arm with play in the shoulder too: tweezer 98 / 100 / 9.9, needles 77 / 86 / 12.7
- First runs on real hardware use a slow mode, at most 0.25 m/s at the hand. It adds about 2 s per butt.
- **Rake on general trash**, second elbow servo, camera assumed perfect, 30 of each per ground, first try: can, cup, bag and empty bottle 120 of 120 on concrete and 118 of 120 on paving stones, 16 s each. Short load peaks on paving reach 238% of the all-day rating (stall is about 300%), when wires catch on a raised stone. Items weighed 5 to 58 g, and bags are rigid in the simulation, so bags are the least certain.
- Servo lag is assumed to be 0.1 s. If it is 0.05 s and the software isn't told, the needles drop to 42 of 80 and the tweezer to 72 of 80. So it is measured on the first servo and then set. Nothing has run on a real servo.
- Tip error (95%) 5.8 mm. Most of it is the servos' dead band plus sag: with a dead band of 0.2 degrees it drops to 3.5 mm. Correcting sag with the joint sensors is essential. The first servo has to confirm the dead band.
- One look at 25 mm, then down by feel, is the default. Correcting all the way down did worse, but both were run with faults that are now fixed, so it isn't proven.
- Any aim correction stops once the foot feels the ground, and only one controller corrects at a time.
- Calculated tip error, 95%: 12.2 mm with no fixes, 2.6 to 3.4 mm with cords, paired servos pushed against each other, a controller that waits until the joint has moved, and the tip camera. Real servos have to confirm it.
- Ground: flat pavement, and a brick sidewalk with sandy joints.

**Round 3, scenes partly built: hard scenes** (Dvir, 1 January).

| Scene | Trash | Not trash |
|---|---|---|
| H1 pavement with debris | butts, torn wrappers, caps, glass | pebbles, twigs, dry leaves, acorns, bark, seed shells, olive stones, pine needles |
| H1b paving stones with narrow sandy joints | butts, caps, glass | sand, seed shells, weeds in the joints |
| H2 short grass | the same, partly sunk in; crushed cans, cartons | flowers, mushrooms, clover, clods, stones |
| H3 shrub edge, mulch | bags, bottles, cups, partly buried | roots, stems, wood chips, rocks, living leaves |
| H4 after an event | dense mix, crushed, wet, overlapping, dark bags | all of the above |

- Each scene runs at three levels of clutter, with a perfect detector, then the real one. The gap shows whether the arms or the vision fail.
- Simulated images test behaviour and geometry. **They can't prove recognition**: that is scored on real photos, including photos with natural objects and no trash.
- Some object types and textures are kept out of training and used only for scoring.
- Also in round 3: thin flat items.

## Open questions

- Real litter density, mix and container emptying time at a target site.
- Rover payload: JPL gives none. The arms, batteries and a 30 L container must be weighed.
- **Servo load:** the rating is assumed. The bench test in the arms folder (parts about $165) decides before servos are ordered.
- **Real curb climb:** D10 rests on an unchecked model.
- **Arms on one side** can clash above the main bin, so they take turns there.
- **Odometry drift** between visits to the drop point: D8 depends on it and nobody has measured it. To be logged in the first drive tests.
- **Lane width:** the planner prefers 1.6 m, but assumes perfect sight. What the detector can see at the lane edge is being measured.
- GPU training of the detector, which needs Dvir's Colab run.
- Crushed cans, soft bags and wet litter: the simulation treats every item as rigid.
