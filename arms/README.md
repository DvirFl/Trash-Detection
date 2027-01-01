# Rover arms (v1.3)

**Start with [ARM_CHOICE.md](ARM_CHOICE.md):** for butts on pavement, a rail with a suction nozzle is now recommended over this arm.

**No JPL rover needed:** the arm bolts to any flat plate with four M4 screws (72 mm square) and a 57 x 37 mm slot. `cad/`, [BUILD.md](BUILD.md), [PARTS.md](PARTS.md) and [BENCH_TEST.md](BENCH_TEST.md) do not depend on a rover.

**For the JPL rover only:** the arm positions, rack, bins, camera mast and work areas in `rover_arms/design.py`, the models in `models/`, `scripts/curb_climb.py`, and the sections Bins, Power, Curbs and Other limits below.

Four equal arms with swappable grippers for the JPL Open Source Rover (OSR), for general garbage. Every dimension is in `rover_arms/design.py` and `rover_arms/grippers.py`; the models are generated from them.

![Front left and front right views](preview.png)

## Arms

| | Each of `fl`, `fr`, `rl`, `rr` |
|---|---|
| Links (upper, fore) | 320, 300 mm |
| Modelled mass | 0.94 kg, plus 0.13 kg (tweezer) or 0.20 kg (tines) |
| Ground reach from its turret, tool straight down | 0.14 to 0.57 m (tweezer), 0.59 m (tines) |
| Ground reach, tool tilted 30 deg from vertical | 0.64 m (tweezer), 0.70 m (tines) |

Default work areas are `design.AREAS`: front arms take the inner lanes (\|y\| 0.06 to 0.40 m), rear arms the outer lanes beside the rover (\|y\| 0.40 to 0.60 m, x -0.30 to 0). Together they cover a strip 1.2 m wide. The true reach is larger, so plan with `ik` and `analysis`, not with these boxes.

**Two or four arms is open.** The simulation thread is comparing them with the rover positioned to share the work. The v1.0 result, that the rear pair adds little, came from short rear arms, narrow strips and no such positioning.

**Worst holding load from pick to release**, in the default areas, as a share of rated torque:

| Load in the tines | Shoulder | Elbow | Wrist |
|---|---|---|---|
| 0.3 kg | 52% | 56% | 41% |
| 0.5 kg | 79% | 78% | 57% |

The post of the shoulder spring leans back 13 deg, which cut the shoulder by about a quarter.

Ratings: 16 kg.cm for the STS3250 from [one seller's sheet](https://aifitlab.com/products/feetech-sts3250-servo-motor), 10 kg.cm for the ST3215 from Waveshare. A [data sheet for the 7.4 V STS3215](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf) suggests only a quarter of stall. Then a full 0.5 L bottle takes the shoulder and elbow to about 100%, so do [the bench test](BENCH_TEST.md) before ordering.

## Grippers

| Kind | For | Checked in simulation |
|---|---|---|
| `tweezer` | butts, caps, foil, sticks, items up to 34 mm wide | butt from flat ground |
| `tines` | cans, bottles, cups, bulky items | can, full 0.5 L bottle |
| `flat` | trays, cardboard, paper | 10 mm thick tray. **A 2 mm card fails** |
| `needle` | dry butts in cracks | geometry only, not piercing |

`grippers.choose(label, width, height)` picks the kind from size, since the detector's labels are not reliable yet: up to 34 mm wide goes to `tweezer`, otherwise up to 12 mm high to `flat`, and the rest to `tines`. It never picks `needle` yet.

**Coupling:** push in, then twist 45 deg with the arm's own roll joint, so the swap needs no extra motor. Spring pins carry 12 V and the servo bus. Each gripper has its own servo, whose bus ID tells the rover what is fitted. A swap takes about 13 s, of which 1.8 s is an assumed latch time, so collect one type of garbage before swapping.

**Rack:** three slots per side: spare tines for the front arm, a spare tweezer for the rear arm, and one empty slot. The rear arms use the two outer slots only, because the mast is in the way of the inner one. While one arm swaps, the other arm on that side waits in its `ASIDE` pose.

## Needles against tweezers for dry butts

Two 0.8 mm needles cross inside the filter, 35 deg from the tool axis and 5.5 mm deep.

| One try, 20 mm deep crack, after a close look | 8 mm | 10 mm | 12 mm | 15 mm | 20 mm |
|---|---|---|---|---|---|
| Needles, bent butt: both tips land in the filter | 91% | 98% | 99% | 99% | 99% |
| Tweezers, bent butt: picked up | 0% | 12% | 18% | 15% | 30% |
| Needles, round butt: both tips land in the filter | 92% | 98% | 99% | 99% | 100% |
| Tweezers, round butt: picked up | 68% | 92% | 98% | | |

The two measures differ. The needle numbers are an upper limit: they assume that the needles pierce and hold, and that the camera finds the filter. With only the mast camera's aim, needles drop to 39% (bent, 8 mm crack).

| Question | Answer |
|---|---|
| Release | The needles retract through the foot, which pushes the butt off |
| Concrete | The foot rests on the butt and sets the depth; the needles and the gripper are sprung |
| Where it holds | The filter only. Ash and loose tobacco should crumble |
| Safety | A spring keeps the needles inside the foot, also without power. They should extend only when the foot is pressed |
| Precedent | [Schmalz needle grippers](https://www.schmalz.com/en/vacuum-technology-for-automation/vacuum-components/special-grippers/needle-grippers/needle-grippers-sng-v) use 0.8 to 1.5 mm needles at 30 deg for filter material, fleece and foam |

**Bench test, with real dry butts (round, crushed, bent):**
1. Push-in force per needle, and pull-out force against diameter, angle and depth.
2. Hold rate in the filter, tobacco and burnt end.
3. Release rate and tar build-up over a few hundred cycles.
4. Tip wear after hitting concrete.
5. The same for slightly damp butts.

## Bins

| Bin | Where | Used by |
|---|---|---|
| `front_tin`, 0.9 L | between the front wheels | front arms, small items |
| `butt_tin`, 1.2 L | behind the body | rear arms, small items |
| `main_bin`, 30 L inside | behind the body, 560 mm wide, front wall sloping 32 deg over the rear wheels | everything else |

All three clear JPL's wheel, bracket and rocker meshes by 10 mm over +-66 deg of steering and +-28.6 deg of suspension travel, in theory; the v1.1 and v1.2 bins and tins did not. The main bin has no pockets, so a bag slides out at the top.

- The release point is 60 mm higher than in v1.2. That adds nothing to the worst shoulder load.
- **Load limit 6 kg of garbage.** Then the rover tips at 30 deg with arms working, and at 32 deg with arms folded. At 8 kg it is 26 and 28 deg.
- The bin floor is 174 mm above the ground.

**Dog poop, reserved only:** `design.WASTE_BIN` keeps room for a sealed 3.2 L bin behind the main bin. That space adds 105 mm behind the rover and its effect on tipping is not checked. `WASTE_GRIPPER` sets the limits for a scoop or bagging gripper. It uses the same coupling, docks on its own bin instead of the clean rack, and is for the rear arms only.

## Other limits

- **Deck:** four turrets, the mast and the rack fill the 356 x 254 mm deck, so a fifth arm needs a longer body or a trailer.
- **Collisions:** the only frequent clash is a front arm with tines turning to the main bin while the rear arm on that side also turns (27% of random poses). Let one of them pass at a time.
- **Payload:** the OSR gives no rated payload. The model weighs 19.3 kg without battery upgrade or garbage, and 29 kg with both. Its rover mass is an estimate.

## Power

| | Two arms | Four arms |
|---|---|---|
| Holding still | 0.5 A | 1.1 A |
| Moving, each arm busy 70% of the time | 4.4 A | 8.7 A |
| Arms, at 12 V | 52 W | 104 W |
| With 25 W for computer, cameras and driving (assumed) | 77 W | 129 W |
| Battery for 2 h, 80% depth, 90% conversion | 215 Wh | 360 Wh |

- **Battery:** 12.8 V 20 Ah LiFePO4 packs, 256 Wh, [20 A continuous, 182 x 77 x 168 mm, up to four in parallel, may lie on their side](https://canbat.com/product/12v-20ah-lithium-battery/). One serves two arms, two serve four (512 Wh, 80% used at 410 Wh). The data sheet says 2.5 kg each, the product page 3.2 kg; the tipping figures use 2.5. They lie flat under the body, which leaves 138 mm to the ground. Two packs fill x -0.182 to 0.182; the steered front wheels leave no room further forward. A single pack goes at x 0 to 0.182.
- Current comes from torque, plus 0.15 A for each of six moving servos per arm, taken from the 7.4 V data sheet. The stall current of the large servo is assumed. Measure it on one arm first.
- The table predates the leaning shoulder spring. That spring adds about 1.5 A with four arms present, so expect roughly 410 Wh for four arms. In the trials, with one arm moving, all arms together drew 4.3 to 5.8 A on average, with peaks of 18 A.

## Curbs

`scripts/curb_climb.py` drives the OSR suspension at a curb in MuJoCo, without obstacle clearance, and a separate hand-written force balance agrees with it. I found no published step height for this rover, so neither is checked against a real climb.

| Wheel gearbox, goBILDA 5203 | Stall torque | Top speed, no load | Mass | 10 cm step with 5 kg of garbage |
|---|---|---|---|---|
| 26.9:1 (JPL's choice) | 38 kg.cm | 1.9 m/s | 437 g | never |
| 71.2:1 | 94 kg.cm | 0.72 m/s | 486 g | dry, at 30 or 45 deg |
| **99.5:1 (recommended)** | 133 kg.cm | 0.52 m/s | 486 g | dry, at 30 or 45 deg |

- Prices: [99.5:1](https://www.servocity.com/5203-series-yellow-jacket-planetary-gear-motor-99-5-1-ratio-24mm-length-8mm-rex-shaft-60-rpm-3-3-5v-encoder), $55 each, the same as the other ratios. It has the same shaft. It is longer, by an unpublished amount, so measure the room in the wheel bracket. No gearbox torque limit is published.
- **What limits the climb at 29 kg is weight on the rear wheels, not torque.** Straight on, both rear wheels must climb at once and the lighter front wheels can't push hard enough. At 30 to 45 deg they climb one at a time.
- On a wet curb (grip 0.6) it fails with a load, and works at 30 or 45 deg with an empty bin.
- A 15 cm curb is safe only with an empty bin, at 30 or 45 deg. With 5 kg the rover climbed it only at 45 deg, and tipped over at 30 deg and straight on. At 6 kg it tipped over once in three runs at 45 deg, even at 10 cm.
- Rule for now: no curbs with garbage aboard. Empty, up to 10 cm, at 30 to 45 deg, after a real test.

## Moving the arms

- Turn only in `TRANSIT`, and no further than 35 deg inwards, or the forearm hits the mast head.
- After using the bins, turn back to the `CARRY` pose before waiting. The folded pose leaves room for front arms to carry bottles past the rear ones.

## Checks

- Each pickup case ran once, with perfect aim. Butt, can and full 0.5 L bottle, each by a front and a rear arm, and a 10 mm tray reached the bin in 6.8 to 7.4 s. Swaps took 11.8 to 13.1 s.
- No hits over 30 points per area for front and rear arms with the tweezer, tines and flat gripper.
- Tipping, with 5.0 kg of batteries under the body and 5 kg of garbage: 34 deg with arms folded, 32 deg with arms in their work areas and 0.5 kg in each hand.
- Braking on a 10 deg slope, same load: the worst case tips at 4.8 m/s2. Stopping from 0.25 m/s within 0.1 s is 2.5 m/s2.

## Changes since v1.1

| | v1.1 | v1.3 |
|---|---|---|
| `main_bin` | 8.6 L | 30 L inside, 6 kg limit, sloping front wall (`MAIN_STEP`); the `BINS` box is only its bounding box |
| Release point, main bin | x -0.345, z 0.175 | x -0.345, z 0.245 |
| `front_tin`, `butt_tin` | 2.8 L, 2.2 L, in the way of the steered wheels | 0.9 L, 1.2 L, clear of them; front arms release 64 mm apart |
| Springs | shoulder | shoulder, leaning back 13 deg, and elbow |
| Worst load, 0.5 kg | 100% (elbow) | 79% (shoulder) |
| Parked arms | low | folded, new `CARRY`, `TRANSIT` and `ASIDE` poses; `ASIDE` is a full pose |
| Battery | not placed | one or two 256 Wh packs under the body |
| Wheel gearbox | 26.9:1 | 99.5:1 recommended |


## Not proven yet

- Thin flat items. A suction cup is the next thing to try, since rigid jaws slide over them.
- `flat` and `needle` in random scenes. The simulation thread ran only tweezers and tines: 92 to 100% picked in up to 3 tries on pavement, curbs and cracks, and 65% under a shrub.
- Four arms moving together in physics, latch wear, dirt on the contacts, and servo backlash.
- Link masses, STS3215 mass, and STS3250 rated torque and stall current are estimates.
- Printable parts exist for one arm with a tweezer ([BUILD.md](BUILD.md), [PARTS.md](PARTS.md)). They have never been printed. The gripper coupling, tines, rack and bins have no drawings yet.

## Main parts

| Part | Per pair of arms | Price each |
|---|---|---|
| Feetech STS3250, 12 V, 50 kg.cm | 10 | [EUR 67.18 ex VAT](https://www.welectron.com/Feetech-STS3250-Serial-Bus-Servo-12-V-50-kgcm) |
| Waveshare ST3215, 12 V, 30 kg.cm, for two arms and four grippers | 8 | [$16.99 to 21.99](https://www.waveshare.com/st3215-servo.htm) |
| RealSense D405 wrist camera | 2 | $325, from the design lead |
| Tube, springs, blades, couplings | | about $100 per pair, a guess |

A pair weighs about 2.5 kg with a tweezer and tines for each arm, and costs about EUR 670 + $900. That is the same for the front and the rear pair.

The needle gripper adds one ST3215.
