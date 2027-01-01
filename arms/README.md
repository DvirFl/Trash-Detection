# Rover arms (v1.2 draft)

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
| 0.3 kg | 50% | 54% | 41% |
| 0.5 kg | 75% | 75% | 57% |

The post of the shoulder spring leans back 13 deg, which cut the shoulder from 98% to 75%.

Ratings are assumed to be a third of stall. A [data sheet for the 7.4 V STS3215](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf), a poor translation, suggests about a quarter. In that case a full 0.5 L bottle takes the shoulder and elbow to about 100%, so bench-test it: hold 0.5 kg at the worst pose and log servo temperature. That servo cuts out above 70 C.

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
| `front_tin`, 2.8 L | between the front wheels | front arms, small items |
| `butt_tin`, 2.2 L | behind the body | rear arms, small items |
| `main_bin`, 33 L | behind the body: a wide top above the rear wheels and a narrow keel between them | everything else |

The front tin keeps front arms with a tweezer clear of the rear arms. One bag lines both halves of the main bin and lifts out at the top. The release point is the same as in v1.1.

| Container | Volume | Tips at, with 5 kg of garbage | Verdict |
|---|---|---|---|
| Top and keel (modelled, clashes with the rear wheels) | 33 L | 37 deg | keeps the release point; bottom is 13 cm above the ground |
| Plain box above the rear wheels | 30 L | not compared at 5 kg | 11 cm taller, so front arms can't reach over its middle |
| Trailer | 60 L or more | hardly affects the rover | front arms can't reach it; reversing and curbs get harder. Worth it only if 33 L is too small |

**This container does not fit and will change.** A sweep of JPL's rear wheel, bracket and rocker meshes over +-66 deg of steering and +-28.6 deg of rocker travel hits the keel, and the top at full travel. What is left of this outline is about 25 L. A simple shape is being worked out; until then, use the main bin only for arm tests.

**Dog poop, reserved only:** `design.WASTE_BIN` keeps room for a sealed 3.2 L bin behind the main bin, and `WASTE_GRIPPER` sets the limits for a scoop or bagging gripper. It uses the same coupling, docks on its own bin instead of the clean rack, and is for the rear arms only.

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

- The four-arm figure fits a 12.8 V 30 Ah LiFePO4 battery: 384 Wh, [5.1 kg, 196 x 166 x 175 mm](https://canbat.com/product/12v-30ah-lithium-battery/), 30 A continuous. At 175 mm it is too tall for the body, which is about 141 mm high outside.
- Current comes from torque, plus 0.15 A for each of six moving servos per arm, taken from the 7.4 V data sheet. The stall current of the large servo is assumed. Measure it on one arm first.
- The table predates the leaning shoulder spring. That spring adds about 1.5 A with four arms present, so expect roughly 410 Wh for four arms. In the trials, with one arm moving, all arms together drew 4.3 to 5.8 A on average, with peaks of 18 A.

## Moving the arms

- Turn only in `TRANSIT`, and no further than 35 deg inwards, or the forearm hits the mast head.
- After using the bins, turn back to the `CARRY` pose before waiting. The folded pose leaves room for front arms to carry bottles past the rear ones.

## Checks

- Each pickup case ran once, with perfect aim. Butt, can and full 0.5 L bottle, each by a front and a rear arm, and a 10 mm tray reached the bin in 6.8 to 7.4 s. Swaps took 11.8 to 13.1 s.
- No hits over 30 points per area for front and rear arms with the tweezer, tines and flat gripper.
- Tipping, with the 5.1 kg battery and 5 kg of garbage: 37 deg with arms folded, 33 deg with the rear arms far out and 0.5 kg in each hand.
- Braking on a 10 deg slope, same load: the worst case tips at 5.6 m/s2. Stopping from 0.25 m/s within 0.1 s is 2.5 m/s2.

**Changed from v1.1:** 33 L main bin, elbow springs, a leaning shoulder spring, folded parking poses, `ASIDE` is now a full pose. **From v1.0:** the elbow has two servos, because a full bottle above the main bin loaded it to 177% of its rating.

## Not proven yet

- Thin flat items. A suction cup is the next thing to try, since rigid jaws slide over them.
- `flat` and `needle` in random scenes. The simulation thread ran only tweezers and tines: 92 to 100% picked in up to 3 tries on pavement, curbs and cracks, and 65% under a shrub.
- Four arms moving together in physics, latch wear, dirt on the contacts, and servo backlash.
- Link masses, STS3215 mass, and STS3250 rated torque and stall current are estimates.
- No printable or machinable parts exist yet.

## Main parts

| Part | Per pair of arms | Price each |
|---|---|---|
| Feetech STS3250, 12 V, 50 kg.cm | 10 | [EUR 67.18 ex VAT](https://www.welectron.com/Feetech-STS3250-Serial-Bus-Servo-12-V-50-kgcm) |
| Waveshare ST3215, 12 V, 30 kg.cm, for two arms and four grippers | 8 | [$16.99 to 21.99](https://www.waveshare.com/st3215-servo.htm) |
| RealSense D405 wrist camera | 2 | $325, from the design lead |
| Tube, springs, blades, couplings | | about $100 per pair, a guess |

A pair weighs about 2.5 kg with a tweezer and tines for each arm, and costs about EUR 670 + $900. That is the same for the front and the rear pair.

The needle gripper adds one ST3215.
