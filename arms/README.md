# Rover arms (v1.1)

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

**Load limits** (rated torque, flat ground, picking and lifting 15 cm):

| Load | Limit |
|---|---|
| 0.1 and 0.25 kg | full reach at every tool angle checked (15 to 90 deg below horizontal) |
| 0.5 kg, tines | tool at least 60 deg below horizontal, and within 0.68 m of the turret |
| 0.5 kg, tweezer | tool at least 30 deg below horizontal |

The trip to the bin is included in `analysis.check_loads`. At 0.5 kg it reaches 100% of the elbow's rating.

## Grippers

| Kind | For | Checked in simulation |
|---|---|---|
| `tweezer` | butts, caps, foil, sticks, items up to 34 mm wide | butt from flat ground |
| `tines` | cans, bottles, cups, bulky items | can, full 0.5 L bottle |
| `flat` | trays, cardboard, paper | 10 mm thick tray. **A 2 mm card fails** |
| `needle` | dry butts in cracks | geometry only, not piercing |

`grippers.choose(label, width, height)` picks the kind from size, since the detector's labels are not reliable yet: up to 34 mm wide goes to `tweezer`, otherwise up to 12 mm high to `flat`, and the rest to `tines`. It never picks `needle` yet.

**Coupling:** push in, then twist 45 deg with the arm's own roll joint, so the swap needs no extra motor. Spring pins carry 12 V and the servo bus. Each gripper has its own servo, whose bus ID tells the rover what is fitted. A swap takes about 13 s, of which 1.8 s is an assumed latch time, so collect one type of garbage before swapping.

**Rack:** three slots per side: spare tines for the front arm, a spare tweezer for the rear arm, and one empty slot. The rear arms use the two outer slots only, because the mast is in the way of the inner one. While one arm swaps, the other arm on that side waits at its `ASIDE` turret angle.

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
| `main_bin`, 8.6 L | behind the butt tin | everything else |

The front tin keeps front arms with a tweezer clear of the rear arms. `main_bin` is too small for general garbage and will be replaced in v1.2.

**Dog poop, reserved only:** `design.WASTE_BIN` keeps room for a sealed 3.2 L bin at the very back, and `WASTE_GRIPPER` sets the limits for a scoop or bagging gripper. It uses the same coupling, docks on its own bin instead of the clean rack, and is for the rear arms only.

## Other limits

- **Deck:** four turrets, the mast and the rack fill the 356 x 254 mm deck, so a fifth arm needs a longer body or a trailer.
- **Known clash, fixed in the next version:** the front tin and the butt tin reach into the space that JPL's wheels and brackets sweep when they steer and the suspension moves. The wheels themselves stay below the tins on flat ground.
- **Collisions:** the only frequent clash is a front arm with tines turning to the main bin while the rear arm on that side also turns (23% of random poses). Let one of them pass at a time.
- **Power:** with one arm moving, all arms together draw 6 to 9 A on average and up to 23 A at 12 V, from torque, without idle draw. Give the arms their own 12 V supply, sized by measurement.
- **Payload:** the OSR gives no rated payload. The model weighs 18.5 kg, and its rover mass is an estimate.

## Moving the arms

- Turn only in `TRANSIT`, and no further than 35 deg inwards, or the forearm hits the mast head.
- After using the bins, turn back to the `CARRY` pose before waiting. Rear arms park low so that front arms can carry bottles over them.

## Checks

- Each pickup case ran once, with perfect aim. Butt, can and full 0.5 L bottle, each by a front and a rear arm, and a 10 mm tray reached the bin in 7.4 to 7.9 s. Swaps took 12.4 to 13.7 s.
- No hits over 30 points per area for front and rear arms with the tweezer, tines and flat gripper.
- Tipping: 39 deg slope in the worst of the far poses checked, with 0.5 kg in each raised hand, standing still.

**Changed from v1.0:** the elbow has two servos. In v1.0 a full 0.5 L bottle loaded it to 177% of its rating above the main bin, which I had missed because I checked only the pick pose. The modelled mass is 1.4 kg higher, the tipping slope is lower (39 deg, over a wider set of poses than before), and the arms draw more current at rest because the rear arms park low.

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
