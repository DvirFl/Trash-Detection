# Rover arms (v1.0 draft)

Four arms with swappable grippers for the JPL Open Source Rover (OSR). Every dimension is in `rover_arms/design.py` and `rover_arms/grippers.py`; the models are generated from them.

![Front left and front right views](preview.png)

## Arms

| | `fl`, `fr` (front) | `rl`, `rr` (rear) |
|---|---|---|
| Links (upper, fore) | 320, 300 mm | 240, 240 mm |
| Modelled mass, no gripper | 0.87 kg | 0.68 kg |
| Swaps grippers | yes | no, tweezer only |
| Picks from, x and \|y\| in `base_link` | 0.40 to 0.60, 0.06 to 0.40 m | -0.30 to -0.10, 0.32 to 0.45 m |

One front arm at a time can also work the centre strip (\|y\| < 0.06).

**Build the front pair first.** The rear pair adds little or nothing (see Collection rate).

## Grippers

| Kind | For | Checked in simulation |
|---|---|---|
| `tweezer` | butts, caps, foil, sticks, items up to 34 mm wide | butt from flat ground |
| `tines` | cans, bottles, cups, bulky items | can, full 0.5 L bottle |
| `flat` | trays, cardboard, paper | 10 mm thick tray. **A 2 mm card fails** |
| `needle` | dry butts in cracks | geometry only, not piercing |

`grippers.choose(label, width, height)` picks the kind from size, since the detector's labels are not reliable yet: up to 34 mm wide goes to `tweezer`, otherwise up to 12 mm high to `flat`, and the rest to `tines`. It never picks `needle` yet.

**Coupling:** push in, then twist 45 deg with the arm's own roll joint, so the swap needs no extra motor. Spring pins carry 12 V and the servo bus. Each gripper has its own servo, whose bus ID tells the rover what is fitted. A swap takes about 13 s, of which 1.8 s is an assumed latch time, so collect one type of garbage before swapping.

**Rack:** two grippers on the deck, plus one empty slot per front arm for the tweezer it puts down.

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

## Collection rate

Physics runs by the simulation thread (`../sim/README.md`): about 9 items per m2 on a 0.8 m strip, 8 strips per row. Speed is against two front arms taking turns.

| Litter | Crew | Items per min | Speed |
|---|---|---|---|
| Butts | two arms in turn | 5.0 | 1 |
| | **two at once** | 8.4 | **1.68** |
| | four at once | 8.1 | 1.62 |
| 70% butts | two at once | 5.7 | 1.20 |
| | four at once | 6.2 | 1.30 |

- **The rear pair adds nothing on butts and about 10% at best on mixed litter.** The vision thread's driving simulation agrees: 24 spread-out butts on 4 x 2 m took 8.1 min with two arms and 8.4 min with four.
- **A gripper change costs 14 s on average**, including waiting for space. It buys completeness, not speed, so fit the grippers for the litter in the area.
- All four arms can't serve the front: only two turrets fit across it, and a long arm on a rear turret would reach x = 0.42 m at most.
- Front arms also reach `design.FAR` (x up to 0.67 m, \|y\| up to 0.22 m), which adds 16% to their tweezer area. The driving simulation puts the gain at 4% on spread-out butts and nothing on grouped ones, over four layouts each.

`scripts/collection_rate.py` is an earlier timing model without missed grasps. It overstates the rear pair (10 to 25%).

## Why four is the limit

- **Deck:** four turrets, the mast and the rack fill the 356 x 254 mm deck. The bins already hang behind it.
- **Collisions:** two arms on one side hit each other in 19% of random poses where both turn or drop. The controller must let one arm per side use the bins at a time.
- **Power:** with one arm moving, the arms draw 4 to 6 A on average and up to 17 A at 12 V in total. This is a torque-based estimate without idle draw. Give the arms their own 12 V supply, sized by measurement before several move together.
- **Payload:** the OSR gives no rated payload. The model weighs 17.1 kg in total, and its rover mass is an estimate. Weigh the rover and test it loaded.

More arms need a longer body or a trailer. A second rover adds rate without sharing bins or deck.

## Use

```bash
pip install mujoco numpy pytest
python scripts/build_models.py      # regenerate models/
python scripts/check_design.py      # reach, load, hits, swap paths, tipping
python scripts/run_trials.py        # pickups and swaps in MuJoCo
python scripts/needle_geometry.py
python scripts/collection_rate.py
pytest tests
```

| Module | Purpose |
|---|---|
| `design.py`, `grippers.py`, `parts.py`, `servos.py` | dimensions, limits, masses, rack, bins, poses |
| `mjcf.py`, `urdf.py` | model writers. In `rover_arms_swappable.xml`, toggle `weld_<gripper>__<place>` in `data.eq_active` to swap |
| `ik.py` | `solve(arm, target, pitch, roll, tool)`, `at_slot(...)` |
| `analysis.py`, `trials.py`, `throughput.py` | static checks, physics trials, timing model |

Frame: OSR `base_link`, 0.273745 m above ground, x forward, y left. SI units, radians. Joints are `<arm>_turret, _upper, _fore, _wrist, _roll`.

## Moving the arms

- Turn only in `TRANSIT`, and no further than 35 deg inwards, or the forearm hits the mast head.
- After using the bins, turn back to the `CARRY` turret angle (120 deg) before waiting, or front and rear arms block each other.

## Checks

- Each pickup case ran once, with perfect aim: butt (front and rear arm), can, full bottle and tray reached the bin.
- Butts on flat ground, front arm, aim off by up to 3 mm: 81/81 picked in the normal area and 81/81 in `FAR`.
- Checked servo loads stay at or below 93% of rated torque (flat gripper, 150 g). A full 0.5 L bottle must be at x = 0.50 m or nearer.
- Clear paths, except six of 240 checks with the tines near the front wheels (wheel contact).
- Both front arms out: tips over at a 48 deg slope, standing still.

## Not proven yet

- Thin flat items. A suction cup is the next thing to try, since rigid jaws slide over them.
- `flat` and `needle` in random scenes. The simulation thread ran only tweezers and tines: 92 to 100% picked in up to 3 tries on pavement, curbs and cracks, and 65% under a shrub.
- Four arms moving together in physics, latch wear, dirt on the contacts, and servo backlash.
- Link masses, STS3215 mass, and STS3250 rated torque and stall current are estimates.
- No printable or machinable parts exist yet.

## Main parts

| Part | Front pair | All four arms | Listed price |
|---|---|---|---|
| Feetech STS3250, 12 V, 50 kg.cm | 8 | 10 | [EUR 67.18 ex VAT](https://www.welectron.com/Feetech-STS3250-Serial-Bus-Servo-12-V-50-kgcm) |
| Waveshare ST3215, 12 V, 30 kg.cm (one per gripper included) | 8 | 18 | [$16.99 to 21.99](https://www.waveshare.com/st3215-servo.htm) |
| RealSense D405 wrist camera | 2 | 4 | not priced |

The needle gripper adds one ST3215.
