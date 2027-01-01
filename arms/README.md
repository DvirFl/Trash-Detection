# Rover arms (v0.4)

Two arms for the JPL Open Source Rover (OSR). Butts on sidewalks come first. `rover_arms/design.py` holds every dimension; the models are generated from it.

| | `picker` (left) | `grabber` (right) |
|---|---|---|
| For | butts, caps, foil, cracks | cans, bottles, wrappers, in and under shrubs |
| Links (upper, fore, tool) | 240, 240, 155 mm | 320, 300, 205 mm |
| Hand | two 0.9 x 4 mm spring-steel blades with a 0.8 mm lip, up to 38 mm opening, 15 mm sprung float | interleaved tines, 3 over 2, so grass and twigs pass through |
| Reach past the front wheels | 0.14 m | 0.32 m tool down, 0.47 m with the tool low |
| Design payload | 50 g | 0.5 kg close in, about 50 g at full reach |
| Modelled mass | 0.76 kg with camera | 0.98 kg |

## Use

```bash
pip install mujoco numpy pytest
python scripts/build_models.py   # regenerate models/
python scripts/check_design.py   # reach, torque, tipping, path to the bins
python scripts/run_trials.py     # scripted pickups in MuJoCo
pytest tests
```

| Module | Purpose |
|---|---|
| `design.py`, `servos.py` | geometry, limits, masses, bins, poses, servo data |
| `mjcf.py`, `urdf.py` | model writers; `mjcf.build(extra=, assets=)` adds terrain and litter |
| `ik.py` | `solve(arm, target, pitch, roll)`, closed form |
| `analysis.py`, `trials.py` | static checks, pickup trials |

## Conventions

- Frame: OSR `base_link`, 0.273745 m above ground, x forward, y left. SI units, radians. q = 0 is straight ahead.
- Joints per arm: `_turret, _upper, _fore, _wrist, _roll`, then jaws. Actuators use the same names.
- Jaw command: `picker_jaw_l` 0.0008 to 0.020 m per side; `grabber_jaw_u` -4 to 55 deg. The second jaw follows.
- `<arm>_grasp` sites mark the grasp point. `design.CARRY` is the carry pose (keyframe `ready`), folded clear of `mast_cam`. Turn to the bins only in `TRANSIT`.
- Move one arm at a time. Give the picker targets with y >= 0.
- The URDF has the arms only, without the shoulder springs. Add 4.0 and 1.0 N*m x cos(shoulder) there.

## Design choices

- **Grip force comes from bending the blades.** They bend about 1.2 N/mm, so closing 1 mm past the butt gives about 1.2 N. The servo cannot resolve 1 N directly.
- **In cracks, grip the butt by its ends.** The blades then enter edge-on, which tolerates more sideways error than gripping across.
- **Shoulder springs** carry most of the arm's weight. Without one, a full 0.5 L bottle loads the grabber shoulder to 176% of rated torque.
- **The wrist camera turns with the picker jaws.** It is on `picker_roll`, 45 mm to the side, tilted 19 deg, 13 cm from the tips. On the wrist, the hand hid the tips when the jaws were turned 90 deg.
- **Butts go in a separate lidded steel tin**, since some may still be lit.

## Results (MuJoCo)

Single-item checks in `scripts/run_trials.py`: nine pickups per item, with the aim off by 0 or the stated error in x and y.

| Item | Aim error | Picked |
|---|---|---|
| Butt on flat sidewalk, across or by its ends | 3 mm | 9/9, 6/9 |
| Butt in 15 mm crack, by its ends | 3 mm | 6/9 |
| Butt in 15 mm crack, across | 1 mm across, 3 mm along | 6/9 |
| Butt in 10 mm crack, by its ends | 1.5 mm across, 3 mm along | 6/9 |
| Empty can, full 0.5 L bottle, can with the arm low | 10 mm | 9/9 each |

- Tipping: needs a slope of at least 45 deg in the worst checked pose, at low speed.
- Paths to the bins clear the mast, bins, other arm and wheels in 26 of 27 checked cases. At (0.55, -0.2) with the tool low, the wrist meets the front wheel.

Random scenes in `garbage_sim`, run by the simulation thread on arms v0.4 (100 each, up to 3 tries). The second look from `picker_cam` is modelled as aim noise of 1 mm, 1.5 mm in z and 3 deg (sd).

| Scene | With second look | Without |
|---|---|---|
| Flat sidewalk | 100% | |
| Curb | 100% | |
| Crack, 10-30 mm wide | 97% | 85% |
| Crack with grit and a raised slab | 94% | 81% |
| Mixed garbage | 100% | |
| Under a shrub | 67% | |

At the closer aim, one-try success on round butts rose from 25% to 72% in 8 mm cracks and from 82% to 100% in 10 mm cracks against the v0.2 blade (60 trials each, 20 mm deep). At the coarser aim, the two blades are not distinguishable. So cracks need a second, closer look more than another blade.
The lip makes end grips on flat ground weaker (6/9, was 9/9), so grip across there.

## Not proven yet

- The simulation covers flattened and wet butts and bending branches, but not grass, paper stuck to the ground, blade bending or servo backlash.
- Bent butts in cracks under 15 mm wide mostly fail on one try (25% at 12 mm).
- The picker camera seems to catch on branches: under shrubs the picker got 22 of 46 items, against 30 of 46 with the camera box made non-colliding. Sidewalks are not affected.
- The grabber cannot lift flat items such as sticks, so those go to the picker.
- Gravity sag is cancelled in the trials, as wrist-camera correction would do. Servo backlash (up to 0.5 deg, about 4 mm at the picker tip) is not modelled. Cracks need that correction.
- Link masses, rover mass (about 15 kg), STS3215 mass, and STS3250 rated torque and stall current are estimates. The OSR repository gives no measured mass, so weigh the rover.
- No printable or machinable parts exist yet.

## Main parts

| Part | Qty | Listed price | Where |
|---|---|---|---|
| Feetech/Waveshare ST3215, 12 V, 30 kg.cm | 8 | $16.99-21.99 | picker turret, elbow, wrist, roll, jaw; grabber wrist, roll, jaw |
| Feetech STS3250, 12 V, 50 kg.cm | 5 | EUR 67.18 ex VAT | picker shoulder; grabber turret, shoulder x2, elbow |
| RealSense D405 (60 g per the vision design) | 1 | not priced | picker wrist camera |
| Serial bus servo driver, separate 12 V 15 A supply | 1 each | not priced | keeps arm current off the OSR's 12 V rail |
| 22-25 mm aluminium tube, 0.9 mm spring steel, silicone sheet, extension springs | | not priced | links, blades, pads, shoulders |

Sources: [OSR](https://github.com/nasa-jpl/open-source-rover), [OSR URDF](https://github.com/nasa-jpl/osr-rover-code), [ST3215](https://docs.waveshare.com/ST3215_Servo), [ST3215 price](https://www.waveshare.com/st3215-servo.htm), [STS3250](https://www.welectron.com/Feetech-STS3250-Serial-Bus-Servo-12-V-50-kgcm).
