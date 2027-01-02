# Which tool should pick up the litter?

**Decided on 1 January 2027: we build our own printed arm.** This page stays as a record of the comparison. Its figures are for the arm before it was shortened.


1 January 2027. Nothing should be ordered before the free test below.

## Recommendation

1. **Build first: a rail across a simple cart, with a suction nozzle for butts and a claw for cans.** The cart's driving gives the forward motion, the rail the sideways motion, and a short lift lowers the tool. Two carriages on one rail do the work of two arms.
2. **Runner-up: a ready-made RoArm-M2-S with the same nozzle.** It is the quicker way to a first demo, and it can reach beside the cart and under shrub edges, which the rail cannot. It must sit low, about 150 mm above the ground*, because from 356 mm it barely reaches forward.

**Both beat our own printed arm for butts on pavement.** The printed arm is slower, costs more than twice as much as the RoArm, and its aim is its weakest point. Keep its drawings for a later arm for shrubs.

## Comparison

| | Picks | Aim error at the tip | Time per butt | Price in Israel | Hours to build | Repair |
|---|---|---|---|---|---|---|
| **Rail and lift on a cart, nozzle and claw** | butts, paper, cans | [0.1 to 0.3 mm](https://openbuildspartstore.com/v-slot-nema-17-linear-actuator-bundle-belt-driven/) from the rail, plus the cart's own error | about 3 s* | about $300* | 15* | 3D printer parts |
| **[RoArm-M2-S](https://waveshare.com/roarm-m2-s.htm), ready-made, 0.54 m, with nozzle** | butts, light cans | about 4 mm, by its maker | 4 to 6 s* | about $250* | 3* | same type of servo, $22 |
| Our printed arm with tweezer | butts, cans with another hand | 3 to 5 mm tuned, 10 to 17 mm untuned (calculated) | about 14 s (simulated) | about $660 | 30* | printable, servos $22 to $97 |
| [SO-101](https://robonine.com/so-arm101-vs-so-arm102-bench-test/), 0.44 m | butts, 250 g | 13 mm measured, default settings | like RoArm | $230 in parts for two arms | 8* | printable |
| [reBot B601](https://physicalailab.io/en/seeed-rebot-arm-b601-price-dm-vs-rs-specs/), 0.6 m | everything up to 1.5 kg | [under 0.2 mm](https://www.hackster.io/news/seeed-studio-releases-their-own-affordable-and-open-source-robotic-arm-3403f854a281), by its maker | 4 to 6 s* | $1,330 plus shipping and VAT | 10* | open design, special motors |
| SCARA | butts, cans | 1 to 2 mm* | 3 s* | $300 to $500* | 30* | custom parts. No gain over a rail |
| Small delta | butts only | 1 mm* | 2 s* | $300* | 30* | needs a tall frame, small work area |

\* My estimate. Prices marked so include 18% VAT and a guess for shipping.

## Ways to pick up a butt

| Tool | For | Against |
|---|---|---|
| **Suction nozzle, 32 to 38 mm** | Forgives about 10 mm of aim*. Bent or flat butts do not matter. Nothing to close or open, and butts go straight into the bin. A robot dog with [nozzles on its feet got almost 90%](https://spectrum.ieee.org/robot-dog-vacuum), on sand and stairs too | Noise, sand, wet or stuck butts, and **fire: a burning butt must never reach plastic or paper**, so use a metal bin with a lid and a little water |
| Tweezer | Deep or tight cracks, no noise | Needs 2 to 4 mm of aim. Mostly failed on bent butts and in narrow cracks in simulation |
| Two needles | Stuck butts | Slow release, tips wear on stone, sharp near people |
| Rotating brush | Fastest on flat ground, needs no aim | Skips cracks, takes leaves and sand too |

Why suction should work: a smoked butt weighs [about 0.4 g](https://nvlpubs.nist.gov/nistpubs/ir/2019/NIST.IR.8256.pdf). By my calculation, air at about 5 m/s lifts it, or 9 m/s if soaked. A small [12 V vacuum moves up to 15 litres per second](https://bosch-professional.com/qa/en/products/gas-12v-06019E3000), which is 13 to 19 m/s in such a nozzle. Real flow through a hose is lower.

## What could make our arm fail on real hardware

Highest risk first.

| Risk | What is known | Cheapest test | Fix |
|---|---|---|---|
| 1. Play and sag | One STS3215 had [0.87 deg of play](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/), ignored moves under 0.9 deg, and sagged 2 deg at 10 kg.cm. The STS3250 had [0.43 deg](https://robonine.com/feetech-sts3250-smart-actuator-evaluation-of-accuracy-torque-and-backlash/) | One servo, a 300 mm stick and a ruler: $27 | Camera at the tip ($20 to $40*), the better servo in the turret, now in the [parts list](PARTS.md), a light spring on the turret ($2*), shorter reach (free) |
| 2. Servo heat | The STS3250 went from 40 to 70 C in 8 minutes at 40% load, in a 25 C room. A 35 C day is worse | [Bench test](../TEST_PLAN.md) | Springs, rest pauses, shade |
| 3. Bent butts and cracks | The tweezer mostly fails in simulation | [Hand test](SUCTION_TEST.md) with tweezers | Suction |
| 4. Printed brackets | Never printed or loaded. M2 and M3 screws [work loose in plastic](https://www.ay-robots.com/blog/en/servo-wear-and-arm-maintenance) | Print one joint, hang 1 kg on it for an hour in the sun | ASA, metal inserts, thread lock |
| 5. Dust | No protection rating is published | Ten minutes of driving the tweezer over dry sand | Felt rings, no grease |
| 6. Grass | Simulated only | Fork and cards on a lawn | A small rake hand |

Aim matters most because the simulation needs about 4 mm on flat ground and 2 mm in cracks. A nozzle moves that limit to about 10 mm, which a $200 arm can meet.

## What would change my mind

- **Suction fails the [hand test](SUCTION_TEST.md):** keep the rail or the RoArm, and use the tweezer with a camera at the tip.
- **Shrub edges come first:** choose the RoArm, or the reBot if cans and bottles must be lifted there.
