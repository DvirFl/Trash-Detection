# Servo bench test

Decides whether the arms can lift a full 0.5 L bottle, before the servo order. Buy only one STS3250, one STS3215, their bus driver board and a 12 V, 10 A supply.

| Part | Price |
|---|---|
| [STS3250](https://aifitlab.com/products/feetech-sts3250-servo-motor) | $97 |
| [ST3215, 30 kg.cm](https://waveshare.com/st3215-servo.htm) | up to $22 |
| [Bus servo adapter](https://waveshare.com/bus-servo-adapter-a.htm) | $5 |
| 12 V, 10 A supply, lever, weights (my guess) | $40 |
| **Total, without shipping and tax** | **about $165** |

**Why:** the design assumes that a servo holds a third of its stall torque all day. One seller lists 16 kg.cm for the STS3250, which is about that. A data sheet for the 7.4 V STS3215 suggests a quarter.

## Load levels

Hang the weight from a horizontal 200 mm lever. Subtract the lever's own share: half its mass.

| Servo | Joint | A: design load | B: pass level | C: a third of stall |
|---|---|---|---|---|
| STS3250 | shoulder, elbow (two per joint) | 12.5 kg.cm: 0.63 kg | 14.4 kg.cm: 0.72 kg | 16.7 kg.cm: 0.83 kg |
| STS3215 | wrist | 5.7 kg.cm: 0.28 kg | 7.5 kg.cm: 0.38 kg | 10 kg.cm: 0.50 kg |

- A is the worst modelled load with a 0.5 kg item. For the STS3250 it equals a quarter of stall.
- B adds 15% for two servos that share a joint unevenly. For the STS3215 it is a quarter of stall.

## Steps

1. Clamp the servo to a plate like the arm bracket, at room temperature. Put a guard under the weight and keep hands clear of the lever.
2. Every second, log temperature, current, voltage and position from the servo bus. Check the temperature once with a separate thermometer on the case.
3. **Hold:** level A for 10 minutes, cool to within 5 C of the room, then B for 10 minutes.
4. **Work:** level B, 60 deg up and down, 3 s moving and 4 s at rest, for 30 minutes.
5. **Margin:** level C for 5 minutes. Record it, no pass limit.
6. Stop any run at 65 C. The servo cuts out at about 70 C.

## Pass limits, both servo types at level B

| Measure | Limit |
|---|---|
| Temperature at the end, corrected to a 35 C day | 60 C or less: at most 25 C above the room |
| Temperature trend in the last 3 minutes | less than 1 C per minute |
| Position drift while holding | 1 deg or less |
| Resets, overload or cut-outs | none |

## What the result means

| Result | Decision |
|---|---|
| Both pass B | Order the design as it is |
| STS3250 passes A only | Keep it, but lift at most 0.4 kg |
| STS3250 fails A | Larger shoulder and elbow servos, then repeat the test |
| STS3215 fails B | Use an STS3250 at the wrist, and recheck the loads |

Also use the logged current at A to replace the assumed current in the power budget.
