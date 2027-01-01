# Hand cart for the printed arm

Becomes the rover base later. Carries one arm now, a second one later. Designed in CAD and calculated, **not built yet**.
**Status:** frozen on 2 January 2027 for the shortened arm, mount confirmed by the arm design. Buy it after the arm has passed the table test.
Drawing with cut plan and assembly: [cart_drawing.pdf](cart_drawing.pdf). Picture: [cart.png](cart.png).

| | |
|---|---|
| Size | 700 x 722 mm, deck 356 mm, handle 940 mm |
| Weight | about 12 kg of plywood, 30 kg with arm, battery and computer |
| Tipping | not below 23 degrees with one arm reaching out with 0.5 kg |
| Arm mount | moves about 0.03 mm under that load, goal 0.5. At the tip that is about 0.4 mm |

The stiffness assumes glued ribs and average plywood, and leaves out play in wheels and caster. The push test below decides.

## Arm and boxes

- Left turret: 70 mm behind the front edge, 90 mm left of the middle. Slot and holes from `turret_plate`.
- Butt tin on the front rib, can box (200 x 400 x 150 mm inside) on the shelf, battery and computer behind it. Batteries are over 500 mm from the butt tin.
- The camera mast stops the arm at 18 degrees to the right, so one arm covers the left and middle, not the near right corner.
- Two arms side by side are not checked yet. Cut the right slot only after that.

## Parts

| Part | Count | Price | Seller | Used again on the driving base |
|---|---|---|---|---|
| Plywood 17 mm, 2440 x 1220. Half a sheet is enough | 1 | ₪189 | [Noyman](https://www.noyman-wood.co.il/%D7%93%D7%99%D7%A7%D7%98-%D7%A1%D7%A0%D7%93%D7%95%D7%95%D7%99%D7%A5---i3624), cuts to size, ask for a quote | yes, except the 4 axle plates |
| Cutting | | ₪80, guess | same | yes, mostly |
| Rubber wheel 200 x 50, hub 60, bore 20 mm | 2 | ₪70.70 each | [Galcha](https://galcha1.com/products/%D7%92%D7%9C%D7%92%D7%9C-8-%D7%92%D7%95%D7%9E%D7%99-%D7%A9%D7%97%D7%95%D7%A8), in stock, pickup in Petah Tikva | no, motors replace them |
| Swivel caster 200 mm with brake, 240 mm high, plate | 1 | ₪106 | [Galcha](https://galcha1.com/collections/%D7%92%D7%9C%D7%92%D7%9C%D7%99%D7%9D-%D7%9C%D7%AA%D7%A2%D7%A9%D7%99%D7%94) | yes |
| M20 x 130 bolt, lock nut, washers up to 37 mm outside | 2 sets | part of ₪120, guess | hardware shop | no |
| M8 x 70 coach bolts with washers and nuts, for the axle plates | 8 | | same | yes |
| M8 x 70 bolts, for the arm plate | 4 | | same | yes |
| Bolts for the caster plate, by its holes | 4 | | same | yes |
| Wood screws 4 x 50, wood glue | 50, 1 | | same | yes |
| Wood 45 x 20 x 800 (2), round bar 28 x 620 (1), 40 x 40 x 414 (1), 2 angle brackets for the mast | 1 set | ₪50, guess | same | mast yes; handle stays for pushing by hand |
| Paint or varnish | 1 | ₪50, guess | same | yes |
| **Total** | | **about ₪740 ($220)** | | **about ₪560 of ₪740** |

About a day of work with cut panels (my estimate), plus drying.

Not used again: the two wheels (₪141) and the M20 axle bolts (about ₪40, guess). New axle plates fit in the other half of the plywood sheet.

## Push test, before the arm goes on

1. Put the battery's weight in the tray, lock the caster, and wedge both front wheels.
2. Screw two stiff 700 mm battens side by side to the arm plate at the turret place, pointing forward 600 mm past the turret centre. They must not touch. One is the lever, the other only shows the movement.
3. Pull the lever's end down with a kitchen or luggage scale to 1.15 kg. That is more than the shortened arm needs: it reaches 445 mm.
4. Read how far the end of the **other** batten moves against a ruler standing on the ground. Repeat three times, also pulling sideways.

**Pass: 1 mm or less**, and back to the start when released. The calculation gives 0.4 mm without play. If it fails, remove wheel and caster play first (washers, tighter axle), then look for an unglued rib.

## Use

Lock the caster and put wedges at both front wheels before the arm moves. The front wheels have no brake.

Check the design after a change: `python cart.py` here, or `python -m pytest base/tests` from the repository. Then `python draw.py` (matplotlib) and `python render.py` (mujoco).
