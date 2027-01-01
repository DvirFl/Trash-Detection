# Parts list: one arm with a tweezer

For the first field test. Prices were read on 1 January 2027. "Guess" means that no price was looked up.

**On hold: do not order yet.** [ARM_CHOICE.md](ARM_CHOICE.md) recommends a simpler tool for butts. If we do build this arm, order the servos first, because they come from abroad.

## Order from abroad

| Part | Count | Price each | Seller | Ships to Israel |
|---|---|---|---|---|
| STS3250 servo, 12 V (turret, shoulder x2) | 3 | $75 | [Babsco](https://shop.babsco.com/products/feetech-sts3250-50kg-heavy-duty-double-shaft-smart-servo-12v), in stock | Yes, on request: email them for a quote |
| same, other sellers | | $88 to $97 | [AiFitLab](https://aifitlab.com/products/feetech-sts3250-servo-motor) | Not confirmed |
| ST3215 servo, **12 V, 30 kg.cm** (elbow x2, wrist, roll, tweezer) | 5 | up to $22 | [Waveshare](https://www.waveshare.com/st3215-servo.htm) | [Yes](https://waveshare.com/shipping) |
| Bus servo adapter (A) | 1 | $5 | [Waveshare](https://waveshare.com/bus-servo-adapter-a.htm) | Yes |
| Bearing 6810-2RS, 50 x 65 x 7 mm | 2 | $10, guess | [AliExpress](https://www.aliexpress.us/item/3256808950352455.html) or a local bearing shop | Check at checkout |
| Extension spring, wire 0.8, outside 8, body 40 mm (about 0.22 N/mm) | 2 | $2, guess | AliExpress or a local spring shop | Check |
| Compression spring, wire 0.4, outside 7, length 45 mm, 10 turns (about 0.08 N/mm) | 2 | $1, guess | same | Check |

Servo horns: each joint needs a 20 mm metal horn with four M3 threads. The shoulder and elbow use the driven side only. The wrist also needs the free-turning horn on the back. Ask the seller if horns and screws are included: the pages I read do not say.

## Buy locally

| Part | Count | Price | Seller |
|---|---|---|---|
| 12 V, 10 A desk supply | 1 | ₪128 | [Powercon](https://powercon.co.il/products/%D7%A1%D7%A4%D7%A7-%D7%9B%D7%95%D7%97-%D7%A9%D7%95%D7%9C%D7%97%D7%A0%D7%99-%D7%9E%D7%9E%D7%95%D7%AA%D7%92-12v-10a-%D7%A2%D7%9D-%D7%AA%D7%A7%D7%A2-dc-5-5-2-1-%D7%9B%D7%91%D7%9C-%D7%A7%D7%95%D7%9E%D7%A7%D7%95%D7%9D), in stock |
| ASA filament, light colour, 1 kg | 1 | ₪88 (0.9 kg) to ₪109 | [Eolas Prints](https://eolasprints.com/en-il/products/asa-filament) (UPS from abroad), [Bug](https://www.bug.co.il/brand/bambulab/asa/gray) (this grey was out of stock) |
| Aluminium tube, outside 25 mm, wall 1.5 mm | 225 mm | ₪30, guess | metal or hardware shop |
| Aluminium tube, outside 20 mm, wall 1.5 mm | 182 mm | ₪25, guess | same |
| Spring steel strip, 4 x 0.9 mm | 150 mm | ₪20, guess | hobby shop |
| Steel rod, 3 mm | 2 x 82 mm | ₪10, guess | hobby shop |
| Plywood, 18 mm: 1000 x 600, 2 of 338 x 180, 338 x 144, 180 x 180 | 1 set | ₪120, guess | timber shop that cuts to size |
| Emergency stop button and 10 A fuse, in the 12 V line | 1 | ₪40, guess | electronics shop |

## Fasteners (about ₪100, guess)

| Fastener | Count | Where |
|---|---|---|
| M2 x 6 self-tapping | 32 | servo fronts, 4 each |
| M3 x 6 cap | 4 | tweezer base to roll horn |
| M3 x 8 cap | 4 | wrist yoke to horn |
| M3 x 8 grub | 4 | pinion to tweezer horn: no room for heads |
| M3 x 8 countersunk | 38 | servo plates 24, turret clamp 4, roll plate 4, wrist plate 2, blade covers 4 |
| M3 x 10 cap | 24 | cheeks 16 (1 mm washer), rotor to horn 4 (0.5 mm washer), shoulder housing to rotor 4 |
| M3 x 14 cap | 4 | wrist yoke through the puck to the rear horn |
| M4 x 12 cap | 20 | cheeks 16, spring masts 4 |
| M4 x 20 | 4 | spring hooks |
| M4 x 30 cap | 8 | tube clamps |
| M4 x 40 cap | 8 | through the tubes 4, turret to deck 4 |
| M4 x 60 cap, **partly threaded** | 2 | tweezer slide |
| M4 nuts | 20 | clamps, tube bolts, turret, slide, spring hooks |
| Heat-set inserts, M3 (4.2 mm hole) | 36 | housings 24, rotor 8, yoke 4 |
| Heat-set inserts, M4 (5.6 mm hole) | 24 | cross blocks 20 with the spare pair, housing feet 4 |

Insert holes differ by brand. Change `M3_INSERT` and `M4_INSERT` in `cad/common.py` to match yours, then run the build again.

## Total

| | |
|---|---|
| Servos and adapter | about $340 |
| Everything else | about $190, mostly guesses |
| Shipping and 18% VAT | about $110 to $150, guess |
| **One arm** | **about $660** |

- Orders above $75 pay VAT, and [up to $500 there is no customs duty](https://www.vtaxlaw.co.il/en/insights/tax-regulation-news/personal-import-vat-exemption). The two servo orders are each below $500.
- **Saving:** the full design has five STS3250 per arm, for 0.5 kg items. For butts, the elbow can use the smaller servo. It has the same outline, so it can be upgraded later without new parts, for about $125 with VAT.
- The turret keeps the strong servo for its smaller play, not for its torque: turret play moves the tip sideways.
