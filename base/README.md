# Rover base: simpler than the JPL rover

2027-01-01. Needs: "What a base must do" in [DESIGN.md](../design/DESIGN.md). Nothing has been bought or tested.
Prices: $1 = ₪3.3 (rounded). "Landed" adds 18% VAT and a guessed $150 shipping.

## Recommendation

**1. Now: the [hand cart](cart/README.md), about $220.** It carries the printed arm and becomes the rover frame. My earlier figure of $150 was too low.

**2. After the arm works: try hoverboard motors with added encoders, about $490 more.** This replaces my first choice, because the design lead relaxed the needs: lowest speed 0.1 m/s, stops within 5 cm with the position known to 1 cm, 10 degrees on paving only. Bought in Israel, battery included.

**Runner-up: servo hub motors, about $1,240 more with battery.** Take these if the hoverboard's board can't be used or it drives too roughly.

## Motors, full cost

Totals from [costs.py](costs.py), where every guess is marked. All include the wireless stop and 12 V converter; the cart's $220 comes on top.

| | B. Hoverboard, added encoders | A. Servo hub motors | C. Geared 24 V motors |
|---|---|---|---|
| Cost | **$490**, or about $670 if its board can't be used | **$1,240** | **$1,170** |
| Battery | included, size not stated | [₪1,395](https://www.sollan.co.il/product-category/%D7%A1%D7%95%D7%9C%D7%9C%D7%95%D7%AA/%D7%9E%D7%A6%D7%91%D7%A8%D7%99-%D7%9C%D7%99%D7%AA%D7%99%D7%95%D7%9D-lifepo4/) | same |
| Bought in Israel | [₪799](https://www.zap.co.il/compmodels.aspx?modelid=937847) | no, shipping not confirmed | [₪499 each](https://topirzul.co.il/--36/%D7%9E%D7%A0%D7%95%D7%A2-24V-DC-250W-%D7%A2%D7%9D-%D7%92%D7%99%D7%A8-75-%D7%A1%D7%9C-%D7%93-%D7%90%D7%95-120-%D7%A1%D7%9C-%D7%93-%D7%A6%D7%99%D7%A8-17-%D7%9E-%D7%9E.html), in stock; [controller](https://www.pololu.com/product/3683) from abroad |
| At 0.1 m/s | 17 counts/s built in, so the added encoder must do the control. May still run roughly | 650 counts/s | 36 N*m at 75 rpm: strong and slow enough |
| Holds on a ramp without power | no | no | not stated. I found no worm gear motor with encoder in Israel |
| Main risk | the board | shipping | wheel hubs to be made, no encoder |

**Which hoverboard boards work** ([list](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Firmware-Compatibility)): one single board with an STM32F103RCT6, STM32F103RET6 or GD32F103RCT6 chip. Not AT32 chips. Two separate boards need other, less common firmware. The shop can't usually tell, and you only see it after opening, so the ₪799 is a gamble.

**Fire risk:** buy new, with a UL 2272 mark on the board and the box, never second-hand. US authorities link hoverboards to [more than 300 fire or overheating incidents](https://www.cpsc.gov/s3fs-public/CPSC-Hoverboard-Safety-Alert.pdf). Charge only with its own charger, outdoors or away from anything that burns, and never unattended. The mark covers the unchanged product, not our conversion. Keep the butt tin 200 mm or more from the battery.

**Wireless stop:** a plain remote relay is not enough, because nothing happens when its signal is lost. It must cut power by itself when the signal stops.

## All bases, first comparison

Written for the stricter needs: creeping at 0.05 m/s. Prices without battery and wireless stop.

| Base | Price | Load | Build | Clearance | Sidewalk / grass / curb | Python or ROS 2 | Verdict |
|---|---|---|---|---|---|---|---|
| **Servo hub motors + caster** | motors [2 x $115](https://zltech-hubmotor.en.made-in-china.com/product/xONGPlcblKks/China-Zltech-IP54-8inch-24V-5-5n-M-150W-Rubber-Tire-Single-Shaft-Wheel-Hub-Servo-Motor-with-1024-Wire-Encoder-for-Agv-Robot-Support-Custom.html), driver [$158](https://zltech-hubmotor.en.made-in-china.com/product/iZOAvSsMeeWq/China-Zltech-CE-RoHS-Zlac8015D-24V-48V-15A-500W-3phase-Canopen-RS485-Dual-Channel-Brushless-DC-Hub-Motor-Controller-Driver-for-Mobile-Robot.html); $840 landed with frame | [120 kg per pair](https://aifitlab.com/products/zhongling-zllg80-asm250-l-v1-0-motor) | a weekend* | set by the frame, about 12 cm | good / short and dry / no | RS485: [Python](https://relatedrepos.com/gh/rasheeddo/ZLAC8015D_python), [ROS 2](https://github.com/JosefGst/zlac_ros2) | runner-up now |
| Hoverboard motors, same frame | [₪799](https://www.zap.co.il/compmodels.aspx?modelid=937847) new in Israel, with battery | 100 kg rider | a weekend* plus flashing | about 8 cm* | good / poor / no | [ROS 2](https://github.com/DataBot-Labs/hoverboard_ros2_control), after [replacing the firmware](https://github.com/alex-makarov/hoverboard-firmware-hack-FOC); many boards differ | **first try now**, with added encoders |
| Used wheelchair | [₪2,000 to 6,000](https://m.homeless.co.il/yad2/1?inumber4=4434), plus a [$125 controller](https://www.allaboutcircuits.com/projects/building-an-rc-robot-using-a-wheelchair-base/) and encoders | a person | 1 to 2 weeks* | [7 cm](https://quantumrehab.com/quantum-power-bases/edge-3-stretto-specifications.asp) on one model | good / good / low ones, by model* | own driver for controller and encoders | only if curbs or wet grass matter; that model weighs about 85 kg with batteries |
| Lawn mower + OpenMower | new mower [₪7,750](https://www.topmarket.co.il/en/worx-wr206e-robotic-lawn-mower-grey-orange-en/) (the only Israeli price I found, not an OpenMower model), plus [about EUR 700](https://github.com/ClemensElflein/OpenMower) | not meant for any | [a weekend](https://github.com/ClemensElflein/OpenMower) for the electronics | low* | fair / best / no | ROS | too dear, no load rating |
| AgileX Scout Mini | [$5,600](https://www.roboticscenter.ai/es/store/product/agilex-scout-mini-2) | 10 kg | none | 11.5 cm | good / good / 4 cm | ROS 2 | too dear, too little load |
| Leo Rover | [EUR 5,499 ex VAT](https://www.leorover.tech/shop/leo-rover-assembled) | 5 kg | none | not given | good / good / 7 cm | ROS 2* | same |
| Waveshare UGV Rover | [$740 to 932](https://www.waveshare.com/ugv-rover-ros2-kit.htm) | not given; weighs 2 kg itself | hours* | 2.5 cm | fair / no / no | ROS 2 | far too small |
| JPL rover, for reference | [$1,600](https://github.com/nasa-jpl/open-source-rover), before shipping and VAT | not given | 100+ hours | 14 cm under the battery | good / good / see D10 | ROS | |

\* My estimate or general knowledge, not from a source.

## Servo hub motors in detail

Numbers from [base_check.py](base_check.py), on the cart frame with two arms. Masses, grip and rolling resistance are assumptions.

- **Slow driving:** at 0.1 m/s it gets 652 position counts per second, a hoverboard motor only 17. How smooth it really runs must be tested.
- **Standing still:** three contact points can't rock on uneven paving, and solid tyres don't bounce. With 6 kg of garbage it tips at 28 degrees or more.
- **Ramps, loaded:** 10 degrees on paving needs 4.6 N*m per wheel, rated 5.5. Grass at 5 degrees needs 4.2, and grip allows 5.0. Grass at 10 degrees fails.
- **Lost connection:** the driver has a [timeout, 1 s by default](https://fabacademy.org/2025/labs/rwanda/students/reginald-itiseng/Final_Project/motor%20driver%20data%20sheets/485_help.pdf). Set it to about 0.2 s.

**Weak point, also of the hoverboard:** no parking brake. When the stop cuts power on a ramp, the rover can roll. Test on flat ground first; ramps need a spring brake.

## What changes for the arms

Deck height stays 356 mm. Mount, wheels and mast positions are in the [cart drawing](cart/cart_drawing.pdf). The arms need 12 V.

## General garbage version

Yes for two arms, the 30 L bin and 6 kg of garbage on paving, gentle ramps and short dry grass. Not for curbs, wet or sloped grass. The motors could carry more than the 20 kg, but four arms would need the layout checked again.

## Not confirmed

- Shipping to Israel for the servo hub motors and driver: no seller page I could read says yes or no. Get a quote first.
- Shaft size, noise and real behaviour at creeping speed.
- The battery: the shop page gives conflicting figures for it. Encoder, converter and wireless stop prices are guesses.
- The hoverboard: its board type, battery size and smoothness at 0.1 m/s.
