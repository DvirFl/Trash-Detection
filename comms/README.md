# Rover communication (v0.1)

Rovers share the ground between them, queue at the drop point, and pass on litter they leave behind. Calls and formats: [INTERFACE.md](INTERFACE.md).

```bash
pip install -e .[test] && pytest          # test_fleet.py needs ../vision or $ROVER_VISION_DIR
python -m rover_comms.keys keys/          # new keys for every outing
python scripts/study.py results/study.csv
```

| Module | Job |
|---|---|
| `mission.py` | map origin, blocks, each rover's share, radio profile |
| `wire.py`, `security.py`, `keys.py` | message formats, encryption, replay protection |
| `store.py`, `node.py` | lasting facts, claims, heartbeats, repair of losses |
| `areas.py` | which block next, queue at the drop point |
| `frame.py` | odometry to mission map from GPS, RTK or markers |
| `fleet.py`, `runner.py`, `links.py` | adapter for the vision code, background loop, UDP link |
| `sim/` | radio channel and sweeping rovers |

## Choices

| Choice | Why |
|---|---|
| **LoRa (SX1262, SF7, 250 kHz) as the main link** | The traffic is tiny: the busiest rover was on air 1.2 % of the time. Needs no router or phone network. Sub-GHz should suffer less from crowds and festival Wi-Fi than 2.4 GHz; not measured |
| Wi-Fi as an extra, same frames over UDP | for pictures, logs and RTK corrections when rovers are close. Both links can run at once |
| Not Wi-Fi HaLow for now | [One park test](https://community.morsemicro.com/t/eu-etsi-real-world-throughput-vs-distance-park-test-wi-fi-halow-mm8108-ekh-01-ekh-19/1154) got 4-6 Mbit/s to 100 m but unreliable links at 300 m. We don't need the speed |
| ROS 2 stays inside each rover | Discovery traffic doesn't fit LoRa. If ROS must cross Wi-Fi, use Zenoh: [best delay and reach](https://arxiv.org/pdf/2407.03091) of three in a mesh test |
| Blocks, not items | with GPS errors of metres, two rovers can't agree on one butt |
| No leader | any rover may vanish |

**Radio rules depend on the country.** EU: 869.4-869.65 MHz allows [10 % airtime](https://meshtastic.org/docs/overview/radio-settings). Israel: LoRaWAN lists [917-920 MHz, 16 dBm](https://lora-alliance.org/wp-content/uploads/2021/05/RP002-1.0.3-FINAL-1.pdf), apparently with 1 % airtime and 400 ms per frame; confirm with the ministry's rules. The `duty1` profile stays below 1 %.

**Range is unproven.** Estimate at 300 m: about 125 dB path loss (exponent 3.75), against a [143 dB budget](https://meshtastic.org/docs/overview/radio-settings) at 22 dBm, or 137 dB at 16 dBm. Crowds eat into that. Test with two boards ([about $26 each](https://www.waveshare.com/sx1262-868m-lora-hat.htm?sku=16807)) before buying more.

## Simulated results

60 x 40 m park, 0.3 items/m2, half of them in one quarter of the area; 0.25 m/s, 7.5 s per item, 3 min per emptying, 95 items per container. 8 random parks per row. Real protocol code, simulated radio with collisions.

| Case | Park covered, min | Collected | Two rovers in one block |
|---|---|---|---|
| 1 rover | 327 | 98 % | |
| 4 rovers, fixed shares, no radio | 113 | 97 % | 0 |
| **4 rovers, radio** | **87** | 96 % | 0 |
| 30 % of frames lost | 87 | 96 % | 0 |
| 60 % lost, up to 5 s late, 10 % repeated | 87 | 96 % | 6 s |
| 90 % lost | 89 | 97 % | 467 s |
| Two pairs cut off from each other for 20 min | 88 | 97 % | 0 |
| One rover disappears with its claim | 108 | 97 % | 0 |
| Same, fixed shares, no radio | never | 86 % | 0 |
| 1 % airtime profile | 87 | 96 % | 0 |
| 8 rovers, fixed shares, no radio | 54 | 96 % | 0 |
| 8 rovers, radio | 56 | 96 % | 0 |

- The radio pays when litter is uneven or a rover fails. **With 8 rovers it saved no time here**, because there are only 3 blocks per rover; see below. Without radio, though, rovers sometimes emptied at the drop point at the same time (34 to 62 s per run), which that row counts as possible.
- In the vision thread's own navigation code, two rovers cleared a 6 m sidewalk with 12 butts at 30 % loss, and never claimed the same block. One run, in `tests/test_fleet.py`.

### Block size with 8 rovers

Same park, 0.5 m position error, map fit fixed within a block, 3 parks per row (`scripts/scaling.py`).

| Blocks | Sweep beyond the edge | Radio, min | Fixed shares, min | Collected with radio |
|---|---|---|---|---|
| 10 m | none | 55 | 56 | 98 % |
| **5 m** | none | **44** | 62 | 97 % |
| 4 m | none | 47 | 64 | 96 % |
| 10 m | 0.5 m | 55 | 58 | 100 % |
| 5 m | 0.5 m | 56 | 73 | 100 % |

5 m blocks make the radio pay, 44 min against 56 for the best fixed split, but only if rovers don't sweep past the edges. That costs about 1 to 2 points of litter. Use 5 m with many rovers and an error of 0.5 m or less, otherwise 10 m. Splitting the last blocks was not tried.

### When the drop point is the limit

5 items/m2, 30 x 20 m, 5 m blocks, 3 min per emptying, 3 parks per row. Items per minute for the whole group, and share of time spent queueing:

| Rovers | 8 per min, 95 items | 12 per min, 95 items | 12 per min, 70 items | Same, two drop points |
|---|---|---|---|---|
| 1 | 4.9 | 6.2 | 5.5 | 5.8 |
| 2 | 9.8 (1 %) | 12.3 (1 %) | 10.9 (1 %) | 11.4 (0 %) |
| 4 | 18.1 (3 %) | 22.5 (5 %) | 19.1 (6 %) | 21.1 (2 %) |
| 6 | 23.2 (8 %) | 25.1 (20 %) | 19.8 (31 %) | 29.9 (4 %) |
| 8 | 25.0 (26 %) | 26.0 (35 %) | 20.3 (46 %) | 33.6 (11 %) |

One drop point can't pass more than container size / emptying time: 23 items per min with 70, 32 with 95. **Up to 4 rovers, one is enough. From 6, add a second or empty faster.** At 0.3 items/m2, queueing stays below 8 % up to 6 rovers and reaches 15 % with 8 rovers and 70 items.

## Is RTK GPS worth it?

Three rovers, 10 m blocks, sweeping one error width beyond each block:

| Position source | Assumed error | Collected | Time, min | Extra hardware |
|---|---|---|---|---|
| GPS near buildings | 4 m | 98 % | 235 | |
| GPS, open sky | 1.5 m | 99 % | 154 | |
| **Marker at the drop point + odometry** | 0.5 m | 100 % | 123 | printed tag |
| RTK | 0.03 m | 100 % | 119 | [EUR 176 board + EUR 89 antenna](https://www.ardusimple.com/simplertk2b-) per rover, plus a base and a link for its [500 bytes/s](https://learn.sparkfun.com/tutorials/what-is-gps-rtk/all) of corrections |

**Use a marker first.** It brings nearly all of RTK's gain. This needs odometry that drifts about 0.5 m between visits, which nobody has measured yet. If it drifts more, RTK is the fallback, but trees and walls hurt it.

**Keep the map fit fixed while sweeping a block.** If the rover follows GPS inside a block, its lanes shift: at 1.5 m error it then collects 91 % instead of 99 %.

## Limits

- No radio hardware has been touched. There is no LoRa driver yet, only the UDP link, tested between three processes on one computer.
- The position errors and how fast they wander (10 min) are assumptions. The simulated rovers see every item they pass.
- All rovers share one key. Someone who takes a rover can read it and pose as any machine until the keys change, so make new keys per outing.
- A rover that has just restarted can be fooled for a while by recordings of earlier messages. Jamming only makes rovers work alone.
- Claims are not relayed: two rovers that can't hear each other may sweep the same block.
