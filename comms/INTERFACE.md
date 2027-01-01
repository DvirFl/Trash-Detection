# Communication interface (v0.1)

Owner: communication thread. Messages between rovers, from the later drone, and from an operator's radio.

**Rules.** Nothing received can start a grasp or a drive without the rover's own checks. Every position carries its error. With no link, a rover works alone.

## Python calls

```python
mission = Mission.load("mission.json")                       # same file on every machine
node = Node(my_id, next_boot("/var/lib/rover/boot"), mission, keys.load("rover.json"))
comms = Comms(node, UdpLink(), Alignment()).start()          # background thread, 10 Hz
fleet = Fleet(garbage_map, comms)                            # replaces rover_vision.fleet.Fleet
```

| Call | Meaning |
|---|---|
| `fleet.sync(now)`, `free(track, now)`, `claim(track, now)` | as before. `now` must be `time.monotonic()` when `start()` is used |
| `fleet.report_avoid(xy)`, `fleet.avoid()` | spots to keep the wheels off: xy, error, label |
| `next_block(node, xy, now)` | claims the next ground block to sweep. Set `fleet.sweep` to it, call `node.finish(block)` after |
| `drop_turn(node, xy, now)`, `leave_drop(node)` | queue at the drop point with the best mix of distance and queue: (index, is it my turn) |
| `comms.align.move(odom_xy)`, `.add(odom_xy, map_xy, sigma, source, turn)` | feed odometry, and GPS, RTK or marker fixes |
| `node.status = Status(...)` | position, error, mode, battery, fill, needs emptying |
| `node.peers` | the other rovers' last status and when it was heard |
| `node.stopped` | an operator asked for a stop. An extra only, never the safety stop |

Hold `comms.lock` around direct `node` calls while the thread runs. Positions in `Fleet` are in the rover's own odometry map; `next_block` and `drop_turn` take mission map positions, from `comms.align.to_map`.

## Mission map

Metres from `Mission.origin` (WGS84), x east and y north unless `turn` is set. Blocks are numbered in snake order; each rover starts in its own share of them. Machines with a different mission file are ignored.

## Frames

At most 200 bytes, little endian. `version+type 1, mission 2, sender 1, boot 2, counter 4 | encrypted body | tag 8`. Senders: 1-199 rovers, 200-239 drones, 240-255 operators.

| Message | Content | When |
|---|---|---|
| `HEARTBEAT` | status (13 bytes with clock), up to 4 claims (4 bytes each), newest record number held from each machine (4 bytes each) | every 5 s (25 s in the `israel` profile), and 3 times after a claim changes |
| `RECORDS` | up to 12 lasting facts of 14 bytes, from one machine | new facts at once, then again whenever a heartbeat shows that someone lacks them |
| `STOP` | empty | operator only |

| Record | Meaning | Who may create it |
|---|---|---|
| `SEEN` | litter someone else should fetch: label, position, error, confidence | all |
| `COLLECTED`, `NOT_FOUND` | outcome for an item or avoid spot | rovers; drones only `NOT_FOUND` |
| `DONE` | block finished | rovers |
| `AVOID` | do not drive here, such as dog poop | all |

New labels go at the end of `LABELS` in `wire.py`; older rovers show them as `type_12`. Unknown record kinds are stored and passed on, not acted on.

## Claims

- A claim covers a **ground block** or a **drop point**, never one item.
- Lowest claim number wins, then lowest rover id. No clocks are compared.
- Claims lapse 45 s after the last heartbeat (225 s in the `israel` profile). At a drop point, claims form the queue.

## Drone (later)

The drone calls `Scout.report(SEEN or AVOID, label, xy, sigma, confidence)`, with xy from `mission.from_gps(lat, lon)`, and sends `next_frame()` in a loop. It never listens, holds only its own key, and can't claim, finish or collect anything.
