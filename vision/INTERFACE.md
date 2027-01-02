# Vision interface (v0.3)

Python types: `rover_vision/types.py`. On the wire: the same fields as JSON. SI units, radians.
Frame `base_link`: OSR URDF, 0.273745 m above flat ground, x forward, y left, z up (same as `rover_arms`).

## Vision -> arms: `GraspBatch`

One message per stop: `id`, `stamp` and `targets`, a list of `GraspTarget` for everything in reach.
Vision proposes an arm for each target, and the order of `targets` is the proposed order. The arm controller may
reassign items within a stop, and picks the gripper. The rover stays still until every target has a `GraspResult`, or until the
arms call `on_arms_clear(stamp)`: none is at the ground any more, so the rover may drive on while they empty their grippers.

### `GraspTarget`

| Field | Meaning |
|---|---|
| `id`, `stamp` | track id (string), seconds |
| `label`, `confidence` | type (below), 0..1 |
| `p_trash` | chance that it is trash at all, 0..1. Calibrated on real photos (`models/litter.json`) |
| `look_first` | true when the mast camera is unsure: look with the arm camera, and answer `not_trash` if it isn't |
| `arm` | proposed arm (`fl`, `fr`, `rl`, `rr`), or empty |
| `position` | centre of the item's **top-down footprint, on the supporting surface** (x, y, z) |
| `yaw` | long axis in the x-y plane, range [-pi/2, pi/2). Close the jaws **perpendicular** to it |
| `length`, `width`, `height` | footprint and height above the surface, m. `width` is the shorter side seen from above |
| `normal` | unit normal of the supporting surface |
| `cov` | 3x3 position covariance, m^2 |
| `yaw_std` | rad |
| `from_memory` | true for items beside the rear arms. The mast camera can't see them now, so look with the arm's camera first |
| `filter_point`, `filter_yaw` | optional, butts with a visible cork-coloured filter: its middle (x, y) and the direction from the burnt end to the filter end |
| `crack_yaw`, `crack_width`, `crack_point` | optional, set only after a wrist-camera look at an item in a crack. `crack_point` is (x, y) on the crack's centre line beside the item |

Types: `cigarette_butt`, `bottle_cap`, `can`, `bottle`, `cup`, `wrapper` (film, packets, foil, paper, tissue),
`stick` (straws, cutlery), `carton` (boxes, food containers), `bag`, `glass_shard`, `other`.
`dog_poop` is reserved: it is never sent as a target, and the wheels keep off it. Treat unknown labels as `other`.
`rover_vision/taxonomy.py` maps the TACO names to them. Vision names no grippers.

Sent only when the rover is stopped. Accuracy to design for (95 %): 5 mm in x-y, 7 mm in z, 15 deg in yaw.
`height` from the mast camera is good to a few mm. For butts, caps, sticks and shards it is a typical value, not a measurement. Near a gripper's height limit (12 mm for the flat gripper), let the arm camera decide.

## Arms -> vision: `GraspResult`, one per target

`target_id`, `outcome` (`success | missed | dropped | unreachable | not_trash`), `stamp`.
Answer `not_trash` after a close look that says so, and also when the item does not lift with light force: it may be rooted. Let go of it.
`not_trash` removes the item for good. An item missed from memory is seen by the mast camera again before the next try.
Vision uses results to clear the map, retry after a new look, and label training images.

## Tip camera -> pick sequence: `Picker` (`rover_vision/pick.py`)

`READY` means "aimed", **not** "the needles may come out". The needles may come out only when `READY` is reported **and** the foot sensor reads pressed;
the pick sequence checks that. This matters most when the foot hides the butt (last 12 mm): `READY` then rests on the last good picture.
Inputs: picture, joint readings, both with their time, and `pressed` from the foot sensor. Once pressed, Picker makes no sideways move.
With `check=ButtCheck()` the picker may give up with `reason` "not a butt" (leave it), and with `limits=TWO_LOOKS` also "not sure that it is a butt" (turn the hand by 180 degrees and look once more, passing `before=picker.score`).
`Settings(foot=...)` is the height of the closed tips at which the foot first touches: 0.0065 m for the needles with the V guide, 0 for the tweezer. `picker.floor` is the learned ground; pass it on to the next pick.

## Camera for the simulation

Mast camera `mast_cam`, on `base_link` at (0.165, 0, 0.50), pitched 50 deg down, no roll or yaw.
1920x1440 RGB, 66 deg horizontal FOV, plus aligned depth in metres.
Needed per frame: RGB (uint8 HxWx3), depth (float32, metres along the optical axis), base pose, and true butt poses.

## Rover <-> rover, and later the drone: `GarbageReport`

`source_id`, `source_kind` (`rover | drone`), `report_id`, `stamp`, `frame` (`map` or `wgs84`), `position`, `cov` (2x2), `label`, `confidence`, `state` (`seen | claimed | collected | not_found`).
Reports are hints to go and look. A rover only grasps what its own camera has confirmed.
