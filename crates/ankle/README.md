# outrigger-ankle

The ankle device: where everything sits on it, and its controller with all settings. The firmware, both simulations and the docs take their
numbers from [`src/lib.rs`](src/lib.rs). It has no `std`, no heap and no `unsafe`.

> **There is no device yet.** The place of the lidar follows from what it has to see, and the other places are guesses. Nothing here is safe to wear.

## The frame

The origin is on the axis of the actuator, in the middle of the actuator. The axis goes through the ankle, and the actuator sits outside of it.

- **x** points forward, **y** to the left of the wearer along the axis, **z** up along the bar.
- **Toes up** is a turn around **-y**. That is positive for the encoder and the torque.
- The bar and the plate each have such a frame. Both are the same when the encoder reads a right angle.

## Where things are

In mm from the origin. *Outward* is away from the other leg, so the left device is the mirror image of the right one.

| What | On | Forward | Outward | Up | How it is turned |
| --- | --- | --- | --- | --- | --- |
| Cuff | slides on the bar | | | above the lidar | |
| Middle of the ankle | | 0 | -60 | 0 | |
| Lower side of the plate | plate | | | -80 | |
| IMU of the foot | plate | 60 | 0 | -60 | Its axes are x, y and z of the plate |
| IMU of the shank | bar | 0 | 5 | 190 | Its axes are x, y and z of the bar |
| Lidar | bar | 0 | 60 | 220 | The middle of its view points forward and 44° down. Its long side (55°) is the way of walking, its short one (42°) goes across |

Both IMUs have the same attitude, so they read the same while the ankle is at a right angle. Nobody has to walk first to find out how they sit.

The lidar does not use the inner 35 % of its view, because the foot and the actuator may be in it.

**The cuff slides, and no sensor moves with it.** The controller does not need to know how high it is.

## Why the lidar is there

**It sits as low as it can, so the cuff has room above it.** `reach` in [`src/lib.rs`](src/lib.rs) says how far in front of the ankle it sees the top of a step:

```text
reach = h sin(lean) + (h cos(lean) + a - step) / tan(down - 27.5° + lean)
```

`h` is the height of the lidar above the axis, `a` that of the axis above the floor, and 27.5° half of its view. Three things have to hold for people from 1.50 to 1.95 m, for the highest
step that a [home in the US](https://timnath.org/wp-content/uploads/2022/03/2018-RESIDENTIAL-STAIR-GUIDE.pdf) may have (196 mm), and if the lidar slips by 2° either way:

| What it has to see | Limit | Where that is from |
| --- | --- | --- |
| The top of the first step, with the toes at its front | `reach` at 7° of lean is 3 cm more than the toes | `ahead` needs one slice of 3 cm |
| The next steps, from on the stairs | `reach` at 34° of lean is 16 cm or more | **Fitted to simulated walks,** not physics |
| The floor at the foot | The lower edge of the view meets the floor before the ball of the foot | `floor` needs to know where the foot lands |

Below 21.5 cm, no angle does all of that. 22 cm leave 44°. **If it sits higher, it has to look down more:** 45 to 50° at 25 cm, and 47 to 55° at 28 cm. The test
`the_lidar_sees_the_highest_step_for_small_and_tall_people_and_sits_as_low_as_it_can` works that out again.

- **Straight down does not work.** It shows the gap below the foot best, but never the first stair.
- **The lean of 7° and 34° is that of the simulated people.** Real ones may lean differently on stairs.
- **There is not much room.** Somebody of 1.50 m has about 37 cm from the ankle to the knee, and the cuff has to fit in between.

How well that predicts simulated walks is in [`python`](../../python/README.md#the-height-of-the-lidar-from-geometry).

## What this cannot tell

- **How loose the cuff is.** Both IMUs and the encoder are on the device. All three measure how the plate moves against the bar, and none how the
  leg moves in the cuff. That takes a sensor on the leg.
- **How the axis of the ankle runs in a real person.** It is not quite straight across, and moves a little.

## Measure these on the real device

All places, from the axis of the actuator. An IMU that sits 1 cm elsewhere changes little. The simulations tried the lidar with up to 2° of error in its
angle.
