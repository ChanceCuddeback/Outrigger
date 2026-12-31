# outrigger-ankle

The ankle device: where everything sits on it, and its controller with all settings. The firmware, both simulations and the docs take their
numbers from [`src/lib.rs`](src/lib.rs). It has no `std`, no heap and no `unsafe`.

> **There is no device yet.** All places are guesses. Nothing here is safe to wear.

## The frame

The origin is on the axis of the actuator, in the middle of the actuator. The axis goes through the ankle, and the actuator sits outside of it.

- **x** points forward, **y** to the left of the wearer along the axis, **z** up along the bar.
- **Toes up** is a turn around **-y**. That is positive for the encoder and the torque.
- The bar and the plate each have such a frame. Both are the same when the encoder reads a right angle.

## Where things are

In mm from the origin. *Outward* is away from the other leg, so the left device is the mirror image of the right one.

| What | On | Forward | Outward | Up | How it is turned |
| --- | --- | --- | --- | --- | --- |
| Middle of the ankle | | 0 | -60 | 0 | |
| Lower side of the plate | plate | | | -80 | |
| IMU of the foot | plate | 60 | 0 | -60 | Its axes are x, y and z of the plate |
| IMU of the shank | bar | 0 | 5 | 260 | Its axes are x, y and z of the bar |
| Lidar | bar | 0 | 60 | 280 | The middle of its view points forward and 55° down. Its long side (55°) is the way of walking, its short one (42°) goes across |

Both IMUs have the same attitude, so they read the same while the ankle is at a right angle. Nobody has to walk first to find out how they sit.

The lidar does not use the inner 35 % of its view, because the foot and the actuator may be in it.

## Why the lidar is there

- **Outside of the bar,** it sees the floor beside the foot. In front of the shank, the own foot was in the way.
- **55° down, and not 90°.** Straight down shows the gap below the foot best, but never the first stair.
- **28 cm up.** From 20 cm with the same angle, it saw the first stair too late.

The numbers are in [`python`](../../python/README.md#the-lidar-on-the-side-looking-down).

## What this cannot tell

- **How loose the cuff is.** Both IMUs and the encoder are on the device. All three measure how the plate moves against the bar, and none how the
  leg moves in the cuff. That takes a sensor on the leg.
- **How the axis of the ankle runs in a real person.** It is not quite straight across, and moves a little.

## Measure these on the real device

All places, from the axis of the actuator. An IMU that sits 1 cm elsewhere changes little. The simulations tried the lidar with up to 2° of error in its
angle.
