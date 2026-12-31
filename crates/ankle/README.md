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
| Cuff | slides on the bar | | | above the lidar, 300 for 1.63 to 1.75 m | |
| IMU on the cuff | fabric, front of the shin | 50 | -60 | as high as the cuff | Any. A short walk shows it |
| Strain gauges | bar | 0 | 0 | 70 and 150 | On the front and the back of the bar |
| Middle of the ankle | | 0 | -60 | 0 | |
| Lower side of the plate | plate | | | -80 | |
| IMU of the foot | plate | 60 | 0 | -60 | Its axes are x, y and z of the plate |
| IMU of the shank | bar | 0 | 5 | 190 | Its axes are x, y and z of the bar |
| Lidar | bar | 0 | 60 | 220 | The middle of its view points forward and 44° down. Its long side (55°) is the way of walking, its short one (42°) goes across |

Both IMUs have the same attitude, so they read the same while the ankle is at a right angle. Nobody has to walk first to find out how they sit.

The lidar does not use the inner 35 % of its view, because the foot and the actuator may be in it.

**The cuff slides, and only the IMU on its fabric moves with it.** The controller does not need that IMU, and does not need to know how high the cuff is.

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

## What the prototype measures

It has more sensors than the controller needs, to find out what matters. The controller works with the encoder, the two IMUs on the device and the lidar.

| What | How | Where |
| --- | --- | --- |
| Torque at the ankle, force on the leg | Two gauges on the bar: how the bending falls off upward ([`bar::Bar`](../outrigger/src/bar.rs)) | bar |
| How high the cuff sits | The same: torque divided by force | bar |
| How far the leg moves in the cuff | IMU on the fabric against the one on the bar ([`bar::Give`](../outrigger/src/bar.rs)) | cuff, bar |
| What the motor makes, and how warm it is | Current and temperature, from the motor's driver | motor |
| Friction and inertia of the motor | Torque at the gauges against the current | bar, motor |
| Sideways load and twist, from a cuff that sits crooked | Two more bridges on the bar. Only to look at, nothing uses them, and no simulation has them | bar |
| Angle of the ankle, how foot and shank move | Encoder, IMUs | axis, plate, bar |
| Floor below and ahead | Lidar | bar |

**What it still does not measure:** how hard the cuff presses on the skin, how much weight is on the foot, and what the muscles do. An insole would give the second one, and
[`insole`](../outrigger/src/insole.rs) can read it.

### The gauges

- **Four full bridges:** two for bending forward and backward, one for bending sideways, one for twist. An ADC with four channels that reads all at once, such as the
  [TI ADS131M04](https://www.ti.com/product/ads131m04) on SPI, does all of them.
- **How large the signal is.** With 25 N·m at the ankle and the cuff at 30 cm, the bar bends by 19 N·m at the lower gauge and 12.5 at the upper one. For an aluminum bar of 25 x 6 mm that is
  440 and 290 µm/m, or about 0.9 and 0.6 mV for each V of supply. The bar is a guess, so work that out again for the real one.
- **Calibrate** with a known weight on the bar at two heights. Then call `Bar::zero` each time before somebody puts the device on.
- **Weigh** the cuff and the bar above the upper gauge, and put that into `BAR_LOAD` and `CUFF_KG`. Without it, each swing looks like a push.

### The IMU on the cuff

- Sew it to the fabric at the front of the shin, where the skin is thin. The fabric follows both the leg and the bar, so it shows less movement than there is.
- It needs a cable that is long enough for the cuff to slide.

How well both work in the simulation is in [`sim`](../../sim/README.md#the-gauges-and-the-imu-on-the-cuff).

## What this cannot tell

- **How the axis of the ankle runs in a real person.** It is not quite straight across, and moves a little.

## Measure these on the real device

All places, from the axis of the actuator. An IMU that sits 1 cm elsewhere changes little. The simulations tried the lidar with up to 2° of error in its
angle.
