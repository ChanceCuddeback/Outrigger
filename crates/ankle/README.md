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
| IMU on the cuff | fabric, front of the shin | 50 | -82 | as high as the cuff | Any. A short walk shows it |
| Middle of the ankle | | 0 | -82 | 0 | |
| Force and torque sensor | between actuator and bar | 0 | -27 | 0 | Its middle axis is y |
| Lower side of the plate | plate | | | -80 | |
| IMU of the foot | plate | 60 | -22 | -60 | Its axes are x, y and z of the plate |
| IMU of the shank | bar | 0 | -32 | 190 | Its axes are x, y and z of the bar |
| Lidar | bar | 0 | 38 | 220 | The middle of its view points forward and 44° down. Its long side (55°) is the way of walking, its short one (42°) goes across |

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
| Torque at the ankle, force on the leg | Force and torque sensor ([`bar::Bar`](../outrigger/src/bar.rs)) | joint |
| How high the cuff sits | The same: torque divided by force | joint |
| Sideways load and twist, from a cuff that sits crooked | The other four axes of that sensor. Only to look at | joint |
| How far the leg moves in the cuff | IMU on the fabric against the one on the bar ([`bar::Give`](../outrigger/src/bar.rs)) | cuff, bar |
| What the motor makes, and how warm it is | Current and temperature, from the motor's driver | motor |
| Friction and inertia of the motor | Torque of the sensor against the current | joint, motor |
| Angle of the ankle, how foot and shank move | Encoder, IMUs | axis, plate, bar |
| Whether the encoder or an IMU has slipped, from 6° on | Both IMUs, by the push at the joint ([`joint`](../outrigger/src/joint.rs)) | plate, bar |
| Floor below and ahead | Lidar | bar |

**What it still does not measure:** how hard the cuff presses on the skin, how much weight is on the foot, and what the muscles do.

### The motor

`MOTOR` is the CubeMars AK80-8 in numbers, for the model in [`outrigger::motor`](../outrigger/src/motor.rs). All three simulators use it. **Nobody has measured ours yet.**

| What | Number | From |
| --- | --- | --- |
| Gears, torque for each A, largest current, resistance | 8:1, 0.199 N·m/A, 21 A, 0.43 Ω | [Datasheet](https://www.cubemars.com/product/ak80-8-kv60-robotic-actuator.html) |
| Inertia of the rotor at the ankle | 0.0079 kg·m², about 60 % of what foot, shoe and plate have | Datasheet. An older one says half of that |
| Friction | 0.75 N·m, and 8.8 % of the torque | Datasheet, and a test of its sister AK80-9 ([Nesler and others 2022](https://pmc.ncbi.nlm.nih.gov/articles/PMC9427014)) |
| How fast a new torque comes | 10 ms from 10 to 90 % | The sister with another driver ([Zhao and others 2024](https://pmc.ncbi.nlm.nih.gov/articles/PMC11548846/)) |
| Heat | winding 17 s, housing 17 minutes | A motor of the same kind, from the code of the [Open Source Leg](https://github.com/neurobionics/opensourceleg) |

How warm it gets after 3 hours without a break and **without** the rule below, with 15 % of the push and the lift (walks of `python/course`). The Open Source Leg stops at 110 °C in the winding and 80 °C
at the housing.

| Ground | Person | Torque (root mean square) | Winding, housing at 25 °C | At 40 °C |
| --- | --- | --- | --- | --- |
| Level | 62 kg, 1.63 m | 4.5 N·m | 37, 33 °C | 53, 48 °C |
| Stairs up | 62 kg, drop foot | 6.3 N·m | 49, 41 °C | 66, 57 °C |
| Level | 78 kg, 1.75 m | 5.9 N·m | 46, 39 °C | 63, 55 °C |
| Stairs up | 78 kg | 7.7 N·m | 64, 51 °C | 82, 67 °C |
| Level | 92 kg, 1.86 m, drop foot | 7.6 N·m | 64, 51 °C | 81, 67 °C |
| Stairs up | 92 kg, drop foot | 9.8 N·m | 98, 73 °C | **118, 91 °C** |
| What `LIMITS` allow at most | | 10 N·m | 99, 73 °C | **119, 91 °C** |

- **The housing gets too hot to touch.** It needs a cover with air under it, and some distance to the leg. A tight cover makes the motor warmer.
- **Measure on a bench:** hold 5 N·m for an hour and write down the temperature of the winding (from its sensor or its resistance) and of the housing. That gives all four numbers of `Heat`. The
  sensor at the joint gives the rest, see [`measure`](../../sim/README.md#the-sensor-at-the-joint-and-the-imu-on-the-cuff).

### It pushes less before it gets too hot

The controller knows how warm the winding is, and lowers the push in time ([`outrigger::warmth`](../outrigger/src/warmth.rs)). Its limits are in `COOLING`: 110 °C for the winding and 80 °C for the housing. Nothing
changes as long as the motor is cool.

- **Connect the thermistor.** The AK80-8 [has one](https://aifitlab.com/products/cubemars-ak80-8-motor) (NTC MF51B 103F3950), and the ODrive Pro [can read it](https://docs.odriverobotics.com/v/latest/manual/hardware-config.html). Give it to
  `smooth_mut().feel_warmth(celsius)` about once per second. Without it, the board goes by the torque alone, and is more careful.
- **Keep the limit of the ODrive as a second one,** such as from 120 to 130 °C. It cuts the current of push and lift alike, so it should never be the first. It reads the same thermistor, so it does not help if that has come off.
- **Show `smooth().shares()` to the person.** If the first number falls below 1, it is time for a break.

92 kg, drop foot, 3 hours of stairs up without a break, with the recorded torques:

| Air | Without it: winding, housing | With it | Least push |
| --- | --- | --- | --- |
| 25 °C | 101, 73 °C | 101, 73 °C | all of it |
| 40 °C | 121, 91 °C | 106, 82 °C | 86 %, and below 95 % after 26 minutes |
| 45 °C | 127, 97 °C | 106, 84 °C | 83 %, and below 95 % after 19 minutes |

For 78 kg, healthy, and for 62 kg with drop foot, it never had to do anything on the same stairs, even at 45 °C.

### The force and torque sensor

**SRI M3535E, between the output flange of the actuator and the bar.** It measures [30 N·m around its middle axis, 22 N·m around the others, and 200 to 300 N](https://ksensors.co.kr/?p=309114), and
weighs 110 g with a diameter of 58 mm. The output flange faces the leg. The body of the actuator is screwed to the plate.

| Choice | Torque | Mass | Why, or why not |
| --- | --- | --- | --- |
| **SRI M3535E, 6 axes** | 30 N·m | 110 g | More than the 25 N·m of the motor. Shows force and twist, too |
| [ATI Mini45](https://www.ati-ia.com/Products/ft/ft_models.aspx?id=Mini45), 6 axes | 20 N·m | 92 g | Too weak for the strongest motor torque |
| [AIDIN ATSB50](https://www.knoxlabs.com/products/aidin-atsb-joint-torque-sensors), torque only | 50 N·m | 120 g | Has CAN and needs no amplifier. But it shows no force, so neither the height of the cuff nor a crooked one |
| Strain gauges on the bar | made to fit | some g | About as good, but each one has to be glued and calibrated by hand |

- **It has room.** At 25 N·m and with the cuff at 27 cm, the cuff pushes with 93 N and twists the sensor with 5 N·m.
- **Why on the side of the leg:** there, it is 56 mm from the middle of the leg. On the outer side of the actuator it would be 91 mm, and get twisted 1.6 times as hard.
- **Why not at the cuff:** a second one there would show the same again. The bar is stiff, so all that the cuff does arrives at the joint.
- **It needs an amplifier** for six bridges, such as an ADC with six channels that reads all at once.
- **Calibrate it on the device,** with known weights on the bar. One axis leaks into the others by up to 3 % of the range, which are 0.9 N·m. Then call `Bar::zero` each time before somebody puts
  the device on.
- **Weigh** the cuff and the bar with all that is on it, and put that into `BAR_LOAD` and `CUFF_KG`. Without it, each swing looks like a push.
- **Look at the jolts on a bench first.** A jolt of 20 g on 0.5 kg in 24 cm makes 24 N·m. In the simulation, the jolts at the heel are beyond the range for about 1 % of the time. That is too much,
  because the bar has no weight there, but nobody has measured it.
- **Not known yet:** price, power, how long it takes to get one, and whether it is 7.5 or 9.5 mm thick (its catalogs disagree). The bolts of actuator and sensor need an adapter.

### The IMU on the cuff

- Sew it to the fabric at the front of the shin, where the skin is thin. The fabric follows both the leg and the bar, so it shows less movement than there is.
- It needs a cable that is long enough for the cuff to slide.

How well both work in the simulation is in [`sim`](../../sim/README.md#the-sensor-at-the-joint-and-the-imu-on-the-cuff).

## What this cannot tell

- **How the axis of the ankle runs in a real person.** It is not quite straight across, and moves a little.

## Measure these on the real device

All places, from the axis of the actuator. An IMU that sits 1 cm elsewhere changes little. The simulations tried the lidar with up to 2° of error in its
angle.
