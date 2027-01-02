# outrigger-firmware

Runs the [controller of the ankle device](../ankle) on a chip, with [Surf](https://github.com/ChanceCuddeback/Surf): what to read, when to begin, when to stop, and what both
legs tell each other. It has no `std`, no heap and no `unsafe`.

> **No real chip, sensor, motor or person was involved yet.** Nothing here is safe to wear. A device needs a way to cut the power of the motor that works without any
> software, and this is none.

There is one [`Device`] for each leg, on a chip of its own. A board brings the drivers, and the rest is here:

```text
 IMUs, encoder ──▶ ┐                    ┌──▶ torque ──▶ motor, guarded by the halt
 lidar ──────────▶ │                    │
 insole ─────────▶ ├──▶ Brain (control) ┼──▶ word ────▶ the other device
 thermistor ─────▶ │                    │
 button ─────────▶ │                    └──▶ status ──▶ light, screen, log
 the other device ▶┘
```

```rust,ignore
static DEVICE: Device<Fault> = Device::new();

launch!(spawner, acquire[imus: Imus] = Rider::new(Sampler::every(Duration::from_millis(2), imus), Pass, DEVICE.motion()));
launch!(spawner, control = DEVICE.control(Brain::new(Side::Right, &WEARER, SQUARE), Fault::OtherStopped));
launch!(spawner, drive[motor: Motor] = DEVICE.drive(motor, Fault::Silence));
// And the riders of the lidar, the link, the button, and `DEVICE.halt().supervise(..)` with the watchdog of the chip.
```

[`boards/emulated`](../../boards/emulated) is a whole program.

## When it begins

Somebody stands still on level ground and presses the button. Once all of this was fine for 1 s without a break, the motor gets its first command. After 10 s, the button has
to be pressed again. Until then, [`Status`] says what is [`Missing`].

| What has to be fine | Limit |
| --- | --- |
| All readings are numbers | |
| The person stands still | 0.15 rad/s, and 0.7 m/s² from gravity |
| The foot is flat and the shank upright, so no IMU is mounted the wrong way | 15° and 35° |
| The encoder fits to both IMUs | 6° |
| The lidar sees the floor | a picture in the last 0.25 s |
| The other device talks, and has not stopped | a word in the last 30 ms |

`square` is what the encoder reads with a right angle between foot and bar. Measure it once for each device. So the encoder has to keep its zero without power.

## When it stops

**It lets go and comes back by itself** if a reading makes no sense, if the sensors contradict each other, if there are no pictures, or if the other device is silent. The
controller does that, see [`outrigger::smooth`].

**It stops for good** if something trips the halt. Then only switching it off and on helps.

| What | How fast |
| --- | --- |
| No command for the motor, such as when the bus of the IMUs hangs | 20 ms. Until then, the motor goes on with the last torque |
| Anything of the board: a stop button, a fault of the motor's driver | at once |
| The other device has stopped | with the next word |
| A rider that hangs | as `supervise` is set |

One leg that pushes alone could make somebody fall, so a stop on one leg stops both. If the link is broken as well, the other one lets go softly within half a second.

## The link

Each device says 100 times per second how firmly its foot stands, what step it sees, how much its leg needs the lift, what its insole feels, and whether it has stopped. Those are
22 bytes with a checksum, see [`Word`]. Any link will do that is faster than 30 kbit/s. Words that are garbled, repeated, or from the same side get counted and do not count as heard.

## The insole only measures

`Status::felt` has the torque of the calf, for a log. It does not steer the motor, because simulated people fell more often with that, see [`python`](../../python/README.md#an-insole-that-feels-the-calf).

## How it is tested

- Both legs with all riders walk in simulated time, by a formula. Then a bus hangs, readings turn to NaN, the lidar goes dark, the link breaks, or somebody presses stop.
- With nothing broken, the motors get the same torque as from the controller alone, up to 5 % (RMS).
- One leg runs on an [emulated chip](../../boards/emulated).

## What does not work yet

- **There are no drivers:** not for the IMUs, the lidar, the encoder, the motor's `ODrive` or the link. That depends on the board, and there is none yet.
- **It does not test the motor** before it begins: whether it turns the right way, and whether it lets go. Nor does it notice if the motor does something else than it was told.
- **Nobody can switch off the help** without stopping for good.
- **Nothing is recorded.** Surf has a black box, but the controller cannot write down yet what it remembers, and without that a replay is not exact.
