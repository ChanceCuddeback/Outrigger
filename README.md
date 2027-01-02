# Outrigger

Control of exoskeletons in Rust: one library for several devices, from simulation to the chip.

It builds on a family of libraries:

- **[Skeg](https://github.com/ChanceCuddeback/Skeg)** has the math of control and estimation.
- **[Trimline](https://github.com/ChanceCuddeback/Trimline)** adds bodies in space and their sensors.
- **[Surf](https://github.com/ChanceCuddeback/Surf)** runs both on real hardware, and moves the data.

> **Status:** just started, and nothing here is safe to wear. It helps the ankles of a simulated person on level ground, slopes, stairs and
> over logs. No real
> sensor, motor or person was involved yet.

## What is in here

| Folder | What it is for |
| --- | --- |
| [`crates/outrigger`](crates/outrigger) | Gait events, the angle of the ankle, how much to push, and limits of the motor. For chips and computers |
| [`crates/ankle`](crates/ankle) | The ankle device: where the actuator and every sensor sit, in which frame, and all settings of its controller |
| [`crates/firmware`](crates/firmware) | The ankle device on a chip: reads, checks, stops, and talks to the other leg. No drivers yet |
| [`boards`](boards/emulated) | Programs for chips. So far, only an emulated one |
| [`python`](python) | The same code in Python, on two simulated persons: one in MyoAssist, and one who walks over slopes, stairs and logs |
| [`sim`](sim) | A simulated person with muscles and reflexes, all in Rust: tendons that stretch, a cuff on flesh, slopes and steps, and getting used to a motor |
| [`recordings`](recordings) | Runs that on recorded people, and says how good it is |
| [`tools`](tools) | Turns an open dataset of 22 people into plain files |
| [`docs/plans`](docs/plans) | What is being built now |

## Try it on a simulated person

See [`python`](python). The one with slopes, stairs and logs only needs MuJoCo, and the other one MyoAssist.

## Try it on recorded people

Get the dataset and convert it, as [`tools`](tools) says. Then:

```sh
cargo run --release --bin steps -- data
```

This prints how many heel strikes were found for each person, how far off they are, how soon they were noticed, and the error of the ankle's
angle.

New work goes to the `dev` branch through pull requests.

## License

Either of the [Apache License 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT), as you like. Parts of [`sim`](sim) come from MyoAssist and
its models, and are under the Apache License 2.0 alone. Its README says which.
