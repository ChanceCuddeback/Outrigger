# Recorded people

Runs [`outrigger`](../crates/outrigger) on recordings of people. [`tools`](../tools) says where they come from, what is wrong in them, and how to convert them.

```sh
cargo run --release --bin steps -- data
cargo run --release --bin doing -- data/AB06
```

## Results

Healthy people only. That says nothing about people with drop foot. A landing counts as found within 100 ms. The reference is the force plate, and where
there is none, the heel strike of the lab. Down stairs, only steps on a plate count, see [`tools`](../tools).

`Steps` was made on AB06, 07, 08 and 11. Nothing was ever tuned on **AB12, 17 and 25.** They were tried twice: one rule was added in between, because of
a simulated person. Before it, 23 steps were made up down stairs:

| Doing | Landings | Found, gyroscopes alone | Made up | Found, with [`feel`](../crates/outrigger/src/steps.rs) | Made up |
| --- | --- | --- | --- | --- | --- |
| Treadmill, two of them | 1251 | 1251 | 8 | 1249 | 7 |
| On the floor | 739 | 737 | 14 | 739 | 11 |
| Up a ramp | 740 | 738 | 20 | 739 | 19 |
| Down a ramp | 746 | 689 | 126 | 743 | 82 |
| Up stairs | 389 | 336 | 55 | 371 | 39 |
| **Down stairs** | 210 | **87** | **124** | **201** | **14** |

The four people that it was made on:

| Doing | Landings | Found, gyroscopes alone | Made up | Found, with `feel` | Made up |
| --- | --- | --- | --- | --- | --- |
| Treadmill | 2488 | 2481 | 10 | 2483 | 8 |
| On the floor | 969 | 958 | 16 | 959 | 13 |
| Up a ramp | 939 | 905 | 46 | 935 | 12 |
| Down a ramp | 889 | 767 | 140 | 879 | 30 |
| Up stairs | 499 | 400 | 113 | 484 | 28 |
| **Down stairs** | 213 | **118** | **122** | **202** | **23** |

- Most of the steps that are still made up down ramps and up stairs are from AB12.
- The accelerometer of AB11 feels no jolts on the treadmill and the floor, so there `Steps` guesses as before.
- The angle of the ankle is off by 5.4° (RMS) for AB06 on the treadmill, after the average is taken away. The goal was 5°.
- **[`need`](../crates/outrigger/src/need.rs) gives healthy people a lift down stairs**: up to 98 % for AB12, 96 % for AB25, 37 % for AB08, and nothing for AB06 and 17. They point their
  toes down on purpose there, and it cannot tell that from toes that hang. Its angle comes from the cameras here, and from the encoder on the device.
- `seeing` and `smooth` need a distance sensor, which the dataset does not have.
