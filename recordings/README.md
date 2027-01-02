# Recorded people

Runs [`outrigger`](../crates/outrigger) on recordings of people. [`tools`](../tools) says where they come from, what is wrong in them, and how to convert them.

```sh
cargo run --release --bin steps -- data
cargo run --release --bin doing -- data/AB06
```

## Results

**One healthy person, AB06,** 105 trials. That says little about other people, and nothing about people with drop foot.

| | Goal | Treadmill, 0.55 to 2.05 m/s |
| --- | --- | --- |
| Heel strikes found within 100 ms | | 540 of 541, none made up |
| How far off | 15 to 29 ms is what good methods have that may look ahead | 11 ms, and 28 ms below 0.8 m/s |
| Angle of the ankle, RMS without the average | 5° | 5.4° |

| Doing | Steps of the lab | Found | Made up |
| --- | --- | --- | --- |
| Standing, 86 s | 0 | 0 | 0 |
| Walking on the floor, with turns, starts and stops | 205 | 205 | 3 |
| Up a ramp, with the way there and back | 189 | 188 | 1 |
| Down a ramp, with the way there and back | 174 | 164 | 9 |
| Up stairs, with the way there and back | 146 | 128 | 18 |
| **Down stairs**, with the way there and back | 126 | **37** | **88** |

- **Down stairs, steps come about 0.2 s too early.** The toes land first, and point down before that. A step that is too early counts as missed and as made up.
  `Assist` and `Shaping` use these steps, and `Smooth` does not.
- **[`need`](../crates/outrigger/src/need.rs) never gives this person any lift**, which is right. In the swing, the ankle is at 7° up or more on average, and the lift
  begins at 4° down. Its angle comes from the cameras here, and from the encoder on the device.
- `seeing` and `smooth` need a distance sensor, which the dataset does not have.
- The settings of `Steps` were not changed for this.
