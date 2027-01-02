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
- **[`need`](../crates/outrigger/src/need.rs) gives none of the seven any lift.** It did down stairs when it looked at the whole swing, see below.
- `seeing` and `smooth` need a distance sensor, which the dataset does not have.

## Who gets a lift

Healthy people should get none. Down stairs they point the toes down late in the swing, to reach for the next stair. So `need` now only looks at the
early part, when healthy toes are up everywhere. This is the most that each person got on any ground. In the last three columns, the ankle seems to hang lower than it does,
as if the zero of the encoder were wrong:

| Person | Whole swing (before) | Early part | 3° off | 5° off | 7° off |
| --- | --- | --- | --- | --- | --- |
| AB06 | 0 % | 0 % | 0 % | 3 % | 25 % |
| AB07 | 20 % | 0 % | 0 % | 3 % | 24 % |
| AB08 | 39 % | 0 % | 0 % | 18 % | 53 % |
| AB11 | 32 % | 0 % | 0 % | 3 % | 23 % |
| AB12 | 98 % | 0 % | 12 % | 44 % | 79 % |
| AB17 | 0 % | 0 % | 0 % | 3 % | 23 % |
| AB25 | 99 % | 0 % | 0 % | 17 % | 51 % |

- The early part was chosen on these seven people, and nobody was left to check it on.
- **Which zero is right is not known.** The angle comes from the cameras here. While these people stand, it is 9 to 18° up. If standing were 0 instead, healthy people would get a lift
  on the floor, too, before and now.
- **Weak shins are only simulated**, by the people of `python/course`: three people on six grounds, and more walks on stairs and over logs. If the device does not know about the weak shin,
  each of them got at least as much lift as before. In the 24 walks on stairs and over logs, nobody fell, and 2 did before. That is too few to say that it is safer.
- An average that is slower by 0.03 s made healthy people safer from a wrong zero, but one weak shin got too little lift, and that person fell in 4 of 4 walks up stairs.
- Simulated healthy people get nothing down stairs now, instead of 30 to 74 %. Down a ramp they still get 42 to 70 %, instead of all of it: they point
  their toes down early there, and the recorded people do not.
