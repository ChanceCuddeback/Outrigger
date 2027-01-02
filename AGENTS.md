# Working on this repository

Control of exoskeletons in Rust, for several devices. It builds on [Skeg](https://github.com/ChanceCuddeback/Skeg),
[Trimline](https://github.com/ChanceCuddeback/Trimline) and [Surf](https://github.com/ChanceCuddeback/Surf).

## Where things belong

- **`crates/outrigger`** knows about legs and steps: gait events, controllers, limits. It is `no_std`, and has no heap and no `unsafe`.
- **`crates/firmware`** runs the ankle device on a chip with Surf: when to begin, when to stop, and what both legs tell each other. Drivers go to the
  board that needs them, in **`boards`**. Each board is a workspace of its own.
- **`recordings`** runs it on recorded people, on a computer. **`tools`** turns the dataset into plain files.
- **`python`** makes the controllers a Python module, and puts them on a simulated person in MyoAssist. MyoAssist itself never gets changed.
- **`sim`** has a simulated person with muscles and reflexes, in Rust, on MuJoCo. It is a workspace of its own, because nothing that runs on a chip may link to MuJoCo.
- **Math that fits any system goes into Skeg**, bodies in space and their sensors into Trimline, moving data into Surf.
- **Numbers of a particular device** stay out of the library. Those of the ankle device, such as where each sensor sits, are in **`crates/ankle`** and
  nowhere else.

## Rules

- What runs on the device only sees the past. Only what the lab measured may look ahead.
- Units: s, rad, rad/s, m/s², N·m. Toes up is positive.
- Bad input, such as NaN, gives `None`, and nothing is remembered.
- Comments and docs are in plain, short English for people who are new to the topic. State units, limits and what does not work.
- Test against something that is known to be true, not against what the code happens to return. Break the code on purpose to see the test fail.
- Recorded data names its source and its license. Data that must not be changed, or has no license, does not get in here.
- Nothing here is safe to wear just because the tests pass.

## Checks

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace --all-features
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --all-features --no-deps
cargo build --release -p outrigger -p outrigger-ankle -p outrigger-firmware --target thumbv7em-none-eabihf
cd boards/emulated && cargo run --locked --release --target thumbv7em-none-eabihf   # needs QEMU, see its README.md
python -m unittest discover tools
cd python && maturin develop --release && python -m unittest test_module test_course test_checks
cd sim && cargo clippy --locked --all-targets -- -D warnings && cargo test --locked --release   # needs MuJoCo, see sim/README.md
```

## Branches

Work on a branch of its own and open a pull request into `dev`. `main` only gets what has proven itself on `dev`. Nobody pushes to either of
them directly.
