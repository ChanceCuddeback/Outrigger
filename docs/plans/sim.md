# Plan: a simulated person in Rust

**Goal:** the crate [`sim`](../../sim), as decided in [the design](sim-design.md).
**How:** one shared base (done: `side.rs`, `world.rs`, the types in `reflex.rs` and `exo.rs`, the model, the recordings), then seven parts at the same
time, each in its own files, then everything together.

## Rules for every part

- The rules in [AGENTS.md](../../AGENTS.md). Plain, short English in docs and comments. Units and limits are stated. No `unsafe`.
- s, m, kg, rad, N, N·m. At the ankle, **toes up is a positive angle, and a positive torque of a motor or a muscle pushes the toes down.**
- Only touch the files of your part. If the base is wrong, say so and do not work around it silently.
- Test against something that is known to be true: a formula, a recording, MuJoCo. Break the code on purpose to see the test fail.
- Bad input (NaN, infinity, a time of 0) gives an error or nothing, and never a panic or a NaN that spreads.
- `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings`, `cargo test` pass.

## 1. Reflexes: `src/reflex.rs`, `tests/reflex.rs`

```rust
pub struct Gains { /* 51 numbers with names, in rad, already scaled */ }   // Clone, Copy, Debug, PartialEq
impl Gains { pub fn from_numbers(numbers: &[f64; 51]) -> Self }
pub struct Aim { pub leg: f64, pub knee: f64, pub ankle: f64 }             // rad, added to alpha_tgt, knee_sw_tgt, ankle_tgt. Default: 0
impl Reflexes {
    pub fn new(gains: PerSide<Gains>, swings_first: Side) -> Self;
    pub fn step(&mut self, senses: &Senses, aim: &PerSide<Aim>) -> Drive;
    pub fn gains(&self) -> &PerSide<Gains>;  pub fn gains_mut(&mut self) -> &mut PerSide<Gains>;
    pub fn swinging(&self, side: Side) -> bool;
}
```
Source: `ctrl_optim/ctrl/reflex/reflex_ctrl.py` with `delayed=False` (all buffers hold one value), 2D. Reference: `reflexes_*.csv`, to 1e-9.

## 2. Walker: `src/walker.rs`, `tests/walker.rs`

```rust
pub struct Numbers(pub [f64; 81]);  // 51 reflexes, 26 start, 4 unused spline. read(path), write(path), reflexes() -> [f64; 51]
pub struct Device { motor, cuff, foot, strongest, drag, delay, left }     // as in python/bench/walker.py. Default, Device::TUTORIAL
pub struct Settings { pub device: Device, pub slope: f64 /* rad, uphill */, pub muscles: Muscles, pub cuff: Option<Cuff> }
pub enum Muscles { MuJoCo, Own(Tendon) }
impl Walker {
    pub fn new(blueprint: &Blueprint, numbers: &Numbers, settings: &Settings) -> Result<Self, Error>;
    pub fn step(&mut self, exo: &mut impl Exo, seconds: f64) ...          // see the file
    pub fn walk(&mut self, exo: &mut impl Exo, seconds: f64) -> Result<Walk, Error>;
}
```
Source: `reflex_interface.py`, `python/bench/walker.py`. Reference: `states_*.csv`, `walks.csv`.

## 3. Muscles: `src/muscle.rs`, `tests/muscle.rs`

```rust
pub struct Shape { ... }  impl Shape { pub fn of(world: &World, muscle: Actuator) -> Result<Self, Error> }
pub enum Tendon { Stiff, Elastic { strain: f64 /* at the strongest pull */ } }
impl Fiber {
    pub fn new(shape: Shape, tendon: Tendon, length: f64, activation: f64) -> Self;
    pub fn step(&mut self, excitation: f64, length: f64, speed: f64, seconds: f64) -> f64;  // N, pulls with >= 0
    pub fn activation(&self) -> f64;  pub fn tendon_energy(&self) -> f64;
}
pub fn pullers(xml: &str) -> Result<String, Error>;   // the same model, where each muscle only pulls with ctrl = -force
```
With `Tendon::Stiff`, it is MuJoCo's muscle to 1e-9.

## 4. Flesh: `src/cuff.rs`, `tests/cuff.rs`

```rust
pub struct Cuff { slack, stiffness, stiffening, relaxation ..., rotor, drag }   // Default from python/course/person.py
impl Worn {
    pub fn new(cuff: Cuff, ankle: f64) -> Self;
    pub fn step(&mut self, motor: f64, ankle: f64, ankle_rate: f64, seconds: f64) -> f64;  // N·m that reach the ankle, toes down
    pub fn angle(&self) -> f64;   // of the motor, which is what its encoder reads. rad, toes up
}
```

## 5. Sensors and controllers: `src/sensors.rs`, `src/exo.rs`, `tests/sensors.rs`, `tests/exo.rs`

IMUs, insole, encoder and distance sensor of `python/bench/walker.py`, and `outrigger`'s controllers as `Exo`. Reference: `sensors_level.csv`,
`distances_level.csv`, `standing_level.csv`.

## 6. Ground: `src/ground.rs`, `tests/ground.rs`

```rust
impl Ground {
    pub fn level() / slope(angle) / stairs(up) / logs(seed) / ...
    pub fn height(&self, x: f64) -> f64;  pub fn angle(&self, x: f64) -> f64;  // 0 on stairs, rad on a slope
    pub fn put_into(&self, xml: &str) -> Result<String, Error>;                // instead of the plane `terrain`
}
```
Source: `python/course/terrain.py`.

## 7. Search and adaptation: `src/tune.rs`, `src/adapt.rs`, `tests/tune.rs`, `tests/adapt.rs`

```rust
impl Search { pub fn new(start: &[f64], spread: f64, seed: u64) -> Self; pub fn ask(&mut self) -> Vec<Vec<f64>>; pub fn tell(&mut self, costs: &[f64]); pub fn middle(&self) -> &[f64] }
pub fn in_parallel(tries: &[Vec<f64>], cost: impl Fn(&[f64]) -> f64 + Sync) -> Vec<f64>;
pub struct Stride { pub own: f64, pub helped: f64, pub weight: f64, pub seconds: f64 }   // peak torque of the calf and of the motor, in N·m
impl Adapting { pub fn new(rates: Rates, at_first: &PerSide<Gains>) -> Self; pub fn stride(&mut self, side: Side, stride: &Stride, gains: &mut Gains) }
```

## 8. Together

Programs `walk`, `tune` and `adapt`, walkers tuned for 3.17 and for elastic tendons, looking ahead on stairs, CI, README with what came out.
