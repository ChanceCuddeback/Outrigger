//! Finds out how hard a foot is to turn, while somebody walks, from a small test torque.
//!
//! The spring of the [`lift`](crate::swing) gets its stiffness from that number. So far, it comes from a table, but shoes and boots differ.
//!
//! # Why a test torque
//!
//! Newton says that torque = inertia · how fast the turning speeds up. So one could divide what the motor gives by what the gyroscope sees. But
//! the motor gets its torque from the same gyroscope, and there is a muscle that nobody measures. Then the division finds the controller, and not
//! the foot. So [`Feel`] adds a torque that jumps between plus and minus by chance. Nothing else on the leg knows about it, and whatever follows it
//! was caused by it. This is known as an *instrumental variable*:
//!
//! ```text
//! inertia = sum of (test · motor) / sum of (test · how fast the turning speeds up)
//! ```
//!
//! All three first go through the same filter, which leaves 8 to 40 Hz.
//!
//! # When it believes itself
//!
//! It checks itself with nothing but its own sensors. Before it learns from a swing, it foretells how the motor follows the test in that swing,
//! once with what it has learned so far and once with the table. A wrong value is always wrong to the same side: with a foot that is taken for too
//! light, the motor always does more than foretold. A right one is wrong to both sides, by chance. So it only believes the new value if
//!
//! - the value has become sure enough,
//! - what it foretold does not lean to one side,
//! - what the table foretold clearly does,
//! - and the value is within the limits of the settings.
//!
//! Then it stops the test. It gives up after 60 swings, and keeps the table. The size of the errors would be a bad judge: the turning is measured
//! together with whatever the muscle does, and that makes values that are too low look good. [`Feel::turns`] is the table until then, and later the careful end of what it found: a
//! foot that is taken for harder to turn than it is gets a spring that is too stiff, and begins to shake.
//!
//! # Is it worth it?
//!
//! **Not for the lift, so far.** In simulation, the board found the value and knew when to believe it, but nobody fell less with it. The lift hardly
//! cares: anything from the table to twice as much works about as well. It is of use to find out that a table is far too low, such as with
//! heavy boots. So nothing uses this unless you put it in.
//!
//! # What does not work
//!
//! - **It finds what the motor feels, and not the foot alone.** Friction, and a muscle that holds against the motor, look like a heavier foot. In
//!   the simulation with a motor that rubs, that was 1.5 times the foot. It cannot notice that itself.
//! - It takes 20 to 40 swings. Somebody may stumble before that.
//! - The wearer feels the test.
//! - It believes one value until [`Feel::new`]. If somebody puts on other shoes, begin again.

use trimline::{nalgebra::ComplexField, skeg::Elapsed};

/// What it may do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// How strong the test is, in N·m. With 0, it never tests, and never learns.
    pub size: f32,
    /// How hard the foot is to turn around the ankle by a table, with everything on it, in kg·m².
    pub table: f32,
    /// The value can only move between these two, in kg·m².
    pub least: f32,
    /// See `least`.
    pub most: f32,
    /// Where the chance begins. Give both legs different ones.
    pub seed: u32,
}

/// What it gets at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// How fast the foot turns, by its gyroscope, in rad/s. Toes up is positive. A constant error does not matter.
    pub rate: f32,
    /// What the motor gives, by its current, in N·m. As for the controller, toes down is positive. `None` if it does not say.
    pub motor: Option<f32>,
    /// How much the foot is on the floor, see [`Answer::hold`](crate::smooth::Answer::hold).
    pub hold: Option<f32>,
    /// How far the controller trusts its sensors, from 0 to 1.
    pub trust: f32,
}

/// What it has found so far.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Found {
    /// How hard the foot feels to turn, in kg·m². It is 0 before the third swing.
    pub turns: f32,
    /// How sure that is, as one standard deviation, in kg·m².
    pub unsure: f32,
    /// From how many swings.
    pub swings: u16,
    /// Whether it foretells the next swings, see the [module docs](self).
    pub believed: bool,
}

/// Tests one foot. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Feel {
    settings: Settings,
    dice: u32,
    /// The sign of the test, for how long it stays, in s, how strong the test is from 0 to 1, and what it gives, in N·m.
    sign: f32,
    left: f32,
    strength: f32,
    test: f32,
    /// For how long the foot has been in the air, in s.
    air: f32,
    /// For test, motor and rate.
    filters: [Band; 3],
    /// What this swing gave: all but the last moments, and the last moments. How long the last ones already are, in s.
    swing: [Pair; 3],
    block: f32,
    lasted: f32,
    whole: Sums,
    checks: Checks,
    believed: Option<(f32, f32)>,
}

/// How much the motor and the turning followed the test, in one swing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Pair {
    motor: f32,
    turning: f32,
}

/// Sums over all swings.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Sums {
    swings: u16,
    motor: f32,
    turning: f32,
    squares: [f32; 3],
}

/// How well it foretold.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Checks {
    swings: u16,
    /// The sum of the errors with its own value, and the sum of their squares. The same with the table.
    own: [f32; 2],
    table: [f32; 2],
}

/// Leaves what changes 8 to 40 times per second.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Band {
    low: [f32; 2],
    slow: [f32; 2],
    out: f32,
}

/// How long the sign of the test stays at least, in s, and how fast the test follows it.
const STAYS: f32 = 0.016;
const FOLLOWS: f32 = 0.003;
/// How long the test takes to begin and to end, in s.
const BEGINS: f32 = 0.04;
const ENDS: f32 = 0.02;
/// It learns from this time after the lift-off on, in s, and up to 1 to 2 times this before the landing, because the landing shakes the foot.
const SETTLES: f32 = 0.06;
const BEFORE: f32 = 0.03;
/// A shorter swing does not count, in s.
const SHORTEST: f32 = 0.1;
/// Up to this hold, the foot is in the air, and from this trust on, it may be tested.
const AIR: f32 = 0.1;
const TRUSTS: f32 = 0.9;
/// The filter, in s: 40 Hz and 8 Hz.
const FAST: f32 = 0.004;
const SLOW: f32 = 0.02;
/// It begins to foretell after so many swings, and needs that many checks at least. After so many swings in all, it gives up.
const FIRST: u16 = 5;
const CHECKED: u16 = 8;
const LAST: u16 = 60;
/// The value has to be this sure, as a share of itself.
const SURE: f32 = 0.12;
/// So many standard deviations may its own errors lean to one side, and must those of the table.
const LEANS: f32 = 2.0;
const WRONG: f32 = 3.0;
/// How much of the older errors is left after each swing, so that the first guesses do not count for ever.
const KEEPS: f32 = 0.95;

impl Band {
    /// Gives the filtered value in the middle between this moment and the last one, and how fast it changes.
    fn step(&mut self, value: f32, seconds: f32) -> (f32, f32) {
        let (fast, slow) = (seconds / (seconds + FAST), seconds / (seconds + SLOW));
        self.low[0] += (value - self.low[0]) * fast;
        self.low[1] += (self.low[0] - self.low[1]) * fast;
        self.slow[0] += (self.low[1] - self.slow[0]) * slow;
        let once = self.low[1] - self.slow[0];
        self.slow[1] += (once - self.slow[1]) * slow;
        let (last, out) = (self.out, once - self.slow[1]);
        self.out = out;
        (last.midpoint(out), (out - last) / seconds)
    }
}

impl Pair {
    fn add(&mut self, other: Self) {
        self.motor += other.motor;
        self.turning += other.turning;
    }
}

impl Sums {
    fn add(&mut self, swing: Pair) {
        self.swings += 1;
        self.motor += swing.motor;
        self.turning += swing.turning;
        for (sum, square) in self.squares.iter_mut().zip([
            swing.motor * swing.motor,
            swing.motor * swing.turning,
            swing.turning * swing.turning,
        ]) {
            *sum += square;
        }
    }

    /// The inertia and one standard deviation of it, in kg·m². `None` with fewer than 3 swings, or if the foot does not follow the test.
    fn value(&self) -> Option<(f32, f32)> {
        if self.swings < 3 || self.turning <= 0.0 {
            return None;
        }
        let (value, count) = (self.motor / self.turning, f32::from(self.swings));
        let [motors, both, turnings] = self.squares;
        let missed = (motors - 2.0 * value * both + value * value * turnings).max(0.0);
        let unsure = ComplexField::sqrt(missed * count / (count - 1.0)) / self.turning;
        (value.is_finite() && unsure.is_finite()).then_some((value, unsure))
    }
}

impl Checks {
    /// `spread` is by how much the errors with the own value are larger, because that value is not sure itself.
    fn add(&mut self, swing: Pair, value: f32, spread: f32, table: f32) {
        self.swings += 1;
        let own = (swing.motor - value * swing.turning) / spread;
        let other = swing.motor - table * swing.turning;
        for ([sum, squares], error) in [(&mut self.own, own), (&mut self.table, other)] {
            *sum = KEEPS * *sum + error;
            *squares = KEEPS * KEEPS * *squares + error * error;
        }
    }

    /// Whether its own errors go both ways, and those of the table do not.
    fn pass(&self) -> bool {
        // By how many standard deviations they lean.
        let leans = |[sum, squares]: [f32; 2]| sum.abs() / ComplexField::sqrt(squares);
        self.swings >= CHECKED && leans(self.own) <= LEANS && leans(self.table) >= WRONG
    }
}

impl Feel {
    /// With settings that make no sense, it never tests, and `turns` stays the table.
    #[must_use]
    pub fn new(settings: Settings) -> Self {
        let Settings {
            size, least, most, ..
        } = settings;
        let sane = [size, least, most]
            .iter()
            .all(|number| number.is_finite() && *number >= 0.0);
        Self {
            settings: Settings {
                size: if sane { size } else { 0.0 },
                ..settings
            },
            // 0 would stay 0 for ever.
            dice: settings.seed.wrapping_mul(0x9E37_79B9) | 1,
            sign: 1.0,
            left: 0.0,
            strength: 0.0,
            test: 0.0,
            air: 0.0,
            filters: [Band::default(); 3],
            swing: [Pair::default(); 3],
            block: 0.0,
            lasted: 0.0,
            whole: Sums::default(),
            checks: Checks::default(),
            believed: None,
        }
    }

    /// What it has found so far.
    #[must_use]
    pub fn found(&self) -> Found {
        let (turns, unsure) = self
            .believed
            .or_else(|| self.whole.value())
            .unwrap_or((0.0, f32::INFINITY));
        Found {
            turns,
            unsure,
            swings: self.whole.swings,
            believed: self.believed.is_some(),
        }
    }

    /// The number to use, in kg·m²: the table, or the careful end of what it found, if it believes that.
    #[must_use]
    pub fn turns(&self) -> f32 {
        self.believed
            .map_or(self.settings.table, |(value, unsure)| {
                (value - unsure).max(self.settings.least)
            })
    }

    /// Uses one reading. Gives the torque to add to that of the motor, in N·m, toes down positive. It is 0 on the floor.
    ///
    /// `None` only if the time makes no sense, such as NaN. Then nothing is remembered.
    pub fn step(&mut self, reading: &Reading, time: Elapsed<f32>) -> Option<f32> {
        if !time.is_valid() {
            return None;
        }
        let seconds = time.since_last;
        let known = reading.rate.is_finite()
            && reading.trust >= TRUSTS
            && reading.hold.is_some_and(|hold| hold <= AIR);
        // This also ends a swing with a bad reading, without its last moments. If it was too short, it does not count.
        if !known {
            let good = reading.rate.is_finite() && reading.hold.is_some();
            self.land(good);
        }
        let done = self.believed.is_some() || self.whole.swings >= LAST;
        self.air = if known { self.air + seconds } else { 0.0 };
        self.strength = if known && !done {
            (self.strength + seconds / BEGINS).min(1.0)
        } else {
            (self.strength - seconds / ENDS).max(0.0)
        };

        let motor = reading.motor.filter(ComplexField::is_finite);
        if known {
            let [test, gives, rate] = &mut self.filters;
            // Toes up is positive in here.
            let (test, _) = test.step(-self.test, seconds);
            let (gives, _) = gives.step(-motor.unwrap_or(0.0), seconds);
            let (_, turning) = rate.step(reading.rate, seconds);
            if self.air > SETTLES && motor.is_some() && !done {
                self.learn(
                    Pair {
                        motor: test * gives * seconds,
                        turning: test * turning * seconds,
                    },
                    seconds,
                );
            }
        } else {
            self.filters = [Band::default(); 3];
            // It begins at the rate that the foot has, so that the filter does not ring.
            if reading.rate.is_finite() {
                self.filters[2].low = [reading.rate; 2];
                self.filters[2].slow[0] = reading.rate;
            }
        }

        self.left -= seconds;
        if self.left <= 0.0 {
            self.left = STAYS;
            // Xorshift, by Marsaglia.
            self.dice ^= self.dice << 13;
            self.dice ^= self.dice >> 17;
            self.dice ^= self.dice << 5;
            self.sign = if self.dice & 0x1_0000 == 0 { 1.0 } else { -1.0 };
        }
        let wanted = self.sign * self.strength * self.settings.size;
        self.test += (wanted - self.test) * seconds / (seconds + FOLLOWS);
        if self.strength == 0.0 {
            self.test = 0.0;
        }
        Some(self.test)
    }

    /// Adds a moment of a swing. The last moments wait, because they are only good if no landing follows.
    fn learn(&mut self, moment: Pair, seconds: f32) {
        self.swing[2].add(moment);
        self.block += seconds;
        self.lasted += seconds;
        if self.block >= BEFORE {
            let [sum, waits, last] = self.swing;
            self.swing = [sum, last, Pair::default()];
            self.swing[0].add(waits);
            self.block = 0.0;
        }
    }

    /// The foot is on the floor again. First it checks what it knew before, and then it learns.
    fn land(&mut self, good: bool) {
        let ([swing, ..], lasted) = (self.swing, self.lasted);
        (self.swing, self.lasted, self.block) = ([Pair::default(); 3], 0.0, 0.0);
        if !good || lasted < SHORTEST || self.believed.is_some() {
            return;
        }
        if let Some((value, _)) = self.whole.value().filter(|_| self.whole.swings >= FIRST) {
            let part = swing.turning / self.whole.turning;
            let spread = ComplexField::sqrt(1.0 + part * part * f32::from(self.whole.swings));
            self.checks.add(swing, value, spread, self.settings.table);
        }
        self.whole.add(swing);
        self.believed = self.whole.value().filter(|(value, unsure)| {
            self.checks.pass()
                && *unsure <= SURE * value
                && (self.settings.least..=self.settings.most).contains(value)
        });
    }
}
