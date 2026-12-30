//! Tunes one number of the [lift](crate::swing) while somebody walks, from the sensors of the device alone.
//!
//! Some numbers of a controller have no true value. How quickly the toes come back up is one of them: quicker keeps them further from the floor,
//! and slower is gentler and keeps the motor cooler. Which one is better is a matter of taste, so somebody has to say it first, as a [`Price`].
//!
//! 1. A [`Meter`] looks at each step, and says how close the toes came to the floor, how fast the ball came down, and how hard the motor worked.
//! 2. [`Prefer`] **tries** some values close to each other. It believes that values next to each other cost about the same, and that the ground
//!    changes over time (a Gaussian process on a grid, with a level that drifts). So a few steps with each value are enough.
//! 3. Then it **proves** the best one: old and new in turns, A B B A, six times, on new steps. Only if the new value was cheaper beyond
//!    [reasonable doubt](Prefer::sure) does it stay. Otherwise, everything is as before.
//!
//! Put the new value in with [`set_lift`](crate::smooth::Smooth::set_lift) as soon as [`Prefer::step`] gives it. The foot has just landed then.
//!
//! # Safety
//!
//! - It never leaves the range that you give it, and changes the value by at most a quarter of the range from one step to the next.
//! - If the toes come too close, or a step costs far more than usual, it goes back at once, and never that far again.
//! - While the controller does not trust its sensors, it uses the old value and learns nothing.
//! - A step that does not count for some reason, such as a stop, is left out.
//!
//! # Leave it off for now
//!
//! In simulation, this works as it should, and is not worth it. Bringing the toes back more slowly than in 0.15 s is gentler on level ground, and
//! makes people with drop foot fall on stairs. The sensors do not see that coming, so the range must not go there. Within 0.12 to 0.15 s, it
//! only finds something better uphill, and that is 2 to 4 % of the price. It takes about 220 strides, so 4 minutes on the same ground.
//!
//! # What does not work
//!
//! - The best value for one ground is not that for another one. It does not know which ground it is on.
//! - **It only finds what the price asks for.** It cannot feel if the person likes it.
//! - **It must not tune the push-off.** None of the sensors shows how much that helps the person.
//! - The distance sensor looks straight down beside the ball. It does not see the edge of the next stair, and there the toes catch first.
//! - If somebody walks from level ground onto stairs for good while it proves, the steps before and after do not compare. A B B A takes out a
//!   slow change, but not a sudden one.

use trimline::{
    nalgebra::{ComplexField, Vector3},
    skeg::Elapsed,
};

/// What is dear about a step. Each of these is a wish and not a fact.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Price {
    /// For each m/s that the ball of the foot comes down with.
    pub slap: f32,
    /// For each (N·m)²·s that the motor lifts with, which is what warms it up.
    pub warmth: f32,
    /// For each m that the toes come closer to the floor than `clear`.
    pub close: f32,
    /// In m.
    pub clear: f32,
}

/// One step of one leg, from one landing to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stride {
    /// How far the ball was from the floor when it was closest, in the middle of the swing, in m.
    pub toes: f32,
    /// How fast the ball came down when it hit the floor, in m/s, because the foot turned. That is the slap.
    pub slap: f32,
    /// The square of the torque that lifted, over the whole step, in (N·m)²·s.
    pub warmth: f32,
    /// The least [trust](crate::smooth::Answer::trust) in the swing, from 0 to 1.
    pub trust: f32,
}

impl Stride {
    /// What this step costs.
    #[must_use]
    pub fn cost(&self, price: &Price) -> f32 {
        price.slap * self.slap
            + price.warmth * self.warmth
            + price.close * (price.clear - self.toes).max(0.0)
    }
}

/// What the device has at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// The gyroscope on the foot, in rad/s.
    pub gyro: Vector3<f32>,
    /// The accelerometer next to it, in m/s².
    pub accel: Vector3<f32>,
    /// The distance sensor, in m. `None` if it sees nothing.
    pub distance: Option<f32>,
    /// What the controller answered, see [`Answer`](crate::smooth::Answer).
    pub hold: Option<f32>,
    /// The same.
    pub trust: f32,
    /// The torque of the motor, in N·m. Negative lifts the toes.
    pub torque: f32,
}

/// Looks at the steps of one leg.
#[derive(Clone, Copy, Debug)]
pub struct Meter {
    /// Around this axis of its IMU, the toes go up, as in [`Hinge`](crate::ankle::Hinge).
    on_foot: Vector3<f32>,
    /// How far the ball is in front of the heel, in m.
    long: f32,
    /// What the distance sensor reads on the floor, in m, on average.
    floor: Option<f32>,
    /// For each 10 ms of this swing: how far the ball is from the floor, in m.
    swing: [f32; LONGEST],
    /// The last moments: how hard the accelerometer was hit, in m/s², and how fast the toes went down, in rad/s.
    last: [(f32, f32); LAST],
    /// The place of the newest one, and its time in s.
    newest: usize,
    age: f32,
    /// For how long the foot has been on the floor, in s.
    lies: f32,
    /// For how long the foot has been in the air, in s.
    air: f32,
    warmth: f32,
    trust: f32,
    /// If the last landing was seen, so that the whole step is known.
    whole: bool,
}

/// A swing longer than this many times 10 ms does not count. The foot rests somewhere, or the person stands.
const LONGEST: usize = 100;
const BIN: f32 = 0.01;
/// A shorter time in the air than this is no swing, in s.
const SHORTEST: f32 = 0.15;
/// The foot is in the air if it holds less than the first, and has landed with more than the second.
const HOLDS: (f32, f32) = (0.1, 0.5);
/// The middle of the swing. Before and after it, the ball is close to the floor anyway.
const MIDDLE: (f32, f32) = (0.25, 0.8);
/// The ball hits the floor within the last 50 ms before the foot counts as landed, or up to 30 ms after that, because the distance sensor is
/// late. The heel lands about 100 ms earlier, and must not count.
const AFTER: f32 = 0.03;
const LAST: usize = 20;
/// The last moments are kept for each 4 ms.
const MOMENT: f32 = 0.004;
/// The speed of the slap is the fastest within so many moments up to the hit.
const UP_TO: usize = 4;
/// How long it takes the average of the floor, in s.
const FLOOR: f32 = 0.5;

impl Meter {
    /// `on_foot` is the axis of the IMU on the foot around which the toes go up, and `long` how far the ball is in front of the heel, in m.
    #[must_use]
    pub const fn new(on_foot: Vector3<f32>, long: f32) -> Self {
        Self {
            on_foot,
            long,
            floor: None,
            swing: [f32::NAN; LONGEST],
            last: [(0.0, 0.0); LAST],
            newest: 0,
            age: 0.0,
            lies: 0.0,
            air: 0.0,
            warmth: 0.0,
            trust: 1.0,
            whole: false,
        }
    }

    /// Uses one reading. Gives a stride at the moment when the foot has landed, if all of it was seen.
    pub fn step(&mut self, reading: &Reading, time: Elapsed<f32>) -> Option<Stride> {
        let Reading {
            gyro,
            accel,
            distance,
            hold,
            trust,
            torque,
        } = *reading;
        let (rate, hit) = (self.on_foot.dot(&gyro), accel.norm());
        let known = hold.filter(|hold| {
            time.is_valid()
                && [*hold, rate, hit, trust, torque]
                    .iter()
                    .all(ComplexField::is_finite)
        });
        let Some(hold) = known else {
            // Something is missing, so this step does not count.
            (self.whole, self.air, self.lies) = (false, 0.0, 0.0);
            return None;
        };
        let (seconds, distance) = (
            time.since_last,
            distance.filter(|d| d.is_finite() && *d > 0.0),
        );
        self.warmth += torque.min(0.0).powi(2) * seconds;
        self.trust = self.trust.min(trust);
        if hold > HOLDS.1
            && let Some(distance) = distance
        {
            let floor = self.floor.get_or_insert(distance);
            *floor += (distance - *floor) * seconds / (seconds + FLOOR);
        }
        self.remember(hit, -rate, seconds);
        if self.air > 0.0 || hold < HOLDS.0 {
            self.lies = if hold < HOLDS.1 {
                0.0
            } else {
                self.lies + seconds
            };
            if self.lies == 0.0 {
                let bin = (self.air / BIN) as usize;
                if let Some(slot) = self.swing.get_mut(bin) {
                    // Is it the first one in this place?
                    if self.air < seconds || ((self.air - seconds) / BIN) as usize != bin {
                        *slot = f32::NAN;
                    }
                    if let Some((distance, floor)) = distance.zip(self.floor) {
                        *slot = distance - floor;
                    }
                }
                self.air += seconds;
            }
        }
        if self.lies < AFTER {
            return None;
        }
        // It has landed.
        let (count, whole) = ((self.air / BIN) as usize, self.whole);
        let stride = (whole && self.air > SHORTEST && count < LONGEST)
            .then(|| self.stride(count))
            .flatten();
        (self.air, self.lies, self.warmth, self.trust, self.whole) = (0.0, 0.0, 0.0, 1.0, true);
        stride
    }

    /// Keeps the largest hit and the fastest turn of each moment.
    fn remember(&mut self, hit: f32, down: f32, seconds: f32) {
        self.age += seconds;
        if self.age > MOMENT * 0.99 {
            self.age = 0.0;
            self.newest = (self.newest + 1) % LAST;
            self.last[self.newest] = (0.0, f32::MIN);
        }
        let now = &mut self.last[self.newest];
        *now = (now.0.max(hit), now.1.max(down));
    }

    fn stride(&self, count: usize) -> Option<Stride> {
        let at = |share: f32| (share * count as f32) as usize;
        let toes = self.swing[at(MIDDLE.0)..at(MIDDLE.1)]
            .iter()
            .copied()
            .filter(ComplexField::is_finite)
            .reduce(f32::min)?;
        let moment = |ago: usize| self.last[(self.newest + LAST - ago) % LAST];
        let hit = (0..LAST).max_by(|a, b| moment(*a).0.total_cmp(&moment(*b).0))?;
        let fastest = (hit..(hit + UP_TO).min(LAST))
            .map(|ago| moment(ago).1)
            .fold(0.0, f32::max);
        Some(Stride {
            toes,
            slap: fastest * self.long,
            warmth: self.warmth,
            trust: self.trust,
        })
    }
}

/// Where the value may go, and what is too much.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range {
    /// The least that it ever tries. Only give it what is known to be safe.
    pub from: f32,
    /// The most that it ever tries.
    pub to: f32,
    /// Where it begins, and where it goes back to. It uses the closest of 9 values between the two.
    pub start: f32,
    /// If the toes come closer to the floor than this, in m, it goes back.
    pub toes: f32,
    /// With less trust than this, from 0 to 1, it waits with the old value.
    pub trust: f32,
}

/// What it is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// It tries values.
    Tries,
    /// It compares the best one with the old one.
    Proves,
    /// It has kept the new value.
    Keeps,
    /// It has gone back to the old value, because nothing was better for sure.
    Leaves,
}

/// Looks for the cheapest value. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Prefer {
    range: Range,
    price: Price,
    phase: Phase,
    /// The value that is in use, and the numbers of the one that it goes to, of the old one, and of the least and the most that are allowed.
    value: f32,
    goal: usize,
    start: usize,
    allowed: (usize, usize),
    /// What it believes about the cost of each value, and how unsure that is, all together.
    mean: [f32; GRID],
    unsure: [[f32; GRID]; GRID],
    /// The steps with the value that is in use: how many, their sum, and the sum of their squares.
    block: (u32, f32, f32),
    /// How many blocks there were, and how much the cost differs between steps with the same value, as a sum of squares and a count.
    blocks: u32,
    differs: (f32, u32),
    /// What the old value costs now, as far as it knows.
    usual: f32,
    /// How much cheaper the new value was in each A B B A.
    pairs: [f32; PAIRS],
}

const GRID: usize = 9;
/// So many steps with the same value are one block.
const STEPS: u32 = 6;
/// So many blocks it tries before it chooses.
const TRIES: u32 = 10;
/// How often it compares old and new in the order A B B A.
const PAIRS: usize = 6;
/// Values that are this far from each other on the grid still cost about the same.
const ALIKE: f32 = 3.0;
/// How much the cost may depend on the value, compared to how much it differs between steps.
const MATTERS: f32 = 2.0;
/// How much the cost of everything drifts from one block to the next, compared to the same.
const DRIFTS: f32 = 1.0;
/// How far it goes from the last value to try another one, on the grid.
const FAR: usize = 2;
/// A step that costs more than usual by so many times the difference between steps is a bad one.
const BAD: f32 = 6.0;
/// With 6 comparisons, luck alone gives a larger t than this in 1 of 40 cases (Student's t with 5 degrees of freedom).
const SURE: f32 = 2.57;

impl Prefer {
    /// With numbers that make no sense, it leaves the value as it is.
    #[must_use]
    pub fn new(range: Range, price: Price) -> Self {
        let share = (range.start - range.from) / (range.to - range.from);
        // With numbers that make no sense, this is 0.
        let start = ComplexField::round(share.clamp(0.0, 1.0) * (GRID - 1) as f32) as usize;
        let sane = [range.from, range.to, range.start, range.toes, range.trust]
            .iter()
            .all(ComplexField::is_finite)
            && range.to > range.from
            && (range.from..=range.to).contains(&range.start);
        Self {
            range,
            price,
            phase: if sane { Phase::Tries } else { Phase::Leaves },
            value: range.start,
            goal: start,
            start,
            allowed: (0, GRID - 1),
            mean: [0.0; GRID],
            unsure: [[0.0; GRID]; GRID],
            block: (0, 0.0, 0.0),
            blocks: 0,
            differs: (0.0, 0),
            usual: 0.0,
            pairs: [0.0; PAIRS],
        }
    }

    /// What it is doing.
    #[must_use]
    pub const fn phase(&self) -> Phase {
        self.phase
    }

    /// The value for the next swing.
    #[must_use]
    pub const fn value(&self) -> f32 {
        self.value
    }

    /// How much cheaper the new value was than the old one for each step while it was proved, and t: how many times that is larger than its
    /// error. From 2.57 on, it stays. `None` before that is done.
    #[must_use]
    pub fn sure(&self) -> Option<(f32, f32)> {
        (self.blocks as usize >= TRIES as usize + 4 * PAIRS).then(|| {
            let count = PAIRS as f32;
            let gain = self.pairs.iter().sum::<f32>() / count;
            let spread = self
                .pairs
                .iter()
                .map(|pair| (pair - gain).powi(2))
                .sum::<f32>();
            let error = ComplexField::sqrt(spread / (count - 1.0) / count);
            (gain, gain / error.max(1e-9))
        })
    }

    /// Uses one step, and gives the value for the next swing.
    pub fn step(&mut self, stride: &Stride) -> f32 {
        let cost = stride.cost(&self.price);
        if !(cost.is_finite() && stride.trust.is_finite()) {
            return self.value;
        }
        if stride.trust < self.range.trust {
            // The controller lifts less now, and says nothing about the value. So this step does not count, and the old value is the safe one.
            self.value = self.range.start;
            return self.value;
        }
        if self.done() {
            self.walk_on();
            return self.value;
        }
        let at_start = self.goal == self.start && self.arrived();
        let close = stride.toes < self.range.toes;
        let dear = self.blocks > 0 && cost > self.usual + BAD * self.spread();
        if (close || dear) && !at_start {
            self.back();
        } else if close {
            // That has nothing to do with the value. The step does not count.
        } else if self.arrived() {
            self.block = (
                self.block.0 + 1,
                self.block.1 + cost,
                self.block.2 + cost * cost,
            );
            if self.block.0 == STEPS {
                self.finish();
            }
        }
        self.walk_on();
        self.value
    }

    const fn done(&self) -> bool {
        matches!(self.phase, Phase::Keeps | Phase::Leaves)
    }

    fn at(&self, number: usize) -> f32 {
        if number == self.start {
            return self.range.start;
        }
        self.range.from + (self.range.to - self.range.from) * number as f32 / (GRID - 1) as f32
    }

    fn arrived(&self) -> bool {
        (self.value - self.at(self.goal)).abs() < 1e-6
    }

    /// Goes towards the goal, by at most a quarter of the range.
    fn walk_on(&mut self) {
        let (goal, most) = (self.at(self.goal), (self.range.to - self.range.from) / 4.0);
        let left = goal - self.value;
        self.value = if left.abs() <= most {
            goal
        } else {
            self.value + most.copysign(left)
        };
    }

    /// How much the cost differs between steps with the same value. One standard deviation.
    fn spread(&self) -> f32 {
        let (squares, count) = self.differs;
        ComplexField::sqrt(squares / count.max(1) as f32).max(1e-6)
    }

    /// Something was bad. This value and those beyond it are never used again.
    fn back(&mut self) {
        if self.goal > self.start {
            self.allowed.1 = self.goal - 1;
        } else if self.goal < self.start {
            self.allowed.0 = self.goal + 1;
        }
        self.block = (0, 0.0, 0.0);
        self.goal = self.start;
        self.value = self.range.start;
        if self.phase == Phase::Proves || self.allowed.0 == self.allowed.1 {
            self.phase = Phase::Leaves;
        }
    }

    /// A block of steps with the same value is complete.
    fn finish(&mut self) {
        let (count, sum, squares) = self.block;
        let (count, mean) = (count as f32, sum / count as f32);
        self.block = (0, 0.0, 0.0);
        if self.phase == Phase::Tries {
            self.differs.0 += (squares - count * mean * mean).max(0.0);
            self.differs.1 += STEPS - 1;
            self.learn(mean, count);
            self.usual = self.mean[self.start];
            self.blocks += 1;
            if self.blocks < TRIES {
                self.goal = self.next();
                return;
            }
            let best = self.cheapest(0.0, 0, GRID - 1);
            if best == self.start {
                self.goal = self.start;
                self.phase = Phase::Leaves;
                return;
            }
            // From here on, only these two matter.
            self.allowed = (best, best);
            self.phase = Phase::Proves;
            self.goal = self.start;
            return;
        }
        // A B B A: the old value, twice the new one, and the old one again.
        let turn = (self.blocks - TRIES) as usize;
        let (pair, place) = (turn / 4, turn % 4);
        let new = place == 1 || place == 2;
        self.pairs[pair] += if new { -mean } else { mean } / 2.0;
        if !new {
            self.usual = mean;
        }
        self.blocks += 1;
        let next = (turn + 1) % 4;
        let best = self.allowed.0;
        self.goal = if next == 1 || next == 2 {
            best
        } else {
            self.start
        };
        if turn + 1 == 4 * PAIRS {
            let keeps = self.sure().is_some_and(|(_, times)| times > SURE);
            (self.phase, self.goal) = if keeps {
                (Phase::Keeps, best)
            } else {
                (Phase::Leaves, self.start)
            };
        }
    }

    /// Learns from the average cost of a block, like a Kalman filter: the more it knew already, the less it changes.
    fn learn(&mut self, cost: f32, count: f32) {
        let spread = self.spread();
        if self.blocks == 0 {
            self.mean = [cost; GRID];
            for (i, row) in self.unsure.iter_mut().enumerate() {
                for (k, x) in row.iter_mut().enumerate() {
                    let apart = (i as f32 - k as f32) / ALIKE;
                    *x = (MATTERS * spread).powi(2) * ComplexField::exp(-0.5 * apart * apart);
                }
            }
        }
        // The ground may have changed. That is the same for all values.
        let drift = (DRIFTS * spread).powi(2);
        self.unsure.iter_mut().flatten().for_each(|x| *x += drift);
        let along = self.unsure[self.goal];
        let whole = along[self.goal] + spread * spread / count;
        let off = cost - self.mean[self.goal];
        for (i, gain) in along.iter().enumerate() {
            self.mean[i] += gain / whole * off;
            for (x, other) in self.unsure[i].iter_mut().zip(&along) {
                *x -= gain * other / whole;
            }
        }
    }

    /// What may be the cheapest one, if things go well, close to the last one.
    fn next(&self) -> usize {
        self.cheapest(1.0, self.goal.saturating_sub(FAR), self.goal + FAR)
    }

    fn cheapest(&self, hope: f32, from: usize, to: usize) -> usize {
        let hopes = |i: usize| self.mean[i] - hope * ComplexField::sqrt(self.unsure[i][i].max(0.0));
        (from.max(self.allowed.0)..=to.min(self.allowed.1))
            .min_by(|a, b| hopes(*a).total_cmp(&hopes(*b)))
            .unwrap_or(self.start)
    }
}
