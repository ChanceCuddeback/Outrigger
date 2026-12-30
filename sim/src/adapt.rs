//! Somebody who gets used to a motor while walking.
//!
//! When a motor helps at the ankle, people use their own calf less within minutes, until the torque of both together is about what it was
//! without help (Gordon and Ferris 2007; Kao, Lewis and Ferris 2010). [`Adapting`] does the same with the reflexes of the simulated person.
//! After each stride of a leg, it compares the torque of muscles and motor together with what this person is used to, and says how much
//! stronger or weaker the reflexes should be in the next stride:
//!
//! - **Too much or too little torque:** the reflexes get weaker or stronger (learning from errors). After [`Rates::strides`] strides, about a
//!   third of the error is left.
//! - **With help,** they also slowly get weaker as long as the torque is not too small, because that saves effort (slacking).
//! - **Without help,** they only go back to how they were at first, and never away from that. So who walks without a motor learns nothing.
//! - **An irregular stride,** much longer or shorter or with another load than usual: they go back towards those that last worked.
//!
//! That people trade errors against effort in this way is the idea of Emken and others (2007), *Motor adaptation as a greedy optimization of
//! error and effort*.
//!
//! ```
//! use outrigger_sim::{Side, adapt::{Adapting, Moments, Rates, Stride}};
//!
//! let mut person = Adapting::new(Rates::default());
//! for number in 0..200 {
//!     let motor = if number < 20 { 0.0 } else { 25.0 };
//!     // A leg whose calf does what the reflexes say. In the simulation, this is a stride of the walker.
//!     let stride = Stride {
//!         own: Moments::at_ankle(120.0 * person.factors(Side::Right).calf),
//!         helped: Moments::at_ankle(motor),
//!         load: 1.1,
//!         seconds: 1.1,
//!         effort: 0.0,
//!     };
//!     person.stride(Side::Right, &stride);
//! }
//! // The calf does less, because the motor does the rest.
//! assert!(person.factors(Side::Right).calf < 0.82);
//! ```
//!
//! # This is a guess
//!
//! It is our model of how people adapt, and it does not show what a real person would do. The papers show *that* the total torque of the ankle
//! hardly changes. That it works by one factor for the calf, all numbers in [`Rates`], the way back after an irregular stride, and that hip
//! and knee follow the same rule are guesses. So do not take from it how much help is good, or how long somebody needs to get used to it.
//!
//! # What does not work
//!
//! - It needs some strides without help first, or [`Adapting::used_to`]. Until then, nothing changes.
//! - What somebody is used to belongs to one speed and one slope. At another speed, the total torque *should* be different, and this person would
//!   wrongly fight that. Start with a new one there.
//! - The torque of a muscle that is excited by its own force can change much more than the factor. Then the person adapts faster than
//!   [`Rates::strides`] says, unless [`Rates::answers`] tells how much. If the torque changes by more than 2 [`Rates::strides`] times
//!   [`Rates::answers`] times as much as the factor, it swings back and forth.
//! - The simulated person walks on a narrow path. With 3 to 6 % more or less of the factor, and no motor, most walks end with a fall. So it
//!   can only get used to help that comes slowly, over some 40 strides, and still falls in many walks.
//! - If the help stops at once, the calf is too weak at first. After energy shaping, with a factor of 0.96, 4 walks of 5 ended with a fall within
//!   8 s. After the reactive controller, with 0.98, 3 of 3 went on.
//! - It does not learn *when* to push, only how much.

use std::collections::VecDeque;

use crate::{PerSide, Side};

/// One number for each joint, in N·m. Positive stretches the leg: the hip and the knee straighten, and the toes go down.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Moments {
    /// At the hip.
    pub hip: f64,
    /// At the knee.
    pub knee: f64,
    /// At the ankle.
    pub ankle: f64,
}

impl Moments {
    /// Something at the ankle, and nothing at the others.
    #[must_use]
    pub const fn at_ankle(ankle: f64) -> Self {
        Self {
            hip: 0.0,
            knee: 0.0,
            ankle,
        }
    }

    const fn at(&self, joint: Joint) -> f64 {
        match joint {
            Joint::Hip => self.hip,
            Joint::Knee => self.knee,
            Joint::Ankle => self.ankle,
        }
    }
}

/// By how much to multiply the first gains of the reflexes. 1 is as at first.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Factors {
    /// For how strongly the gluteus maximus answers its own force (`1_GLU_FG` in MyoAssist).
    pub glutes: f64,
    /// The same for the vasti (`1_VAS_FG`).
    pub vasti: f64,
    /// The same for the soleus and the gastrocnemius (`1_SOL_FG` and `2_GAS_FG`).
    pub calf: f64,
}

impl Default for Factors {
    fn default() -> Self {
        Self {
            glutes: 1.0,
            vasti: 1.0,
            calf: 1.0,
        }
    }
}

impl Factors {
    const fn middle(self, other: Self) -> Self {
        Self {
            glutes: f64::midpoint(self.glutes, other.glutes),
            vasti: f64::midpoint(self.vasti, other.vasti),
            calf: f64::midpoint(self.calf, other.calf),
        }
    }

    const fn of(&mut self, joint: Joint) -> &mut f64 {
        // Which reflexes act on which joint. The gastrocnemius also bends the knee, which this leaves out.
        match joint {
            Joint::Hip => &mut self.glutes,
            Joint::Knee => &mut self.vasti,
            Joint::Ankle => &mut self.calf,
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum Joint {
    Hip,
    Knee,
    Ankle,
}

impl Joint {
    const ALL: [Self; 3] = [Self::Hip, Self::Knee, Self::Ankle];
}

/// What happened in one stride of one leg, from one touch of its heel to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stride {
    /// What the muscles did at each joint, in N·m: the peak while the foot pushes off, or the average. Always take the same one. Leave a joint
    /// at 0 if it should not adapt.
    pub own: Moments,
    /// What the motor did there, in the same way. If these are peaks, take the motor's torque at the peak of both together, so that the sum
    /// is a torque that was really there.
    pub helped: Moments,
    /// How much the leg carried, as a share of the weight: at most, or on average. Always take the same one.
    pub load: f64,
    /// How long it took, in s.
    pub seconds: f64,
    /// How much all muscles worked, in any unit. 0 if nobody knows.
    pub effort: f64,
}

impl Stride {
    fn total(&self, joint: Joint) -> f64 {
        self.own.at(joint) + self.helped.at(joint)
    }

    fn makes_sense(&self) -> bool {
        self.seconds > 0.0
            && self.seconds.is_finite()
            && self.load > 0.0
            && self.load.is_finite()
            && self.effort.is_finite()
            && Joint::ALL
                .iter()
                .all(|joint| self.total(*joint).is_finite())
    }
}

/// How fast and how far somebody adapts. All of it is a guess.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rates {
    /// After so many strides of a leg, 37 % of an error is left (time constant), if the torque grows as much as the factor. 20 at first,
    /// which saves time in a simulation. Real people take minutes, which is hundreds of strides.
    pub strides: f64,
    /// An error smaller than this share of the usual torque is about right (dead zone). 0.03 at first.
    pub about_right: f64,
    /// By how much the factor also falls in each stride, for each 100 % of help, as long as the torque is not too small. It is also the share
    /// of the way that the factor goes back to 1 in each stride without help. 0.01 at first.
    pub slack: f64,
    /// The smallest factor. 0.4 at first.
    pub least: f64,
    /// The largest factor. 1.3 at first.
    pub most: f64,
    /// The largest change of a factor in one stride. 0.03 at first.
    pub change: f64,
    /// A stride is irregular if its time or its load is off by more than this share from the average of the last ones. 0.15 at first.
    pub irregular: f64,
    /// By so many % the torque changes if the factor changes by 1 %. Everything is learned so many times slower. 1 at first, as in a muscle that
    /// does what it is told. See [`Rates::REFLEXES`].
    pub answers: f64,
    /// Both legs share their factors: what one leg learns changes both by half of it. That fits motors on both legs. If the legs learn on their
    /// own, noise makes one stronger and the other one weaker, and the walk becomes lame. `false` at first.
    pub together: bool,
    /// So many strides without help it takes to learn what is usual. 10 at first.
    pub to_learn: u32,
}

impl Default for Rates {
    fn default() -> Self {
        Self::PLAIN
    }
}

impl Rates {
    /// For a muscle that does what it is told.
    const PLAIN: Self = Self {
        strides: 20.0,
        about_right: 0.03,
        slack: 0.01,
        least: 0.4,
        most: 1.3,
        change: 0.03,
        irregular: 0.15,
        answers: 1.0,
        together: false,
        to_learn: 10,
    };

    /// For the calf of the [`Walker`](crate::walker::Walker). It is excited by its own force, so a little more makes much more: 3 % more of the
    /// factor gave 11 to 17 % more torque in walks with 2 walkers.
    pub const REFLEXES: Self = Self {
        strides: 10.0,
        about_right: 0.01,
        answers: 5.0,
        together: true,
        ..Self::PLAIN
    };

    /// Takes the default for each number that makes no sense.
    fn checked(self) -> Self {
        let normal = Self::default();
        let or = |value: f64, sane: bool, other: f64| if sane { value } else { other };
        // NaN is in none of these.
        let share = |value: f64, other: f64| or(value, (0.0..=1.0).contains(&value), other);
        Self {
            strides: or(self.strides, self.strides > 0.0, normal.strides),
            about_right: share(self.about_right, normal.about_right),
            slack: share(self.slack, normal.slack),
            least: share(self.least, normal.least),
            most: or(
                self.most,
                self.most >= 1.0 && self.most.is_finite(),
                normal.most,
            ),
            change: share(self.change, normal.change),
            irregular: or(self.irregular, self.irregular > 0.0, normal.irregular),
            answers: or(
                self.answers,
                self.answers > 0.0 && self.answers.is_finite(),
                normal.answers,
            ),
            together: self.together,
            to_learn: self.to_learn.max(1),
        }
    }
}

/// The first strides only show how long a stride is, because the first one is often odd.
const SETTLING: u32 = 3;
/// How much each new stride counts in the running averages, once there are enough of them.
const NEW: f64 = 0.1;
/// Factors have worked if so many regular strides came after them.
const PROVEN: usize = 5;
/// A motor that does less than this share of the usual torque is not helping. It may just be hard to turn.
const NO_HELP: f64 = 0.05;
/// A joint that usually has less than this, in N·m, does not adapt.
const TOO_LITTLE: f64 = 1.0;

/// Somebody who changes the reflexes from stride to stride. The legs learn on their own.
#[derive(Clone, Debug)]
pub struct Adapting {
    rates: Rates,
    legs: PerSide<Leg>,
}

#[derive(Clone, Debug, Default)]
struct Leg {
    factors: Factors,
    usual: Usual,
    /// How many strides without help it learned from.
    learned: u32,
    /// The total torque that it learned from them.
    used_to: Moments,
    /// The effort of all muscles in them.
    effort_at_first: f64,
    /// The factors of the last regular strides, the newest last.
    lately: VecDeque<Factors>,
    /// The factors that last worked.
    worked: Factors,
}

/// Running averages of the last strides.
#[derive(Clone, Copy, Debug, Default)]
struct Usual {
    strides: u32,
    seconds: f64,
    load: f64,
    effort: f64,
}

impl Usual {
    /// Adds a stride, and says whether it was like the others.
    fn add(&mut self, stride: &Stride, irregular: f64) -> bool {
        self.strides = self.strides.saturating_add(1);
        let settling = self.strides <= SETTLING;
        let share = if settling {
            1.0 / f64::from(self.strides)
        } else {
            NEW
        };
        let mut regular = true;
        for (usual, now) in [
            (&mut self.seconds, stride.seconds),
            (&mut self.load, stride.load),
        ] {
            let (off, allowed) = (now - *usual, irregular * *usual);
            regular &= settling || off.abs() <= allowed;
            // Somebody who stumbles hardly changes what is usual. Somebody who goes on at another speed does, after some strides.
            let counts = if settling {
                off
            } else {
                off.clamp(-2.0 * allowed, 2.0 * allowed)
            };
            *usual += share * counts;
        }
        if regular {
            self.effort += share * (stride.effort - self.effort);
        }
        regular
    }
}

impl Adapting {
    /// Somebody who has not walked yet. A rate that makes no sense, such as NaN or a `least` above 1, is replaced by its default.
    #[must_use]
    pub fn new(rates: Rates) -> Self {
        Self {
            rates: rates.checked(),
            legs: PerSide::default(),
        }
    }

    /// Somebody who already knows the total torque that each leg is used to, in N·m, as in [`Stride::own`]. A torque that is not finite does not
    /// count, and that leg learns it from its first strides instead.
    #[must_use]
    pub fn used_to(mut self, total: PerSide<Moments>) -> Self {
        for side in Side::BOTH {
            if Joint::ALL
                .iter()
                .all(|joint| total[side].at(*joint).is_finite())
            {
                self.legs[side].used_to = total[side];
                self.legs[side].learned = self.rates.to_learn;
                // Nobody knows the effort without help, so it does not limit anything.
                self.legs[side].effort_at_first = f64::INFINITY;
            }
        }
        self
    }

    /// By how much to multiply the gains of this leg now.
    #[must_use]
    pub fn factors(&self, side: Side) -> Factors {
        self.legs[side].factors
    }

    /// The total torque that this leg is used to, once it has learned that.
    #[must_use]
    pub fn usual(&self, side: Side) -> Option<Moments> {
        let leg = &self.legs[side];
        (leg.learned >= self.rates.to_learn).then_some(leg.used_to)
    }

    /// Learns from a stride of this leg, and gives the factors for its next one. A stride that makes no sense, with NaN or a time of 0, changes
    /// nothing.
    pub fn stride(&mut self, side: Side, stride: &Stride) -> Factors {
        let leg = &mut self.legs[side];
        if stride.makes_sense() {
            leg.stride(stride, &self.rates);
            if self.rates.together {
                let both = self.legs.right.factors.middle(self.legs.left.factors);
                self.legs = PerSide::new(|side| Leg {
                    factors: both,
                    ..self.legs[side].clone()
                });
            }
        }
        self.legs[side].factors
    }
}

impl Leg {
    fn stride(&mut self, stride: &Stride, rates: &Rates) {
        let regular = self.usual.add(stride, rates.irregular);
        if !regular {
            self.lately.clear();
            self.go_back(rates);
            return;
        }
        self.lately.push_back(self.factors);
        if self.lately.len() > PROVEN
            && let Some(worked) = self.lately.pop_front()
        {
            self.worked = worked;
        }
        if self.learned >= rates.to_learn {
            self.learn(stride, rates);
        } else if self.usual.strides > SETTLING {
            self.watch(stride);
        }
    }

    /// Learns what is usual without help.
    fn watch(&mut self, stride: &Stride) {
        let helped = |joint: &Joint| {
            stride.helped.at(*joint).abs() > NO_HELP * stride.own.at(*joint).abs().max(TOO_LITTLE)
        };
        if Joint::ALL.iter().any(helped) {
            return;
        }
        self.learned += 1;
        let share = 1.0 / f64::from(self.learned);
        let average = |usual: &mut f64, now: f64| *usual += share * (now - *usual);
        average(&mut self.used_to.hip, stride.total(Joint::Hip));
        average(&mut self.used_to.knee, stride.total(Joint::Knee));
        average(&mut self.used_to.ankle, stride.total(Joint::Ankle));
        average(&mut self.effort_at_first, stride.effort);
    }

    fn learn(&mut self, stride: &Stride, rates: &Rates) {
        // Of an error, `exp(-1 / strides)` is left after one stride, and so 1/e after `strides`.
        let learns = -(-1.0 / rates.strides).exp_m1();
        // Weaker reflexes save nothing if the other muscles work harder for it.
        let saves = self.usual.effort <= self.effort_at_first;
        for joint in Joint::ALL {
            let usual = self.used_to.at(joint);
            if usual.is_nan() || usual < TOO_LITTLE {
                continue;
            }
            // Both are shares of the usual torque, so the weight of the person does not matter.
            let error = stride.total(joint) / usual - 1.0;
            let help = stride.helped.at(joint) / usual;
            let factor = self.factors.of(joint);
            let too_much = error - error.clamp(-rates.about_right, rates.about_right);
            let drift = if help.abs() <= NO_HELP {
                rates.slack * (1.0 - *factor)
            } else if help > 0.0 && error > -rates.about_right && saves {
                -rates.slack * help.min(1.0)
            } else {
                0.0
            };
            let change = (drift - learns * too_much) / rates.answers;
            let next = *factor + change.clamp(-rates.change, rates.change);
            // Without help, the first reflexes are right. So whatever the torque is, it only goes back to them, and never away.
            let (least, most) = if help.abs() <= NO_HELP {
                (factor.min(1.0), factor.max(1.0))
            } else {
                (rates.least, rates.most)
            };
            *factor = next.clamp(least, most);
        }
    }

    /// Goes towards the factors that last worked, as fast as it may.
    fn go_back(&mut self, rates: &Rates) {
        for joint in Joint::ALL {
            let worked = *self.worked.of(joint);
            let factor = self.factors.of(joint);
            *factor += (worked - *factor).clamp(-rates.change, rates.change);
        }
    }
}
