//! Energy shaping: makes the leg feel lighter and springier, instead of pushing at a certain time.
//!
//! The torque depends only on where the leg **is**, and not on how much of the step is over. So there is nothing to get out of step
//! with. The idea and the terms are from the Locomotor Control Systems Laboratory of Robert Gregg at the University of Michigan:
//!
//! - K. Walters and R. Gregg, *An Energetic Approach to Task-Invariant Ankle Exoskeleton Control*, IROS 2023.
//! - K. Walters, G. Thomas and R. Gregg, *Optimal Energy Shaping and Force Amplification Framework for Task-Agnostic, Biomimetic Ankle
//!   Exoskeletons*, IEEE Transactions on Robotics, 2026.
//!
//! This is written from the formulas in these papers. The lab also has patents on energy shaping, such as US 12144772. Ask somebody
//! who knows about that before you sell a device with it.
//!
//! # How it works
//!
//! The torque is a sum of 19 simple [`terms`], such as the angle of the ankle or the sine of the angle of the shank. Each one is
//! multiplied with a number. The numbers are found beforehand, on a computer, so that the sum is close to the torque of a healthy
//! ankle in many tasks at once. That is a problem with a single best answer. `recordings` has a program for it, `shape`.
//!
//! # Where the energy comes from
//!
//! Each term is the slope of an energy, like the force of a spring. The first [`SPRINGS`] terms depend only on the ankle. A motor that
//! follows them gives back exactly what it took, so it can never pump up a movement. The others also depend on how the shank leans.
//! They can add energy while the shank turns, as much as [`leaks`] says. A person needs that to be pushed forward, and too
//! much of it can make them stumble. So the search for the numbers also keeps the leaks small.
//!
//! # What is different from the papers
//!
//! - They measure how hard the foot pushes on the floor, with an insole, and make the torque follow it. This device has two IMUs only, so
//!   these terms are missing here. The papers say that angles alone cannot tell stairs from level ground. With an insole, take
//!   [`Amplified`](crate::insole::Amplified).
//! - They tell stance from swing with that insole, too. Here, [`Steps`](crate::steps::Steps) does it.
//! - Nothing pushes until there was a step. The numbers know nothing about standing yet.

use crate::{
    ankle::Ankle,
    assist::Law,
    steps::{Gait, Phase},
};
use trimline::nalgebra::ComplexField;

/// How many terms there are.
pub const TERMS: usize = 19;
/// So many of them, the first ones, are springs at the ankle.
pub const SPRINGS: usize = 5;

/// The terms: 5 with the angle of the ankle, 11 with the angles of shank and foot, and 3 with how fast the shank turns.
///
/// Here, as in the papers, `ankle` is positive with the toes **down**, and `shank` is positive if it leans forward, both in rad.
/// `turning` is how fast the shank leans forward, in rad/s.
#[must_use]
pub fn terms(ankle: f32, shank: f32, turning: f32) -> [f32; TERMS] {
    let foot = ankle + shank;
    let [(sin_a, cos_a), (sin_2a, cos_2a)] = waves(ankle);
    let [(sin_s, cos_s), (sin_2s, cos_2s)] = waves(shank);
    let [(sin_f, cos_f), (sin_2f, cos_2f)] = waves(foot);
    [
        ankle,
        sin_a,
        cos_a,
        sin_2a,
        cos_2a,
        1.0,
        shank,
        sin_s,
        cos_s,
        sin_2s,
        cos_2s,
        foot,
        sin_f,
        cos_f,
        sin_2f,
        cos_2f,
        shank * turning,
        sin_s * turning,
        sin_2s * turning,
    ]
}

/// How much power leaks in for each rad/s with which the shank leans forward, for each of the [`terms`].
///
/// It is the slope of their energy with the angle of the shank. The last three terms have no energy, and are 0 here.
#[must_use]
pub fn leaks(ankle: f32, shank: f32) -> [f32; TERMS] {
    let [(sin_s, cos_s), (sin_2s, cos_2s)] = waves(shank);
    let [(sin_f, cos_f), (sin_2f, cos_2f)] = waves(ankle + shank);
    [
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        ankle,
        ankle * cos_s,
        -ankle * sin_s,
        2.0 * ankle * cos_2s,
        -2.0 * ankle * sin_2s,
        // The energy of this one is `ankle * shank + ankle * ankle / 2`.
        ankle,
        sin_f,
        cos_f,
        sin_2f,
        cos_2f,
        0.0,
        0.0,
        0.0,
    ]
}

/// Sine and cosine of an angle and of twice that angle.
fn waves(angle: f32) -> [(f32, f32); 2] {
    [
        ComplexField::sin_cos(angle),
        ComplexField::sin_cos(2.0 * angle),
    ]
}

/// A torque that depends on where the leg is. See the [module docs](self).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaping {
    /// What each of the [`terms`] is multiplied with while the foot is on the floor. Their sum is N·m for each kg of the person.
    pub stance: [f32; TERMS],
    /// The same while it is in the air.
    pub swing: [f32; TERMS],
    /// The mass of the person in kg, times the share of the ankle's own torque that the motor adds, such as 0.2.
    pub scale: f32,
}

impl Shaping {
    /// The torque for each kg of the person, in N·m/kg, without the scale.
    pub(crate) fn sum(&self, on_floor: bool, ankle: &Ankle) -> f32 {
        let numbers = if on_floor { &self.stance } else { &self.swing };
        // The papers count everything the other way round.
        let terms = terms(-ankle.angle, -ankle.shank_tilt, -ankle.turning[1]);
        numbers
            .iter()
            .zip(terms)
            .map(|(number, term)| number * term)
            .sum()
    }
}

impl Law for Shaping {
    /// Negative if it lifts the toes.
    fn torque(&self, gait: &Gait, ankle: &Ankle) -> f32 {
        if gait.since_strike.is_none() || gait.phase == Phase::Unknown {
            return 0.0;
        }
        self.scale * self.sum(gait.phase != Phase::Swing, ankle)
    }
}
