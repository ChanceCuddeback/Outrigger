//! Holds the toes up while the foot is in the air, and lowers them softly after the heel has landed.
//!
//! The muscle on the shin does that. If it is weak, the toes hang down. That is called drop foot: the toes catch on the floor or on a stair,
//! and the foot slaps down after the heel. [`Lift`] says which torque a healthy shin gives, from three things that are known from mechanics:
//!
//! 1. The **weight** of the foot, times how far its middle is in front of the ankle. While the leg swings, the ankle speeds up and slows down,
//!    and that pulls on the foot, too, often harder than gravity. The accelerometer on the foot feels both together.
//! 2. A **spring** that brings the toes back to a neutral angle. It gets its stiffness from how heavy the foot is to turn, and from the time
//!    that it has: after the push-off, the toes point down by about 20°, and have to be up again when the foot swings past the other leg.
//! 3. A **damper**, just strong enough that the foot does not swing back and forth.
//!
//! All of them act only as far as the toes hang below neutral, and that begins softly over some degrees. So it leaves somebody alone who
//! lifts the toes without help. There are no phases of a step in it. [`smooth`](crate::smooth) adds it as far as the foot is in the air.
//!
//! # What healthy people do
//!
//! | When | Torque that lifts the toes | Source |
//! | --- | --- | --- |
//! | Just after the foot has left the floor | about 0.02 N·m/kg, so 1.5 N·m with 75 kg, and then less | [PMC11191291] |
//! | From when the heel lands until the foot is flat | like a spring of 0.2 (normal speed) to 0.6 N·m/rad/kg (very slow), so 15 to 47 N·m/rad with 75 kg, but it differs a lot between people | [PMC3943831] |
//!
//! A foot of 0.02 kg·m² that has to be back within 0.15 s gives a spring of 20 N·m/rad. So the same spring fits both at normal speed.
//!
//! [PMC11191291]: https://pmc.ncbi.nlm.nih.gov/articles/PMC11191291/
//! [PMC3943831]: https://pmc.ncbi.nlm.nih.gov/articles/PMC3943831/
//!
//! # What does not work
//!
//! - **If the device lets go, the toes drop at once.** Somebody who relies on it may trip. A device for drop foot needs something that holds the
//!   toes up without power, such as a spring.
//! - It does not know why the toes point down. Somebody who goes down stairs with the toes first has to push against it with the calf.
//! - Neutral is one angle for every ground. On stairs, healthy people lift the toes further. [`clearance`](crate::clearance) does that, too.
//! - Somebody with a healthy shin does not need it, and it disturbs them: in MyoAssist, 4 of 18 walks ended in a fall with it, and none of 18
//!   without. With [`need`](crate::need), it only lifts toes that hang, and none of 18 fell.
//! - The accelerometer does not sit exactly at the middle of the foot. So it also feels a part of how the foot itself turns.

use trimline::{imu::GRAVITY, nalgebra::ComplexField};

/// The foot, and how to hold it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lift {
    /// Which part of the work the motor does, from 0 to 1. With 0, it does nothing.
    pub share: f32,
    /// How heavy the foot is, with the shoe and what the device adds to it, in kg.
    pub kg: f32,
    /// How far the middle of that weight is in front of the ankle and above it, in m, with the foot level. Below is negative.
    pub middle: [f32; 2],
    /// How hard all of that is to turn around the ankle, with the rotor of the motor, in kg·m².
    pub turns: f32,
    /// The angle of the ankle at which the toes do not hang, in rad. It is 0 while the person stands upright, and toes up is positive.
    pub neutral: f32,
    /// How long it takes to bring back toes that hang, in s. Shorter makes it stiffer, with the square of this.
    pub returns: f32,
    /// It never lifts harder than this, in N·m. A person can always push against it with the calf.
    pub most: f32,
}

/// How softly it begins around the neutral angle, in rad. It is 3°.
const SOFT: f32 = 0.05;
/// A foot without swinging back and forth has done 95 % of the way after so many times 1/ω.
const SETTLED: f32 = 4.7;

impl Lift {
    /// Never does anything.
    pub const NONE: Self = Self {
        share: 0.0,
        kg: 0.0,
        middle: [0.0; 2],
        turns: 0.0,
        neutral: 0.0,
        returns: 1.0,
        most: 0.0,
    };

    fn sane(&self) -> bool {
        let Self {
            share,
            kg,
            middle: [ahead, above],
            turns,
            neutral,
            returns,
            most,
        } = *self;
        [share, kg, turns, returns, most]
            .iter()
            .all(|number| number.is_finite() && *number >= 0.0)
            && [ahead, above, neutral].iter().all(ComplexField::is_finite)
            && returns > 0.0
    }

    /// The torque that lifts the toes, in N·m, for a foot in the air. It is never negative.
    ///
    /// `tilt` is how far the toes point up from level, `angle` that of the ankle, both in rad, and `rate` how fast the ankle turns, in rad/s.
    /// Toes up is positive. `push` is what pushes the foot forward and up in the room, without gravity, in m/s², see
    /// [`foot_push`](crate::ankle::JointAngle::foot_push). It gives 0 for numbers that make no sense, in the readings or in the settings.
    #[must_use]
    pub fn torque(&self, tilt: f32, angle: f32, rate: f32, push: [f32; 2]) -> f32 {
        let readings = [tilt, angle, rate, push[0], push[1]];
        if !(self.sane() && readings.iter().all(ComplexField::is_finite)) {
            return 0.0;
        }
        let hangs = (self.neutral - angle) / SOFT;
        // How far it helps, from 0 with the toes up to 1 with the toes down. `below` is how far they hang, in rad, and never negative.
        let part = 1.0 / (1.0 + ComplexField::exp(-hangs));
        let below = SOFT * (ComplexField::ln_1p(ComplexField::exp(-hangs.abs())) + hangs.max(0.0));

        let (sin, cos) = ComplexField::sin_cos(tilt);
        let [ahead, above] = self.middle;
        // Where the middle of the foot is, in the room, and what it takes to carry it along there.
        let (front, over) = (ahead * cos - above * sin, ahead * sin + above * cos);
        let weight = self.kg * (front * (GRAVITY as f32 + push[1]) - over * push[0]);
        let quick = SETTLED / self.returns;
        let (spring, damper) = (self.turns * quick * quick, 2.0 * self.turns * quick);
        let wanted = part * (weight - damper * rate) + spring * below;
        if wanted > 0.0 && self.most > 0.0 {
            self.share.min(1.0) * self.most * ComplexField::tanh(wanted / self.most)
        } else {
            0.0
        }
    }
}
