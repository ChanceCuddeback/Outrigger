//! The torque of the ankle, from what the floor does to the foot.
//!
//! The foot hardly weighs anything. So what the floor does to it, the ankle has to hold: the force of the floor, times how far in front of
//! the ankle it pushes. This holds in every movement, on stairs and slopes, and while somebody steps over something. It needs no phase
//! of a step, and nothing to learn.
//!
//! It is the torque of the calf **and** the motor together, if the insole lies under the plate of the exoskeleton. Take away what the motor
//! does, and the calf's own torque is left.
//!
//! # What it does not know
//!
//! - An insole cannot feel sideways forces. This takes the floor to push straight up. It is off if somebody brakes or pushes off hard.
//! - It leaves out the weight and the swing of the foot itself, which is about 0.02 N·m/kg.
//!
//! A [`Correction`] that was trained on recordings makes up for a part of that. It is a small helper, and can never take over.

use trimline::nalgebra::ComplexField;

use crate::insole::Load;

/// The toes do not point further up or down than this while something pushes on them, in rad.
const STEEPEST: f32 = 1.0;

/// What the ankle has to hold, in N·m for each kg of the person. Positive if the calf has to push the toes down.
///
/// `tilt` says how far the toes point up from level, in rad, and `height` how far the ankle is above the insole, in m.
#[must_use]
pub fn floor_moment(load: &Load, tilt: f32, height: f32) -> f32 {
    // A tilted foot has its ankle further behind or in front.
    load.force * (load.center + height * ComplexField::tan(tilt.clamp(-STEEPEST, STEEPEST)))
}

/// How many numbers a [`Correction`] has.
pub const CORRECTIONS: usize = 8;

/// What recordings have to add to [`floor_moment`]: a sum of [`features`], each times a number.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Correction(pub [f32; CORRECTIONS]);

/// How much it may change: this share of the moment, and so many N·m/kg.
const MOST: (f32, f32) = (0.3, 0.1);

/// What the correction may depend on. All of it is 0 in the air.
#[must_use]
pub fn features(load: &Load, tilt: f32, shank: f32, height: f32) -> [f32; CORRECTIONS] {
    let force = load.force * 0.1;
    let moment = floor_moment(load, tilt, height);
    [
        force,
        moment,
        force * tilt,
        moment * tilt,
        force * shank,
        moment * shank,
        force * force,
        force * moment,
    ]
}

impl Correction {
    /// The [`floor_moment`] with the correction. `shank` says how far the shank is tilted, in rad.
    ///
    /// It changes the moment by 30 % and 0.1 N·m/kg at most, whatever its numbers are.
    #[must_use]
    pub fn corrected(&self, load: &Load, tilt: f32, shank: f32, height: f32) -> f32 {
        let plain = floor_moment(load, tilt, height);
        let change: f32 = self
            .0
            .iter()
            .zip(features(load, tilt, shank, height))
            .map(|(number, feature)| number * feature)
            .sum();
        let most = MOST.0 * plain.abs() + MOST.1;
        if change.is_nan() {
            plain
        } else {
            plain + change.max(-most).min(most)
        }
    }
}
