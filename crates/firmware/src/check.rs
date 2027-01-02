//! Looks at all sensors before the motor may do anything.

use outrigger::ankle::Hinge;
use trimline::{
    imu::GRAVITY,
    nalgebra::{ComplexField, RealField, Vector3},
};

use crate::event::Motion;

/// So long everything has to be fine without a break, in s, before the device begins.
pub const STILL: f32 = 1.0;
/// An IMU that turns faster than this, in rad/s, does not lie still. Its offset alone may be 0.01, and people sway.
const TURNS: f32 = 0.15;
/// The same for a push that differs so much from gravity, in m/s².
const PUSHED: f32 = 0.7;
/// The cosine of how far a part may lean from upright. The foot has to be flat to 15°, and the shank may lean by 35°, with bent knees.
const FLAT: f32 = 0.966;
const UPRIGHT: f32 = 0.819;
/// How far the encoder may be off from the angle between both IMUs, in rad. That is 6°, as in `outrigger::smooth`.
const SLIPPED: f32 = 0.105;

/// What keeps the device from beginning. In this order, so the first one hides those after it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Missing {
    /// A reading of an IMU or of the encoder is no number.
    Reading,
    /// The person moves.
    Still,
    /// The foot is not flat or the shank not upright, or an IMU is mounted the wrong way.
    Upright,
    /// The encoder does not fit to both IMUs. Something has slipped, or its zero is wrong.
    Encoder,
    /// The lidar has shown no floor lately.
    Picture,
    /// Nothing was heard from the other device lately.
    Other,
    /// The other device has stopped. Switch it off and on first.
    OtherStopped,
}

/// Everything that has to be fine at the same time.
#[derive(Clone, Copy, Debug)]
pub struct Check {
    hinge: Hinge,
    /// What the encoder reads with a right angle at the ankle, in rad.
    square: f32,
}

impl Check {
    /// `hinge` says how the IMUs sit. `square` is what the encoder reads with a right angle at the ankle, in rad.
    #[must_use]
    pub const fn new(hinge: Hinge, square: f32) -> Self {
        Self { hinge, square }
    }

    /// What is wrong with this reading, for somebody who should stand still on level ground. `None` if nothing is.
    #[must_use]
    pub fn look(&self, motion: &Motion) -> Option<Missing> {
        if !motion.is_finite() {
            return Some(Missing::Reading);
        }
        let still = motion.imus.iter().all(|imu| {
            imu.gyro.norm() < TURNS && (imu.accel.norm() - GRAVITY as f32).abs() < PUSHED
        });
        if !still {
            return Some(Missing::Still);
        }
        let Hinge {
            on_foot,
            on_shank,
            foot_up,
            shank_up,
        } = &self.hinge;
        let [foot, shank] = motion.imus.map(|imu| imu.accel.normalize());
        if foot.dot(foot_up) < FLAT || shank.dot(shank_up) < UPRIGHT {
            return Some(Missing::Upright);
        }
        // Standing still, both feel nothing but gravity, and the angle between that and "up" is how far each part leans.
        let tilt = |axis: &Vector3<f32>, up: &Vector3<f32>, push: &Vector3<f32>| {
            RealField::atan2(-axis.dot(&up.cross(push)), up.dot(push))
        };
        let angle = tilt(on_foot, foot_up, &foot) - tilt(on_shank, shank_up, &shank);
        let off = ComplexField::abs(motion.encoder - self.square - angle);
        (off > SLIPPED).then_some(Missing::Encoder)
    }
}
