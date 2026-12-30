//! What an exoskeleton feels and does.

use crate::Side;

/// What the sensors of one leg read, and what its controller may know.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Readings {
    /// Of the IMU on the foot: three rates in rad/s, then three pushes in m/s², along the axes of the sensor.
    pub foot: [f64; 6],
    /// The same of the IMU on the shank.
    pub shank: [f64; 6],
    /// Of the force sensors in the insole, from heel to toes, in N.
    pub insole: [f64; 8],
    /// The angle that the encoder of the motor reads, in rad. Toes up is positive.
    pub encoder: f64,
    /// Of a distance sensor beside the ball of the foot, in m, if it saw something.
    pub distance: Option<f64>,
    /// s since the last readings.
    pub seconds: f64,
}

/// A controller for the exoskeletons on both legs.
pub trait Exo {
    /// What the motor of this leg should do now, in N·m. Positive pushes the toes down. It is called for the right leg first, at every step
    /// of the physics.
    fn torque(&mut self, side: Side, readings: &Readings) -> f64;

    /// Whether it needs the readings at all. If not, they are 0, and the simulation is much faster.
    fn feels(&self) -> bool {
        true
    }
}

/// Motors that do nothing.
#[derive(Clone, Copy, Debug, Default)]
pub struct Off;

impl Exo for Off {
    fn torque(&mut self, _: Side, _: &Readings) -> f64 {
        0.0
    }

    fn feels(&self) -> bool {
        false
    }
}
