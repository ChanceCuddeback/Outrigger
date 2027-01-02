//! What the drivers of a board deliver.

use outrigger_ankle::CELLS;
use surf::Sample;
use trimline::{imu::Imu, nalgebra::Vector3};

use crate::word::BYTES;

/// One reading of all that moves. Take them at the same time, 500 times per second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion {
    /// On plate and bar, along the axes of each sensor, in rad/s and m/s². The accelerometer reads up while it lies still.
    pub imus: [Imu<f32>; 2],
    /// The angle of the ankle by the encoder of the motor, in rad. Toes up is positive. It has to keep its zero without power.
    pub encoder: f32,
}

impl Motion {
    /// For a driver that could not read anything. The controller lets go until there is a good reading again.
    pub const NOTHING: Self = {
        let nothing = Vector3::new(f32::NAN, f32::NAN, f32::NAN);
        let imu = Imu {
            gyro: nothing,
            accel: nothing,
        };
        Self {
            imus: [imu; 2],
            encoder: f32::NAN,
        }
    };

    /// Whether all of it are numbers.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        let sane = |imu: &Imu<f32>| imu.gyro.iter().chain(&imu.accel).all(|x| x.is_finite());
        self.encoder.is_finite() && self.imus.iter().all(sane)
    }
}

/// The most points that one picture keeps. The lidar has 24 x 20 zones, and the device uses the outer 65 % of them, which are 312.
pub const MOST: usize = 320;

/// One picture of the lidar.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Picture {
    points: [[f32; 2]; MOST],
    count: usize,
}

impl Picture {
    /// Keeps the first [`MOST`] points: forward and up from the ankle along the bar, in m. [`outrigger_ankle::point`] makes one out of a zone.
    pub fn new(points: impl IntoIterator<Item = [f32; 2]>) -> Self {
        let mut picture = Self {
            points: [[0.0; 2]; MOST],
            count: 0,
        };
        for (place, point) in picture.points.iter_mut().zip(points) {
            *place = point;
            picture.count += 1;
        }
        picture
    }

    /// The points that were seen.
    #[must_use]
    pub fn points(&self) -> &[[f32; 2]] {
        &self.points[..self.count]
    }
}

/// Anything that the [`Brain`](crate::Brain) hears about.
#[derive(Clone, Copy, Debug, PartialEq)]
#[expect(
    clippy::large_enum_variant,
    reason = "there is no heap, and a picture comes only 30 times per second"
)]
pub enum Event {
    /// Everything happens at these moments. The timestamp is when it was read.
    Motion(Sample<Motion>),
    /// The timestamp is when the light came back, and not when the picture arrived.
    Picture(Sample<Picture>),
    /// From the other device. The timestamp is when it arrived.
    Word(Sample<[u8; BYTES]>),
    /// What the cells of the insole conduct, in µS, see [`outrigger_ankle::conducts`]. Row by row, from the heel on. NaN for a broken cell.
    Cells(Sample<[f32; CELLS]>),
    /// The thermistor in the motor, in °C. Once per second is enough.
    Warmth(f32),
    /// Somebody has pressed the button, and stands still on level ground now.
    Stand,
    /// This device has been stopped.
    Halted,
}
