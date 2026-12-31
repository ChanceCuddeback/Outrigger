//! The angle of a joint from what both sides of it feel, while they move.
//!
//! An accelerometer cannot tell a push from gravity. That is why [`JointAngle`](crate::ankle::JointAngle) waits for calm moments, and on a leg that walks,
//! there are few. But for the angle **between** two parts, nobody has to know which way is up. Both parts touch at the joint, so the joint gives both the
//! same push, whatever that is. One IMU sees it from one side and the other IMU from the other side. The angle between these two views is the angle of
//! the joint.
//!
//! ```
//! use outrigger::{ankle::Hinge, joint::{Places, SharedJoint}};
//! use trimline::{imu::Imu, nalgebra::Vector3, skeg::Elapsed};
//!
//! let (axis, up) = (-Vector3::y(), Vector3::z());
//! let hinge = Hinge { on_foot: axis, on_shank: axis, foot_up: up, shank_up: up };
//! let places = Places { foot: Vector3::new(0.06, 0.0, -0.06), shank: Vector3::new(0.0, 0.0, 0.19) };
//! let mut joint = SharedJoint::new(hinge, places);
//! // Both feel the same push forward, on top of gravity.
//! let imu = Imu { gyro: Vector3::zeros(), accel: Vector3::new(3.0, 0.0, 9.8) };
//! let angle = joint.step(&[imu, imu], Elapsed::seconds(0.002)).unwrap();
//! assert!(angle.abs() < 1e-3);
//! ```
//!
//! # How it works
//!
//! 1. **The push at the joint.** An IMU beside a joint feels more than the joint does, because it goes around it. What it feels on top follows from its
//!    gyroscope and its [place](Places), and gets taken off.
//! 2. **The angle between both views** of that push. It never drifts, but it is noisy.
//! 3. **The gyroscopes** say how the angle changes from moment to moment. That is smooth, but drifts. Within some tenths of a s, the angle follows the
//!    second step.
//!
//! The push counts less if it is weak, much stronger than gravity, or far off what is expected. A heel that lands rings through both parts in different
//! ways, for some ms.
//!
//! The method is by Seel, Raisch and Schauer (2014), <https://doi.org/10.3390/s140406891>.
//!
//! # How exact it is
//!
//! On 126 simulated walks with the errors of real sensors, it was 0.5° to 0.6° off (RMS), and never more than 2.9°. `python/README.md` in the repository says
//! more, and compares it with Kalman filters. With real sensors on a leg, Seel and others were 0.8° off on a prosthesis, and 1.6° on skin.
//!
//! # What does not work
//!
//! - **It does not know which way is up,** only the angle between both parts.
//! - Both parts have to be stiff between the IMU and the joint. A strap on skin is not.
//! - The places of the IMUs have to be right to about a cm.
//! - If the axis of the joint points up, or if nothing pushes, as in free fall, there is only the gyroscope.

use trimline::{
    imu::{GRAVITY, Imu},
    nalgebra::{ComplexField, Vector3},
    skeg::Elapsed,
};

use crate::ankle::{Hinge, turned, wrap};

/// Where the IMUs sit: from any point of the axis to each of them, along the axes of that IMU, in m. It has to be the same point for both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Places {
    /// The IMU on the foot.
    pub foot: Vector3<f32>,
    /// The IMU on the shank.
    pub shank: Vector3<f32>,
}

/// Works out the angle of a joint from both sides of it. See the [module docs](self).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SharedJoint {
    hinge: Hinge,
    places: [Vector3<f32>; 2],
    /// How far the angle was off when somebody said where it is, in rad.
    zero: f32,
    /// `None` before the first reading.
    known: Option<Known>,
}

/// What it remembers from reading to reading.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Known {
    /// Of the joint, before the zero, in rad.
    angle: f32,
    /// How much faster the gyroscopes turn against each other than the joint does, in rad/s.
    offset: f32,
    /// What the gyroscopes read last.
    turned: [Vector3<f32>; 2],
    /// What pushes the joint, as each IMU sees it, after each of two low passes.
    pushes: [[Vector3<f32>; 2]; 2],
    /// How far the angle moves on while the pushes pass each of them, in rad.
    behind: [f32; 2],
    /// How much good push there was so far, in s.
    seen: f32,
}

/// The pushes pass two low passes with this time constant, in s, because the change of a gyroscope's reading is noisy.
const SMOOTH: f32 = 0.01;
/// The angle follows the pushes within this time, in s, and at first faster than that.
const FOLLOWS: f32 = 0.25;
const FASTEST: f32 = 0.02;
/// The offset of the gyroscopes follows within this time, in s.
const OFFSET_FOLLOWS: f32 = 60.0;
/// A push counts half if it is this much stronger or weaker than gravity, as a share of gravity.
const SHAKEN: f32 = 0.5;
/// It counts half if the angle is off by so much from what is expected, in rad, once there was so much good push, in s.
const ODD: f32 = 0.09;
const SETTLED: f32 = 1.0;
/// After a longer gap than this, in s, it starts anew.
const LONGEST_GAP: f32 = 0.1;

impl SharedJoint {
    /// For IMUs that sit in this way. The angle is 0 where both ways up of the hinge are the same direction.
    #[must_use]
    pub const fn new(hinge: Hinge, places: Places) -> Self {
        Self {
            hinge,
            places: [places.foot, places.shank],
            zero: 0.0,
            known: None,
        }
    }

    /// The angle of the joint, in rad. Toes up is positive. `None` before the first reading.
    #[must_use]
    pub fn angle(&self) -> Option<f32> {
        self.known.map(|known| wrap(known.angle - self.zero))
    }

    /// Says that the joint is at this angle now, in rad. `false` if that makes no sense, or if there was no reading yet.
    pub fn stand(&mut self, angle: f32) -> bool {
        let Some(known) = self.known.filter(|_| angle.is_finite()) else {
            return false;
        };
        self.zero = wrap(known.angle - angle);
        true
    }

    /// Uses a reading of foot and shank, taken at the same time, and gives the [angle](Self::angle). At least 200 readings per second are good.
    ///
    /// `None` if a reading or the time makes no sense, such as NaN. Then nothing is remembered.
    pub fn step(&mut self, imus: &[Imu<f32>; 2], time: Elapsed<f32>) -> Option<f32> {
        let sane = |imu: &Imu<f32>| {
            let mut parts = imu.gyro.iter().chain(&imu.accel);
            parts.all(ComplexField::is_finite)
        };
        if !(imus.iter().all(sane) && time.is_valid()) {
            return None;
        }
        let seconds = time.since_last;
        let turned = imus.map(|imu| imu.gyro);
        let last = self.known.filter(|_| seconds <= LONGEST_GAP);
        let mut now = last.unwrap_or_else(|| Known {
            angle: 0.0,
            offset: self.known.map_or(0.0, |known| known.offset),
            turned,
            pushes: imus.map(|imu| [imu.accel; 2]),
            behind: [0.0; 2],
            seen: 0.0,
        });

        let share = seconds / (seconds + SMOOTH);
        for (i, imu) in imus.iter().enumerate() {
            // It turns around the joint, faster and faster, and gets pulled inward.
            let faster = if seconds > 0.0 {
                (imu.gyro - now.turned[i]) / seconds
            } else {
                Vector3::zeros()
            };
            let arm = &self.places[i];
            let around = faster.cross(arm) + imu.gyro.cross(&imu.gyro.cross(arm));
            let [first, second] = &mut now.pushes[i];
            *first += (imu.accel - around - *first) * share;
            *second += (*first - *second) * share;
        }
        now.turned = turned;
        let [foot, shank] = now.pushes.map(|[_, push]| push);
        let seen = wrap(self.tilt(0, &foot) - self.tilt(1, &shank));

        // The pushes come late, so they are compared with the angle of then.
        let Hinge {
            on_foot, on_shank, ..
        } = &self.hinge;
        let moved = (on_foot.dot(&turned[0]) - on_shank.dot(&turned[1]) - now.offset) * seconds;
        now.angle = last.map_or(seen, |last| last.angle + moved);
        let first = now.behind[0] + if last.is_some() { moved } else { 0.0 };
        now.behind[1] = (now.behind[1] + share * first) * (1.0 - share);
        now.behind[0] = first * (1.0 - share);
        let error = wrap(seen - (now.angle - now.behind[0] - now.behind[1]));

        let [foot, shank] = [foot, shank].map(|push| push.norm() / GRAVITY as f32);
        let weak = foot.min(shank).min(1.0);
        let shaken = (foot - 1.0) / SHAKEN;
        let mut counts = weak * weak / (1.0 + shaken * shaken) * seconds;
        now.seen += counts;
        if now.seen > SETTLED {
            let odd = error / ODD;
            counts /= 1.0 + odd * odd;
        }
        now.angle = wrap(now.angle + error * counts / now.seen.clamp(FASTEST, FOLLOWS));
        now.offset -= error * counts / (FOLLOWS * OFFSET_FOLLOWS);
        self.known = Some(now);
        self.angle()
    }

    /// How far one part is tilted against the push, around the hinge, in rad.
    fn tilt(&self, part: usize, push: &Vector3<f32>) -> f32 {
        let (axis, up) = if part == 0 {
            (&self.hinge.on_foot, &self.hinge.foot_up)
        } else {
            (&self.hinge.on_shank, &self.hinge.shank_up)
        };
        turned(axis, up, push)
    }
}
