//! How the foot is tilted against gravity, from one IMU and the floor.
//!
//! An accelerometer feels gravity and every push at once, so on its own it is only right while nothing pushes. [`ankle`](crate::ankle) waits for such moments.
//! This filter knows more: **the ball of the foot stands still while it is on the floor.** So during a whole step, it knows how fast the IMU really is, because
//! the foot can only turn around the ball. If the speed that the accelerometer sums up to is another one, then gravity was taken off in a wrong direction, and
//! that shows how far the tilt is off.
//!
//! ```
//! use outrigger::{ankle::Hinge, tilt::FootTilt};
//! use trimline::{imu::Imu, nalgebra::Vector3, skeg::Elapsed};
//!
//! let (axis, up) = (-Vector3::y(), Vector3::z());
//! let hinge = Hinge { on_foot: axis, on_shank: axis, foot_up: up, shank_up: up };
//! // The IMU sits 7 cm behind the ball of the foot, and 2 cm above it.
//! let mut tilt = FootTilt::new(&hinge, [-0.07, 0.02]);
//! let still = Imu { gyro: Vector3::zeros(), accel: Vector3::new(0.0, 0.0, 9.81) };
//! let now = tilt.step(&still, 1.0, Elapsed::seconds(0.002)).unwrap();
//! assert!(now.angle.abs() < 1e-3);
//! ```
//!
//! # How it works
//!
//! It is an error-state Kalman filter: [`skeg::kalman`](trimline::skeg::kalman) keeps an estimate and how large the errors of it may be. There are four numbers: the
//! tilt, what the gyroscope reads when it does not turn, and the speed of the IMU forward and up.
//!
//! 1. **The IMU moves it on.** The gyroscope turns the tilt, and the accelerometer without gravity changes the speed. A hard push makes the speed less sure,
//!    because a heel that lands is over before 500 readings per second have seen it well.
//! 2. **The ball stands.** Then the speed has to be that of a foot that turns around it. How surely it stands goes from 0 to 1.
//! 3. **Gravity.** What the accelerometer feels is up, more or less. This counts little, and even less while something pushes or turns. But it is always there,
//!    so the filter cannot run away if nobody knows where the floor is.
//!
//! # How exact it is
//!
//! See `python/README.md` in the repository.
//!
//! # What does not work
//!
//! - It only knows the tilt around the hinge of the ankle. A foot that rolls to the side adds an error.
//! - A ball that slides on ice looks like one that stands.
//! - On something that moves, such as an escalator that speeds up, the ball does not stand still.

use trimline::{
    imu::{GRAVITY, Imu},
    nalgebra::{
        ComplexField, Matrix1x4, Matrix2, Matrix2x4, Matrix4, UnitQuaternion, Vector1, Vector2,
        Vector3, Vector4,
    },
    skeg::{
        Elapsed,
        kalman::{Estimate, Offset, Prediction, RootEstimate, Step},
    },
};

use crate::ankle::{Hinge, turned, wrap};

/// How the foot is tilted, and what moves it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tilted {
    /// How far the toes are up against the floor on which somebody stood, in rad.
    pub angle: f32,
    /// How fast that changes, in rad/s, without the error of the gyroscope.
    pub rate: f32,
    /// What pushes the IMU forward and up in the room, without gravity, in m/s².
    pub push: [f32; 2],
}

/// Works out the tilt of one foot. See the [module docs](self).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FootTilt {
    axis: Vector3<f32>,
    /// What is up for the IMU while the foot is flat.
    up: Vector3<f32>,
    /// From the ball to the IMU, forward and up while the foot is flat, in m.
    arm: [f32; 2],
    /// Tilt in rad, offset of the gyroscope in rad/s, and speed forward and up in m/s. `None` before the first reading.
    known: Option<RootEstimate<f32, 4>>,
}

/// How much the tilt drifts, in rad after 1 s, and the offset of the gyroscope, in rad/s after 1 s.
const DRIFTS: f32 = 0.001;
const WANDERS: f32 = 0.001;
/// How much the speed drifts, in m/s after 1 s, and more for each m/s² by which the push differs from gravity.
const SLIDES: f32 = 0.01;
const SHAKES: f32 = 0.1;
/// How well the ball stands, in m/s, and for how long an error of that stays the same, in s.
const STANDS: f32 = 0.02;
const STANDS_ALIKE: f32 = 0.02;
/// If the ball stands less surely than this, from 0 to 1, that does not count.
const UNSURE: f32 = 0.02;
/// How far off gravity the push is in a calm moment, in m/s², and for how long it stays the same, in s.
const PUSHED: f32 = 0.8;
const PUSHED_ALIKE: f32 = 0.1;
/// How little is known at the start: the tilt in rad, the offset in rad/s, and the speed in m/s.
const START: [f32; 3] = [0.3, 0.02, 1.0];
/// And how well while somebody stands: the tilt in rad and the speed in m/s.
const STOOD: [f32; 2] = [0.01, 0.01];
/// After a longer gap than this, in s, it starts anew, but it still knows the offset.
const LONGEST_GAP: f32 = 0.1;

impl FootTilt {
    /// For an IMU that sits on the foot like this. `arm` goes from the ball of the foot to the IMU, forward and up while the foot is flat, in m.
    #[must_use]
    pub const fn new(hinge: &Hinge, arm: [f32; 2]) -> Self {
        Self {
            axis: hinge.on_foot,
            up: hinge.foot_up,
            arm,
            known: None,
        }
    }

    /// How far the toes are up, in rad. `None` before the first reading.
    #[must_use]
    pub fn angle(&self) -> Option<f32> {
        self.known.map(|known| wrap(known.estimate().mean[0]))
    }

    /// Forgets how the foot is tilted and moves, such as after bad readings. It still knows where 0 is.
    pub const fn forget(&mut self) {
        self.known = None;
    }

    /// Says that the foot is flat now, and does not move. `false` if there was no reading yet.
    pub fn stand(&mut self) -> bool {
        let Some(known) = &self.known else {
            return false;
        };
        let Estimate { mean, covariance } = *known.estimate();
        self.up = turn_around(&self.axis, &self.up, -mean[0]);
        let [tilt, speed] = STOOD.map(|sigma| sigma * sigma);
        self.known = Some(RootEstimate::new(Estimate::new(
            Vector4::new(0.0, mean[1], 0.0, 0.0),
            Matrix4::from_diagonal(&Vector4::new(tilt, covariance[(1, 1)], speed, speed)),
        )));
        true
    }

    /// Uses one reading. `stands` says from 0 to 1 how surely the ball of the foot stands on the floor.
    ///
    /// `None` if a number or the time makes no sense, such as NaN. Then nothing is remembered.
    pub fn step(&mut self, imu: &Imu<f32>, stands: f32, time: Elapsed<f32>) -> Option<Tilted> {
        let mut numbers = imu.gyro.iter().chain(&imu.accel).chain([&stands]);
        if !(numbers.all(ComplexField::is_finite) && time.is_valid()) {
            return None;
        }
        let (rate, strength) = (self.axis.dot(&imu.gyro), imu.accel.norm());
        let felt = turned(&self.axis, &self.up, &imu.accel);
        let seconds = time.since_last;
        let gap = seconds > LONGEST_GAP;
        let mut known = match self.known {
            Some(known) if !gap => {
                let step = self.moves(&known.estimate().mean, imu, seconds);
                known.moved(&step)
            }
            lost => {
                let [tilt, offset, speed] = START.map(|sigma| sigma * sigma);
                let mean = lost.map_or(0.0, |known| known.estimate().mean[1]);
                RootEstimate::new(Estimate::new(
                    Vector4::new(felt, mean, 0.0, 0.0),
                    Matrix4::from_diagonal(&Vector4::new(tilt, offset, speed, speed)),
                ))
            }
        };

        if seconds > 0.0 && !gap {
            if stands > UNSURE {
                let (off, slope) = self.rolls(&known.estimate().mean, rate);
                let sigma = STANDS / stands.min(1.0);
                known = Prediction::from_root(&known)
                    .correct(
                        -off,
                        slope,
                        Matrix2::identity() * (sigma * sigma * STANDS_ALIKE / seconds),
                        &mut Offset::default(),
                    )
                    .known();
            }
            let state = known.estimate().mean;
            let turns = rate - state[1];
            let off = PUSHED + (strength - GRAVITY as f32).abs() + turns * turns;
            let sigma = off / GRAVITY as f32;
            known = Prediction::from_root(&known)
                .correct(
                    Vector1::new(wrap(felt - state[0])),
                    Matrix1x4::new(1.0, 0.0, 0.0, 0.0),
                    Vector1::new(sigma * sigma * PUSHED_ALIKE / seconds),
                    &mut Offset::default(),
                )
                .known();
        }
        self.known = Some(known);
        let state = known.estimate().mean;
        let [ahead, up] = turn(self.sees(imu), state[0]);
        Some(Tilted {
            angle: wrap(state[0]),
            rate: rate - state[1],
            push: [ahead, up - GRAVITY as f32],
        })
    }

    /// What the accelerometer feels forward and up on the foot, in m/s².
    fn sees(&self, imu: &Imu<f32>) -> [f32; 2] {
        [
            imu.accel.dot(&self.up.cross(&self.axis)),
            imu.accel.dot(&self.up),
        ]
    }

    /// How much faster the IMU moves than that of a foot that turns around its ball, and how that changes with the state.
    fn rolls(&self, state: &Vector4<f32>, rate: f32) -> (Vector2<f32>, Matrix2x4<f32>) {
        let ([x, z], turns) = (turn(self.arm, state[0]), rate - state[1]);
        (
            Vector2::new(state[2] + turns * z, state[3] - turns * x),
            Matrix2x4::new(turns * x, -z, 1.0, 0.0, turns * z, x, 0.0, 1.0),
        )
    }

    /// How the state goes on by the IMU alone, and how much less sure it gets.
    fn moves(&self, state: &Vector4<f32>, imu: &Imu<f32>, seconds: f32) -> Step<f32, 4> {
        let tilt = state[0] + (self.axis.dot(&imu.gyro) - state[1]) * seconds;
        let [ahead, up] = turn(self.sees(imu), tilt);
        let mut transition = Matrix4::identity();
        transition[(0, 1)] = -seconds;
        // A foot that is tilted more than thought feels gravity somewhere else.
        transition[(2, 0)] = -up * seconds;
        transition[(3, 0)] = ahead * seconds;
        let shaken = SHAKES * (imu.accel.norm() - GRAVITY as f32);
        let slides = SLIDES * SLIDES + shaken * shaken;
        Step {
            state: Vector4::new(
                tilt,
                state[1],
                state[2] + ahead * seconds,
                state[3] + (up - GRAVITY as f32) * seconds,
            ),
            transition,
            noise: Matrix4::from_diagonal(&Vector4::new(
                DRIFTS * DRIFTS,
                WANDERS * WANDERS,
                slides,
                slides,
            )) * seconds,
        }
    }
}

/// Turns forward and up by `tilt`, in rad. If the toes go up, forward becomes up.
fn turn([x, z]: [f32; 2], tilt: f32) -> [f32; 2] {
    let (sin, cos) = ComplexField::sin_cos(tilt);
    [x * cos - z * sin, x * sin + z * cos]
}

/// Turns a direction around an axis.
fn turn_around(axis: &Vector3<f32>, direction: &Vector3<f32>, angle: f32) -> Vector3<f32> {
    UnitQuaternion::new(axis * angle) * direction
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Slightly wrong ones would hardly show in the tilt.
    #[test]
    fn both_derivatives_are_right() {
        let hinge = Hinge {
            on_foot: -Vector3::y(),
            on_shank: -Vector3::y(),
            foot_up: Vector3::z(),
            shank_up: Vector3::z(),
        };
        let filter = FootTilt::new(&hinge, [-0.07, 0.03]);
        let imu = Imu {
            gyro: Vector3::new(0.1, -4.0, 0.2),
            accel: Vector3::new(6.0, 1.0, 14.0),
        };
        let (state, rate, seconds) = (Vector4::new(-0.4, 0.05, 0.3, -0.2), 4.0, 0.01);
        let (moves, rolls) = (
            filter.moves(&state, &imu, seconds),
            filter.rolls(&state, rate),
        );
        for k in 0..4 {
            let near = |by: f32| {
                let mut near = state;
                near[k] += by;
                (
                    filter.moves(&near, &imu, seconds).state,
                    filter.rolls(&near, rate).0,
                )
            };
            let (after, before) = (near(0.01), near(-0.01));
            let error = (after.0 - before.0) / 0.02 - moves.transition.column(k);
            assert!(error.norm() < 0.002, "{k}: {error}");
            let error = (after.1 - before.1) / 0.02 - rolls.1.column(k);
            assert!(error.norm() < 0.002, "{k}: {error}");
        }
    }
}
