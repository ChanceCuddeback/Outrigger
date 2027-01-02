//! The angle of the ankle, from an IMU on the foot and one on the shank.
//!
//! An IMU does not know how it was strapped on. So there are two steps:
//!
//! 1. [`FindHinge`] watches a few steps. A walking leg mostly turns around one axis, that of the ankle and the knee. It finds that
//!    axis in the readings of both IMUs, and which way is forward.
//! 2. [`JointAngle`] works out how far both are tilted around that axis. The difference is the angle of the ankle.
//!
//! ```
//! use outrigger::ankle::{FindHinge, JointAngle};
//!
//! let mut find = FindHinge::new();
//! // Call `find.add(&[foot, shank])` for about 10 s of walking.
//! # let hinge = find.hinge();
//! if let Some(hinge) = find.hinge() {
//!     let mut ankle = JointAngle::new(hinge);
//!     // Call `ankle.step(&[foot, shank], time)` for each reading, and `ankle.stand()` once while standing upright.
//! }
//! ```
//!
//! # What does not work
//!
//! - It takes the ankle for a plain hinge whose axis is that around which the leg swings. A foot that rolls to the side adds an error.
//! - Where 0 is, nobody can tell from walking. Until [`JointAngle::stand`], it is somewhere in the middle of the movement.
//! - While somebody walks, all angles are off by a few degrees that hardly change. The shank is never quite calm, and its push looks
//!   like a tilt. On a made-up leg, it was up to 6° for a brisk walk, and 1° for a slow one.
//! - If an IMU slips, the hinge has to be found again.
//! - On recordings of one healthy person, it was off by 5.4° (RMS) on a treadmill, after the average was taken away. It has not been tried on the
//!   sensors of a device.

use trimline::{
    imu::{GRAVITY, Imu},
    nalgebra::{ComplexField, Matrix3, RealField, UnitQuaternion, Vector3},
    skeg::{Controller, Elapsed},
};

/// How two IMUs sit on foot and shank.
///
/// All directions are as that IMU sees them, and have a length of 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hinge {
    /// The axis on the foot. Turning around it, counterclockwise if you look at its tip, lifts the toes.
    pub on_foot: Vector3<f32>,
    /// The axis on the shank. Turning around it the same way swings the ankle forward.
    pub on_shank: Vector3<f32>,
    /// Which direction is up on the foot when the ankle is at 0.
    pub foot_up: Vector3<f32>,
    /// Which direction is up on the shank when the ankle is at 0.
    pub shank_up: Vector3<f32>,
}

/// Finds out how the IMUs sit, while somebody walks.
///
/// Walk straight ahead for about 10 s. It forgets nothing, so start with a new one if an IMU was moved.
#[derive(Clone, Copy, Debug, Default)]
pub struct FindHinge {
    foot: Turns,
    shank: Turns,
    /// Which axes of both turn together.
    together: Matrix3<f32>,
    count: f32,
}

/// What one IMU has seen, as averages.
#[derive(Clone, Copy, Debug, Default)]
struct Turns {
    /// Around which axes it turns, in rad²/s².
    spread: Matrix3<f32>,
    /// The way of the fast turns, in rad³/s³.
    fast: Vector3<f32>,
    /// What pushes on average. Over whole steps, that is gravity.
    push: Vector3<f32>,
}

/// So many readings are needed at least: a second or more, however fast the IMU is.
const FEWEST: f32 = 400.0;
/// A leg that walks turns faster than this on average, in rad²/s². (A standard deviation of 0.7 rad/s)
const WALKING: f32 = 0.5;
/// So many times more it has to turn around the hinge than around any other axis, in rad²/s².
const CLEAR: f32 = 4.0;

impl Turns {
    /// `share` is how much this reading counts.
    fn add(&mut self, imu: &Imu<f32>, share: f32) {
        self.spread += (imu.gyro * imu.gyro.transpose() - self.spread) * share;
        self.fast += (imu.gyro * imu.gyro.norm_squared() - self.fast) * share;
        self.push += (imu.accel - self.push) * share;
    }

    /// The axis around which it turns most, one way or the other.
    fn axis(&self) -> Option<Vector3<f32>> {
        let turns = self.spread.symmetric_eigen();
        let most = turns.eigenvalues.imax();
        let rest = turns.eigenvalues.sum() - turns.eigenvalues[most];
        let clear = turns.eigenvalues[most] > WALKING && turns.eigenvalues[most] > CLEAR * rest;
        clear.then(|| turns.eigenvectors.column(most).normalize())
    }
}

impl FindHinge {
    /// Has seen nothing yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Watches one reading of foot and shank, taken at the same time. It skips readings that make no sense, such as NaN.
    pub fn add(&mut self, [foot, shank]: &[Imu<f32>; 2]) {
        let sane = |imu: &Imu<f32>| {
            imu.gyro
                .iter()
                .chain(&imu.accel)
                .all(ComplexField::is_finite)
        };
        if !(sane(foot) && sane(shank)) {
            return;
        }
        self.count += 1.0;
        let share = 1.0 / self.count;
        self.foot.add(foot, share);
        self.shank.add(shank, share);
        self.together += (shank.gyro * foot.gyro.transpose() - self.together) * share;
    }

    /// How the IMUs sit. `None` if it has not seen enough, or if this was not walking.
    ///
    /// A leg swings forward faster than backward, because it is in the air for a shorter time than on the floor. That tells
    /// which way is forward.
    #[must_use]
    pub fn hinge(&self) -> Option<Hinge> {
        if self.count < FEWEST {
            return None;
        }
        let (mut on_foot, mut on_shank) = (self.foot.axis()?, self.shank.axis()?);
        if on_shank.dot(&self.shank.fast) < 0.0 {
            on_shank = -on_shank;
        }
        if on_shank.dot(&(self.together * on_foot)) < 0.0 {
            on_foot = -on_foot;
        }
        Some(Hinge {
            on_foot,
            on_shank,
            foot_up: self.foot.push.try_normalize(1.0)?,
            shank_up: self.shank.push.try_normalize(1.0)?,
        })
    }
}

/// How the ankle and the shank are turned. Angles are in rad, and rates in rad/s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ankle {
    /// The angle of the ankle. Toes up is positive.
    pub angle: f32,
    /// How fast that changes.
    pub rate: f32,
    /// How far the shank is tilted. Positive if the ankle is in front of the knee.
    pub shank_tilt: f32,
    /// How fast the foot and the shank turn, for [`Steps`](crate::steps::Steps).
    pub turning: [f32; 2],
}

/// Works out the angle of a joint from the IMUs on both sides of it. See the [module docs](self).
///
/// The input is a reading of foot and shank, taken at the same time. Both need at least 100 readings per second.
///
/// # How it works
///
/// Each gyroscope is summed up around the hinge. That is precise for a second or so, and then drifts. An accelerometer feels which
/// way is up, but only while nothing else pushes. In each step, there is such a moment: the foot lies on the floor, and the shank
/// moves slowly over it. So the calmer an IMU is, the more its accelerometer counts. That also shows what the gyroscope reads when
/// it does not turn.
///
/// Trimline's [`AttitudeFilter`](trimline::attitude::AttitudeFilter) suits most things that move. But on a leg that walks, the
/// push of each step tilts it by several degrees.
#[derive(Clone, Copy, Debug)]
pub struct JointAngle {
    hinge: Hinge,
    state: JointAngleState,
}

/// What [`JointAngle`] remembers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointAngleState {
    /// `None` before the first reading.
    known: Option<[Tilt; 2]>,
}

/// How far one IMU is tilted around the hinge.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Tilt {
    /// In rad.
    angle: f32,
    /// The last rate, in rad/s, as the gyroscope has it.
    rate: f32,
    /// What the gyroscope reads when it does not turn, in rad/s.
    offset: f32,
    /// How much calm there was so far, in s.
    calm: f32,
}

/// How far from gravity an accelerometer reads while it counts half, in m/s².
const PUSHED: f32 = 1.5;
/// How fast it turns while it counts half, in rad/s.
const TURNING: f32 = 1.0;
/// So many seconds of calm count in the end. Shorter follows the pushes, and longer the drift.
const MEMORY: f32 = 1.0;
/// The same for the offset of the gyroscope.
const OFFSET_MEMORY: f32 = 4.0;
/// After a gap longer than this, in s, it starts anew with the accelerometer.
const LONGEST_GAP: f32 = 0.1;

impl Tilt {
    /// `before` is what was up when the angle was 0. `None` if this is the first reading and it feels no gravity.
    fn step(
        last: Option<&Self>,
        axis: &Vector3<f32>,
        before: &Vector3<f32>,
        imu: &Imu<f32>,
        time: f32,
    ) -> Option<Self> {
        let rate = axis.dot(&imu.gyro);
        let strength = imu.accel.norm();
        let felt =
            (strength.is_finite() && strength > 1.0).then(|| turned(axis, before, &imu.accel));
        let Some(last) = last.filter(|_| time <= LONGEST_GAP) else {
            let offset = last.map_or(0.0, |last| last.offset);
            return Some(Self {
                angle: felt?,
                rate,
                offset,
                calm: 0.0,
            });
        };

        let mut now = Self { rate, ..*last };
        now.angle += (last.rate.midpoint(rate) - last.offset) * time;
        if let Some(felt) = felt {
            let (push, turn) = (
                (strength - GRAVITY as f32) / PUSHED,
                imu.gyro.norm() / TURNING,
            );
            let calm = time / (1.0 + push * push + turn * turn);
            now.calm += calm;
            // At first this is the average so far, and later that of the last seconds.
            let error = wrap(felt - now.angle);
            now.angle += error * calm / now.calm.min(MEMORY);
            now.offset -= error * calm / (MEMORY * OFFSET_MEMORY);
        }
        now.angle = wrap(now.angle);
        Some(now)
    }
}

impl JointAngle {
    /// For IMUs that sit in this way.
    #[must_use]
    pub fn new(hinge: Hinge) -> Self {
        Self {
            hinge,
            state: JointAngleState::default(),
        }
    }

    /// How the IMUs sit, and where 0 is.
    #[must_use]
    pub const fn hinge(&self) -> Hinge {
        self.hinge
    }

    /// How far foot and shank are tilted, in rad. `None` before the first reading.
    #[must_use]
    pub fn tilts(&self) -> Option<[f32; 2]> {
        self.state.known.map(|both| both.map(|tilt| tilt.angle))
    }

    /// How fast foot and shank turn, in rad/s, without the errors of the gyroscopes. `None` before the first reading.
    #[must_use]
    pub fn turning(&self) -> Option<[f32; 2]> {
        self.state
            .known
            .map(|both| both.map(|tilt| tilt.rate - tilt.offset))
    }

    /// How far the shank seems to be tilted by its accelerometer alone, in rad. `None` if that makes no sense.
    ///
    /// It takes everything for gravity that pushes the shank. So it is only good to some degrees while the foot stands, and useless in the swing.
    #[must_use]
    pub fn shank_felt(&self, shank: &Imu<f32>) -> Option<f32> {
        let strength = shank.accel.norm();
        (strength.is_finite() && strength > 1.0)
            .then(|| turned(&self.hinge.on_shank, &self.hinge.shank_up, &shank.accel))
    }

    /// What pushes the IMU on the foot forward and up in the room, without gravity, in m/s². `None` before the first reading.
    ///
    /// Give it the same reading as the last [`step`](Controller::step).
    #[must_use]
    pub fn foot_push(&self, foot: &Imu<f32>) -> Option<[f32; 2]> {
        let [tilt, _] = self.tilts()?;
        let (up, forward) = (
            self.hinge.foot_up,
            self.hinge.foot_up.cross(&self.hinge.on_foot),
        );
        let (x, z) = (foot.accel.dot(&forward), foot.accel.dot(&up));
        let (sin, cos) = ComplexField::sin_cos(tilt);
        Some([x * cos - z * sin, x * sin + z * cos - GRAVITY as f32])
    }

    /// Makes the present angles 0. Call it while the person stands upright and still.
    ///
    /// `false` if there was no reading yet. It changes the [hinge](Self::hinge), so keep that for the next time.
    pub fn stand(&mut self) -> bool {
        self.stand_with(0.0)
    }

    /// The same, but the ankle does not have to be square: `angle` is how far it is bent just now, in rad. Toes up is positive. The foot has to be
    /// flat on level ground, and then the shank leans forward by that angle.
    pub fn stand_with(&mut self, angle: f32) -> bool {
        let Some([foot, shank]) = self.state.known.as_mut().filter(|_| angle.is_finite()) else {
            return false;
        };
        for (tilt, axis, up, now) in [
            (foot, &self.hinge.on_foot, &mut self.hinge.foot_up, 0.0),
            (
                shank,
                &self.hinge.on_shank,
                &mut self.hinge.shank_up,
                -angle,
            ),
        ] {
            *up = UnitQuaternion::new(-axis * (tilt.angle - now)) * *up;
            tilt.angle = now;
        }
        true
    }
}

/// How far something has turned around `axis` if it saw `before` as up, and now sees `now`. From -π to π.
pub(crate) fn turned(axis: &Vector3<f32>, before: &Vector3<f32>, now: &Vector3<f32>) -> f32 {
    // If it turns one way, up seems to turn the other way.
    let sin = axis.dot(&now.cross(before));
    let cos = before.dot(now) - before.dot(axis) * now.dot(axis);
    RealField::atan2(sin, cos)
}

/// The same angle from -π to π.
pub(crate) fn wrap(angle: f32) -> f32 {
    let (sin, cos) = ComplexField::sin_cos(angle);
    RealField::atan2(sin, cos)
}

impl Controller for JointAngle {
    type Scalar = f32;
    type Input = [Imu<f32>; 2];
    type Output = Ankle;
    type State = JointAngleState;

    /// Uses a reading of both. `None` if a gyroscope or the time makes no sense, such as NaN. An accelerometer that makes no sense
    /// is not used, and only matters for the first reading.
    fn step(&mut self, [foot, shank]: &[Imu<f32>; 2], time: Elapsed<f32>) -> Option<Ankle> {
        let sane = |imu: &Imu<f32>| imu.gyro.iter().all(ComplexField::is_finite);
        if !(sane(foot) && sane(shank) && time.is_valid()) {
            return None;
        }
        let Hinge {
            on_foot,
            on_shank,
            foot_up,
            shank_up,
        } = &self.hinge;
        let last = self.state.known.as_ref();
        let foot = Tilt::step(
            last.map(|last| &last[0]),
            on_foot,
            foot_up,
            foot,
            time.since_last,
        )?;
        let shank = Tilt::step(
            last.map(|last| &last[1]),
            on_shank,
            shank_up,
            shank,
            time.since_last,
        )?;
        self.state.known = Some([foot, shank]);
        let turning = [foot, shank].map(|tilt| tilt.rate - tilt.offset);
        Some(Ankle {
            angle: wrap(foot.angle - shank.angle),
            rate: turning[0] - turning[1],
            shank_tilt: shank.angle,
            turning,
        })
    }

    fn state(&self) -> JointAngleState {
        self.state
    }

    fn restore(&mut self, state: JointAngleState) {
        self.state = state;
    }
}
