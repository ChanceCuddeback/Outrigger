//! A leg that walks by a formula, so that everything about it is known.
//!
//! It is **not a person**. It walks straight ahead in a plane, each step is like the last one, and nothing shakes. What works
//! on it may fail on people. What fails on it is broken.

use core::f64::consts::PI;

use trimline::{
    Rotation,
    imu::{GRAVITY, Imu},
    nalgebra::Vector3,
};

/// How the leg walks. A stride starts when the heel touches the floor.
#[derive(Clone, Copy, Debug)]
pub struct Walker {
    /// How long a stride takes, in s.
    pub stride: f64,
    /// How large the movements are. 1 is a brisk walk, and 0.5 a slow one.
    pub size: f64,
}

/// The leg at one moment.
#[derive(Clone, Copy, Debug)]
pub struct Leg {
    /// How far the foot is turned from level, in rad. Toes up is positive.
    pub foot: f64,
    /// How far the shank is turned from upright, in rad. Positive if the ankle is in front of the knee.
    pub shank: f64,
    /// How fast the foot turns, in rad/s.
    pub foot_rate: f64,
    /// How fast the shank turns, in rad/s.
    pub shank_rate: f64,
}

/// When the toes leave the floor, as a share of the stride.
pub const TOE_OFF: f64 = 0.6;

/// Movements of the foot and of the shank: when they start and end, as a share of the stride, and how far they go, in rad.
///
/// The foot begins to turn with the toes down a moment before the heel touches the floor, and never stops in the air. People do that.
const FOOT: [[f64; 3]; 3] = [[-0.34, 0.0, 1.3], [-0.05, 0.08, -0.35], [0.35, 0.66, -0.95]];
const SHANK: [[f64; 3]; 2] = [[-0.03, 0.66, -1.1], [0.66, 0.97, 1.1]];

/// Goes smoothly from 0 to 1, and its slope.
fn ease(x: f64) -> [f64; 2] {
    let x = x.clamp(0.0, 1.0);
    [
        x - (2.0 * PI * x).sin() / (2.0 * PI),
        1.0 - (2.0 * PI * x).cos(),
    ]
}

impl Walker {
    /// Angles and rates at a time in s. The first strike is at 0.
    #[must_use]
    pub fn leg(&self, time: f64) -> Leg {
        let phase = (time / self.stride).rem_euclid(1.0);
        let sum = |moves: &[[f64; 3]]| {
            let mut out = [0.0; 2];
            // A movement may start before the stride does, so also look at the next one.
            for shift in [0.0, 1.0] {
                for [from, to, by] in moves {
                    let [way, slope] = ease((phase - shift - from) / (to - from));
                    out[0] += self.size * by * way;
                    out[1] += self.size * by * slope / ((to - from) * self.stride);
                }
            }
            out
        };
        let ([foot, foot_rate], [shank, shank_rate]) = (sum(&FOOT), sum(&SHANK));
        Leg {
            // Level while it is flat on the floor, after the first two movements.
            foot: foot - 0.95 * self.size,
            shank: shank + 0.4 * self.size,
            foot_rate,
            shank_rate,
        }
    }

    /// What IMUs on foot and shank read, without noise. Their x points forward and their z up when both stand level.
    #[must_use]
    pub fn imus(&self, time: f64) -> [Imu<f64>; 2] {
        // Where the ankle is, and an IMU at some distance from it.
        let place = |time: f64, shank: bool| {
            let (phase, count) = (
                (time / self.stride).rem_euclid(1.0),
                (time / self.stride).div_euclid(1.0),
            );
            let way = ease((phase - TOE_OFF) / (1.0 - TOE_OFF))[0];
            let lift = 0.1 * self.size * (PI * way).sin().powi(2);
            let ankle = Vector3::new(1.3 * self.size * (count + way), 0.0, 0.1 + lift);
            let leg = self.leg(time);
            let (angle, arm) = if shank {
                (leg.shank, [0.03, 0.18])
            } else {
                (leg.foot, [0.09, -0.03])
            };
            let (sin, cos) = angle.sin_cos();
            ankle
                + Vector3::new(
                    arm[0] * cos - arm[1] * sin,
                    0.0,
                    arm[0] * sin + arm[1] * cos,
                )
        };
        let leg = self.leg(time);
        [
            (false, leg.foot, leg.foot_rate),
            (true, leg.shank, leg.shank_rate),
        ]
        .map(|(shank, angle, rate)| {
            let h = 1e-4;
            let [before, now, after] = [-h, 0.0, h].map(|dt| place(time + dt, shank));
            let push = (before + after - now * 2.0) / (h * h) + Vector3::z() * GRAVITY;
            let (sin, cos) = angle.sin_cos();
            Imu {
                // Toes up is a turn from x to z, and that is backwards around y.
                gyro: Vector3::new(0.0, -rate, 0.0),
                accel: Vector3::new(
                    push.x * cos + push.z * sin,
                    0.0,
                    push.z * cos - push.x * sin,
                ),
            }
        })
    }
}

/// What an IMU reads that is mounted in another way.
#[must_use]
pub fn mounted(imu: &Imu<f64>, how: &Rotation<f64>) -> Imu<f64> {
    Imu {
        gyro: how.act(&imu.gyro),
        accel: how.act(&imu.accel),
    }
}

/// Random numbers that are the same each time. (`SplitMix64`)
#[derive(Clone, Debug)]
pub struct Dice(pub u64);

impl Dice {
    /// From -1 to 1.
    pub fn even(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        (z ^ (z >> 31)) as f64 / u64::MAX as f64 * 2.0 - 1.0
    }

    /// Like the noise of a sensor, with a standard deviation of 1.
    pub fn noise(&mut self) -> f64 {
        // The sum of 12 even numbers is close enough to a bell curve.
        (0..12).map(|_| self.even()).sum::<f64>() / 2.0
    }
}

/// A leg whose foot really rolls: it lands on the heel, lies flat, and turns around the ball before it flies to the next place.
///
/// All of it is a formula. The torque of the ankle is not a part of it.
#[derive(Clone, Copy, Debug)]
pub struct Roller {
    /// How far heel and ball are in front of the ankle, in m. The heel is behind it, so it is negative.
    pub heel: f64,
    /// See `heel`.
    pub ball: f64,
    /// How far the ankle is above the sole, in m.
    pub height: f64,
    /// Where the IMU of the foot is: in front of the ankle and above it, in m.
    pub imu: [f64; 2],
    /// How far the ground goes up, in rad.
    pub slope: f64,
    /// How long a stride is, in m.
    pub length: f64,
}

/// What touches the floor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Touch {
    /// Nothing.
    Air,
    /// Only the heel.
    Heel,
    /// All of the sole.
    Flat,
    /// Only the ball.
    Ball,
}

/// When things happen, in s after the heel has landed. The next stride begins after the last one.
pub const ROLLS: [f64; 4] = [0.10, 0.42, 0.64, 1.10];

impl Roller {
    /// Turns a place on the foot into one relative to the ankle.
    fn turned([x, z]: [f64; 2], angle: f64) -> [f64; 2] {
        let (sin, cos) = angle.sin_cos();
        [cos * x - sin * z, sin * x + cos * z]
    }

    /// The ankle in m, the tilt of the foot in rad, and what touches the floor.
    #[must_use]
    pub fn foot(&self, time: f64) -> ([f64; 2], f64, Touch) {
        let [flat, lifts, flies, stride] = ROLLS;
        let count = (time / stride).floor();
        let t = time - count * stride;
        // The tilt when it lands and when it leaves.
        let (lands, leaves) = (0.3, -0.7);
        // The ankle, if this point of the foot stays where it is.
        let around = |point: f64, tilt: f64, count: f64| {
            let there = count * self.length + point;
            let place = Self::turned([there, 0.0], self.slope);
            let arm = Self::turned([point, -self.height], self.slope + tilt);
            [place[0] - arm[0], place[1] - arm[1]]
        };
        let way = |from: f64, to: f64| ease((t - from) / (to - from))[0];
        let (ankle, tilt, touch) = if t < flat {
            let tilt = lands * (1.0 - way(0.0, flat));
            (around(self.heel, tilt, count), tilt, Touch::Heel)
        } else if t < lifts {
            (around(self.ball, 0.0, count), 0.0, Touch::Flat)
        } else if t < flies {
            // It turns fastest when it leaves the floor.
            let x = (t - lifts) / (flies - lifts);
            let tilt = leaves * x * x * (3.0 - 2.0 * x);
            (around(self.ball, tilt, count), tilt, Touch::Ball)
        } else {
            let (s, tilt) = (
                way(flies, stride),
                leaves + (lands - leaves) * way(flies, stride),
            );
            let (from, to) = (
                around(self.ball, leaves, count),
                around(self.heel, lands, count + 1.0),
            );
            // It rises at once, before it has moved far.
            let lift = 0.08 * (PI * (t - flies) / (stride - flies)).sin().powi(2);
            (
                [
                    from[0] + (to[0] - from[0]) * s,
                    from[1] + (to[1] - from[1]) * s + lift,
                ],
                tilt,
                Touch::Air,
            )
        };
        (ankle, self.slope + tilt, touch)
    }

    /// How far a point of the sole is above the floor, straight down as the foot sees it, in m.
    #[must_use]
    pub fn gap(&self, time: f64, point: f64) -> f64 {
        let (ankle, tilt, _) = self.foot(time);
        let arm = Self::turned([point, -self.height], tilt);
        let place = [ankle[0] + arm[0], ankle[1] + arm[1]];
        // The floor is a line through 0. This is how high the point is above it, and the way down along the foot.
        let height = place[1] * self.slope.cos() - place[0] * self.slope.sin();
        height / (tilt - self.slope).cos()
    }

    /// How far the shank leans over the foot, in rad. It rolls forward while the foot is on the floor, and back in the air.
    #[must_use]
    pub fn lean(&self, time: f64) -> f64 {
        let t = time.rem_euclid(ROLLS[3]);
        -0.3 + 0.75 * (ease(t / 0.68)[0] - ease((t - 0.68) / 0.42)[0])
    }

    /// What IMUs on foot and shank read, without noise. Their x points forward and their z up when both stand level.
    #[must_use]
    pub fn imus(&self, time: f64) -> [Imu<f64>; 2] {
        self.imus_with(time, [0.03, 0.18])
    }

    /// The same with the IMU of the shank at another place: in front of the ankle and above it, in m, while the shank is upright.
    #[must_use]
    pub fn imus_with(&self, time: f64, shank_imu: [f64; 2]) -> [Imu<f64>; 2] {
        let h = 1e-4;
        [false, true].map(|shank| {
            let pose = |time: f64| {
                let (ankle, tilt, _) = self.foot(time);
                // A shank that leans forward turns against the way in which the toes go up.
                let (tilt, arm) = if shank {
                    (-self.lean(time), shank_imu)
                } else {
                    (tilt, self.imu)
                };
                let arm = Self::turned(arm, tilt);
                ([ankle[0] + arm[0], ankle[1] + arm[1]], tilt)
            };
            let [before, now, after] = [-h, 0.0, h].map(|dt| pose(time + dt));
            let push = [0, 1].map(|i| (before.0[i] + after.0[i] - 2.0 * now.0[i]) / (h * h));
            let (sin, cos) = now.1.sin_cos();
            let up = push[1] + GRAVITY;
            Imu {
                gyro: Vector3::new(0.0, -(after.1 - before.1) / (2.0 * h), 0.0),
                accel: Vector3::new(push[0] * cos + up * sin, 0.0, up * cos - push[0] * sin),
            }
        })
    }
}

/// Somebody who walks on the toes: the foot turns around its ball all the time while that stands, and is never flat or calm.
///
/// Before the time 0, the person stands with a flat foot, and goes up on the toes within the last half second.
#[derive(Clone, Copy, Debug)]
pub struct Toes {
    /// From the ball to the IMU on the foot, forward and up while the foot is flat, in m.
    pub arm: [f64; 2],
}

impl Toes {
    /// Where the ball is, forward and up in m, and how far the toes are up, in rad. The ball stands for 0.5 s, and flies for 0.5 s.
    #[must_use]
    pub fn ball(time: f64) -> ([f64; 2], f64) {
        let turns = |x: f64| 1.0 - (2.0 * PI * x).cos();
        if time < 0.0 {
            return ([0.0; 2], -0.05 * turns((time + 0.5).max(0.0)));
        }
        let (count, t) = (time.div_euclid(1.0), time.rem_euclid(1.0));
        if t < 0.5 {
            return ([1.4 * count, 0.0], -0.1 - 0.3 * turns(2.0 * t));
        }
        let s = 2.0 * t - 1.0;
        let way = s * s * s * (10.0 + s * (6.0 * s - 15.0));
        (
            [1.4 * (count + way), 0.05 * turns(s)],
            -0.1 + 0.2 * turns(s),
        )
    }

    /// Whether the ball stands on the floor.
    #[must_use]
    pub fn stands(time: f64) -> bool {
        time < 0.0 || time.rem_euclid(1.0) < 0.5
    }

    /// How fast the toes go up, in rad/s, and how the IMU gets faster forward and up in the room, in m/s².
    #[must_use]
    pub fn moves(&self, time: f64) -> (f64, [f64; 2]) {
        let h = 1e-4;
        let place = |time: f64| {
            let ([x, z], tilt) = Self::ball(time);
            let ((sin, cos), [ahead, up]) = (tilt.sin_cos(), self.arm);
            [x + ahead * cos - up * sin, z + ahead * sin + up * cos]
        };
        let [before, now, after] = [-h, 0.0, h].map(|more| place(time + more));
        (
            (Self::ball(time + h).1 - Self::ball(time - h).1) / (2.0 * h),
            [0, 1].map(|i| (before[i] + after[i] - 2.0 * now[i]) / (h * h)),
        )
    }

    /// What the IMU on the foot feels, without any error. x is forward, and z is up while the foot is flat.
    #[must_use]
    pub fn imu(&self, time: f64) -> Imu<f64> {
        let (rate, [ahead, up]) = self.moves(time);
        let ((sin, cos), up) = (Self::ball(time).1.sin_cos(), up + GRAVITY);
        Imu {
            gyro: Vector3::new(0.0, -rate, 0.0),
            accel: Vector3::new(ahead * cos + up * sin, 0.0, up * cos - ahead * sin),
        }
    }
}
