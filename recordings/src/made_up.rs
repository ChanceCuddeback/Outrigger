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
/// The foot still swings a little when it begins to slap down, so that it never stops in the air. People do that, too.
const FOOT: [[f64; 3]; 3] = [
    [-0.34, 0.03, 1.3],
    [-0.02, 0.08, -0.35],
    [0.35, 0.66, -0.95],
];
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
