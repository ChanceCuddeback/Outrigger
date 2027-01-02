//! The [ankle device](outrigger_ankle) on a leg that walks by a [formula](crate::made_up), so that it is known what each of its sensors reads.
//!
//! It is **not a person**, and it does not feel the motor: it walks the same, whatever that does. So it shows whether readings arrive and torque comes at the
//! right moment, and not whether that helps anybody.

use outrigger_ankle::{BAR_IMU, LIDAR, PLATE_IMU, Side, VIEW, Wearer, point};
use trimline::{imu::Imu, nalgebra::Vector3};

use crate::made_up::{Dice, ROLLS, Roller, Touch};

/// The leg in the device.
pub const LEG: Roller = Roller {
    heel: -0.06,
    ball: 0.135,
    height: 0.083,
    imu: [PLATE_IMU.place[0] as f64, PLATE_IMU.place[2] as f64],
    slope: 0.0,
    length: 1.2,
};
/// Whoever that leg belongs to.
pub const WEARER: Wearer = Wearer {
    kg: 75.0,
    leg: 0.93,
    sole: [-0.06, 0.135, 0.083],
    foot: 1.3,
    middle: [0.05, -0.05],
    turns: 0.02,
    drop_foot: false,
};
/// What the encoder reads with a right angle at the ankle, in rad.
pub const SQUARE: f32 = 1.3;
/// How many zones the lidar has, along the way of walking and across it.
const ZONES: [u16; 2] = [24, 20];
/// Where in its stride the leg stands at first, in s. Then the foot is flat and the shank almost upright.
const STANDS: f64 = 0.25;

/// One device on one leg.
#[derive(Clone, Copy, Debug)]
pub struct Worn {
    /// Until then, in s, the person stands still. After that, this leg walks.
    pub stands: f64,
}

impl Worn {
    /// Where in its strides the leg is, in s.
    #[must_use]
    pub fn at(&self, time: f64) -> f64 {
        STANDS + (time - self.stands).max(0.0)
    }

    /// Whether the foot is in the middle of its swing, so nothing may push the toes down.
    #[must_use]
    pub fn swings(&self, time: f64) -> bool {
        (0.75..0.95).contains(&self.at(time).rem_euclid(ROLLS[3]))
    }

    /// What touches the floor.
    #[must_use]
    pub fn touch(&self, time: f64) -> Touch {
        LEG.foot(self.at(time)).2
    }

    /// The IMUs on plate and bar, and the encoder in rad. `dice` makes the noise.
    #[must_use]
    pub fn motion(&self, time: f64, dice: &mut Dice) -> ([Imu<f32>; 2], f32) {
        let at = self.at(time);
        let bar = [BAR_IMU.place[0], BAR_IMU.place[2]].map(f64::from);
        let mut imus = LEG.imus_with(at, bar);
        if time < self.stands {
            // It stands still in the same place.
            let (sin, cos) = LEG.lean(at).sin_cos();
            imus = [[0.0, 9.81], [-9.81 * sin, 9.81 * cos]].map(|[x, z]| Imu {
                gyro: Vector3::zeros(),
                accel: Vector3::new(x, 0.0, z),
            });
        }
        let bend = LEG.foot(at).1 + LEG.lean(at);
        (
            imus.map(|imu| Imu {
                gyro: imu.gyro.map(|x| (x + 0.001 * dice.noise()) as f32),
                accel: imu.accel.map(|x| (x + 0.01 * dice.noise()) as f32),
            }),
            SQUARE + bend as f32,
        )
    }

    /// What the lidar sees of a level floor: points forward and up from the ankle along the bar, in m. `dice` makes the noise, which is 8 mm.
    #[must_use]
    pub fn picture(&self, time: f64, dice: &mut Dice) -> Vec<[f32; 2]> {
        let at = self.at(time);
        let (height, (sin, cos)) = (LEG.foot(at).0[1], LEG.lean(at).sin_cos());
        // How far up something is in the room, if it is so far forward and up along the bar. The bar leans forward.
        let up = |[x, z]: [f64; 2]| z * cos - x * sin;
        let eye = [LIDAR.place[0], LIDAR.place[2]].map(f64::from);
        let zone = |i: u16, axis: usize| {
            VIEW[axis] * ((f32::from(i) + 0.5) / f32::from(ZONES[axis]) - 0.5)
        };
        let zones = (0..ZONES[0]).flat_map(|i| (0..ZONES[1]).map(move |j| (i, j)));
        zones
            .filter_map(|(i, j)| {
                let (along, across) = (zone(i, 0), zone(j, 1));
                let hit = point(along, across, 1.0)?.map(f64::from);
                let far = -(height + up(eye)) / up([hit[0] - eye[0], hit[1] - eye[1]]);
                let read = far + 0.008 * dice.noise();
                (0.05..2.0)
                    .contains(&read)
                    .then(|| point(along, across, read as f32))?
            })
            .collect()
    }
}

/// Both legs of somebody who stands for so many s and then walks. The left one begins half a stride after the right one.
#[must_use]
pub fn both(stands: f64) -> [(Side, Worn); 2] {
    [
        (Side::Right, Worn { stands }),
        (
            Side::Left,
            Worn {
                stands: stands + ROLLS[3] / 2.0,
            },
        ),
    ]
}
