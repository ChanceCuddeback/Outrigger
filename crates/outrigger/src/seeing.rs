//! The whole controller of one leg, with a small lidar on the shank and no sensor below the foot.
//!
//! It is [`smooth`](crate::smooth) with the gap from the map of [`floor`](crate::floor). The lidar is **required**, and does three things:
//!
//! - It says where the floor is, so that the push begins and ends with the contact of the foot.
//! - It sees a step up ahead, so that the toes go up before it, see [`ahead`](crate::ahead).
//! - It says when the ball of the foot stands still, and that shows how the foot is tilted, see [`tilt`](crate::tilt).
//!
//! If no good picture comes for [`BLIND`] s, the foot counts as in the air soon, and half a second later the device lets go.

use trimline::{imu::Imu, skeg::Elapsed};

use crate::{
    floor::{Floor, Foot, LONGEST_GAP},
    smooth::{Answer, Senses, Smooth},
};

/// For so long, in s, the IMUs alone know well enough where the foot is.
pub const BLIND: f32 = 0.25;
/// What the smooth controller gets for a ball on the floor, in m. Any number above the largest error would do.
const ZERO: f32 = 0.5;

/// The controller of one leg. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Seeing {
    smooth: Smooth,
    floor: Floor,
}

impl Seeing {
    /// `smooth` has the settings, the lift, and what to do about steps ahead. It takes the [tilt of the foot](crate::tilt) from the floor.
    #[must_use]
    pub fn new(smooth: Smooth, foot: Foot) -> Self {
        Self {
            smooth: smooth.standing_on(foot.imu),
            floor: Floor::new(foot),
        }
    }

    /// The controller inside, to look at.
    #[must_use]
    pub const fn smooth(&self) -> &Smooth {
        &self.smooth
    }

    /// The same, to change what it does while somebody walks.
    pub const fn smooth_mut(&mut self) -> &mut Smooth {
        &mut self.smooth
    }

    /// The map of the floor, to look at.
    #[must_use]
    pub const fn floor(&self) -> &Floor {
        &self.floor
    }

    /// Learns where 0 is, from a person who stands with flat feet on level ground. `false` if there was no good reading of every sensor yet, or no
    /// picture just now. See [`Smooth::stand_square`].
    pub fn stand_square(&mut self, square: f32) -> bool {
        if self.floor.old() >= BLIND {
            return false;
        }
        self.smooth.stands_at(ZERO);
        let stood = self.smooth.stand_square(square);
        if stood {
            self.floor.stand();
        }
        stood
    }

    /// Takes one picture of the lidar: points forward and up from the ankle along the shank, in m. `old` is how many steps of this controller ago
    /// the light came back.
    pub fn see(&mut self, points: &[[f32; 2]], old: usize) {
        self.smooth.see(points, old);
        self.floor.see(points, old, self.smooth.lean());
    }

    /// Uses one reading of the IMUs on foot and shank, of the encoder in rad, and what the other device [holds](Answer::hold).
    ///
    /// `None` only if the time makes no sense, such as NaN. Then nothing is remembered.
    pub fn step(
        &mut self,
        imus: &[Imu<f32>; 2],
        encoder: f32,
        other: Option<f32>,
        time: Elapsed<f32>,
    ) -> Option<Answer> {
        let gap = (self.floor.old() < BLIND && time.since_last <= LONGEST_GAP)
            .then(|| self.floor.gap())
            .flatten();
        let answer = self.smooth.step(
            &Senses {
                imus: *imus,
                encoder,
                distance: gap.map(|gap| (ZERO + gap).max(0.001)),
                other,
            },
            time,
        )?;
        if let (Some(push), Some(tilts), Some(turning)) = (
            self.smooth.foot_push(&imus[0]),
            self.smooth.tilts(),
            self.smooth.turning(),
        ) {
            let calm = Smooth::calm(turning);
            self.floor
                .step(push, tilts, turning[0], calm, time.since_last);
        }
        Some(answer)
    }
}
