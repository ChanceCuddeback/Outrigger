//! Finds out whether somebody needs the lift at all.
//!
//! A healthy shin lifts the toes and brakes the foot after the heel has landed. A [`Lift`](crate::swing::Lift) on top of that disturbs: the foot
//! lands with the toes too high, and the leg has to push against the motor. In simulation, people who did not need it fell now and then.
//!
//! [`Need`] looks at one thing: the angle of the ankle while the leg swings forward, on average over a swing. If the toes hang then, the shin does
//! not do its work, and the lift fades in within that same swing. If they do not hang, it goes away again, over some minutes of walking.
//!
//! In simulation, this angle was 0 to 27° up for healthy people on level ground, uphill and on stairs up, and 20 to 30° down with a weak shin.
//!
//! # What does not work
//!
//! - **If it starts with 0, the first swing begins without help.** In MyoAssist, a shin that got weak all of a sudden made the walker fall in that
//!   very swing, in 9 of 9 walks. Whoever is known to have drop foot has to start with 1.
//! - It does not know why the toes hang. Somebody who points them on purpose gets a lift.
//! - It goes down some minutes after the last time that the toes hung. Then they hang once more, before the lift comes back. On stairs, that may
//!   be one time too many. For somebody who surely needs it, leave it off, and the lift is always there.
//! - Going down stairs, healthy and weak shins look the same. On recordings of six healthy people, two got almost all of the lift there and two none, see
//!   `recordings/README.md`.

use trimline::nalgebra::ComplexField;

/// From which angle on the toes hang.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Need {
    /// If the ankle is below this on average while the leg swings, in rad, it needs all of the lift. Toes up is positive.
    pub hangs: f32,
    /// Above this, in rad, it needs nothing. In between, it changes smoothly.
    pub fine: f32,
    /// How much of the lift there is right after the person stood, from 0 to 1. Take 1 for somebody who is known to have drop foot, and 0 for
    /// somebody who should not.
    pub starts: f32,
}

/// What it remembers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Needed {
    /// The angle of the ankle while the leg swings, on average, in rad.
    pub angle: f32,
    /// How much of the lift is needed, from 0 to 1.
    pub share: f32,
}

/// How much of a swing the average is over, in s. The leg swings forward fast for about 0.2 s in each step. Healthy toes also hang for a part of that,
/// so with half of this, healthy people got the lift, too.
const AVERAGE: f32 = 0.12;
/// How fast the lift comes, in s of swinging, and how slowly it goes. There are about 0.2 s in each step, so the second one is about 5 minutes.
const COMES: f32 = 0.04;
const GOES: f32 = 60.0;

impl Need {
    /// What it begins with. Bad numbers give 0.
    #[must_use]
    pub fn start(&self) -> Needed {
        Needed {
            angle: 0.0,
            share: if self.starts.is_finite() {
                self.starts.clamp(0.0, 1.0)
            } else {
                0.0
            },
        }
    }

    /// Uses the angle of the ankle now, in rad. `swings` says from 0 to 1 how surely the leg swings forward. Bad numbers change nothing.
    #[must_use]
    pub fn step(&self, last: Needed, angle: f32, swings: f32, seconds: f32) -> Needed {
        let Self { hangs, fine, .. } = *self;
        let numbers = [hangs, fine, angle, swings, seconds, last.angle, last.share];
        if !numbers.iter().all(ComplexField::is_finite) || fine <= hangs || seconds <= 0.0 {
            return last;
        }
        let time = seconds * swings.clamp(0.0, 1.0);
        let average = last.angle + (angle - last.angle) * time / (time + AVERAGE);
        let low = ((fine - average) / (fine - hangs)).clamp(0.0, 1.0);
        let low = low * low * (3.0 - 2.0 * low);
        let comes = (low - last.share).max(0.0) * time / (time + COMES);
        let goes = (last.share - low).max(0.0) * time / (time + GOES);
        Needed {
            angle: average,
            share: last.share + comes - goes,
        }
    }
}
