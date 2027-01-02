//! Finds out whether somebody needs the lift at all.
//!
//! A healthy shin lifts the toes and brakes the foot after the heel has landed. A [`Lift`](crate::swing::Lift) on top of that disturbs: the foot
//! lands with the toes too high, and the leg has to push against the motor. In simulation, people who did not need it fell now and then.
//!
//! [`Need`] looks at one thing: the angle of the ankle early in each swing, from about 0.03 to 0.08 s after the leg swings forward fast. A healthy
//! shin has brought the toes up by then. If they still hang, the shin does not do its work, and the lift fades in within that same swing. If they do
//! not hang, it goes away again, over some minutes of walking.
//!
//! Later in the swing, the angle says little. Down stairs, healthy people point the toes down by 20 to 35° then, to reach for the next stair.
//!
//! On recordings of seven healthy people, on the floor, on ramps and on stairs, this gives no lift at all. In simulation, a weak shin gets it on all
//! grounds. See `recordings/README.md`.
//!
//! # What does not work
//!
//! - **If it starts with 0, the first swing begins without help.** In MyoAssist, a shin that got weak all of a sudden made the walker fall in that
//!   very swing, in 9 of 9 walks. Whoever is known to have drop foot has to start with 1.
//! - It does not know why the toes hang. Somebody who points them on purpose gets a lift.
//! - It goes down some minutes after the last time that the toes hung. Then they hang once more, before the lift comes back. On stairs, that may
//!   be one time too many. For somebody who surely needs it, leave it off, and the lift is always there.
//! - **The encoder has to know its zero.** If the ankle seems 3° lower than it is, one of the seven healthy people got 12 % of the lift, and with 7°, they
//!   got 23 to 79 %.
//! - Some weak shins get less than half of the lift on stairs or over logs, if nobody walked on level ground before. That is no different from looking at the whole
//!   swing. Whoever is known to have drop foot has to start with 1.
//! - It has never seen a real person with drop foot.

use trimline::nalgebra::ComplexField;

/// From which angle on the toes hang.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Need {
    /// If the ankle is below this on average early in the swing, in rad, it needs all of the lift. Toes up is positive.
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
    /// The angle of the ankle early in the last swings, on average, in rad.
    pub angle: f32,
    /// How much of the lift is needed, from 0 to 1.
    pub share: f32,
    /// For how long the leg has been swinging in this step, in s.
    swung: f32,
    /// For how long it has not been swinging, in s.
    rested: f32,
}

/// The part of a swing that counts, in s since the leg swings forward fast. Before it, healthy toes are still down from the push-off. After it, they
/// may point down on purpose, for the next stair.
const LOOKS: [f32; 2] = [0.03, 0.08];
/// Without swinging for so many s, the next swing is a new one.
const RESTS: f32 = 0.05;
/// Over how much of that part the average is, in s. With 0.08, a simulated person with a weak shin got too little lift on stairs and fell in 4 of 4 walks.
const AVERAGE: f32 = 0.05;
/// How fast the lift comes, in s of swinging, and how slowly it goes. There are about 0.2 s in each step, so the second one is about 5 minutes.
const COMES: f32 = 0.04;
const GOES: f32 = 60.0;

impl Needed {
    /// Nobody has walked yet, and nobody needs anything.
    pub(crate) const NONE: Self = Self {
        angle: 0.0,
        share: 0.0,
        swung: 0.0,
        rested: 0.0,
    };
}

impl Need {
    /// What it begins with. Bad numbers give 0.
    #[must_use]
    pub fn start(&self) -> Needed {
        Needed {
            share: if self.starts.is_finite() {
                self.starts.clamp(0.0, 1.0)
            } else {
                0.0
            },
            ..Needed::NONE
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
        let rested = if time > 0.0 {
            0.0
        } else {
            (last.rested + seconds).min(RESTS)
        };
        let swung = if rested < RESTS {
            (last.swung + time).min(LOOKS[1])
        } else {
            0.0
        };
        let counts = if swung > LOOKS[0] && swung < LOOKS[1] {
            time
        } else {
            0.0
        };
        let average = last.angle + (angle - last.angle) * counts / (counts + AVERAGE);
        let low = ((fine - average) / (fine - hangs)).clamp(0.0, 1.0);
        let low = low * low * (3.0 - 2.0 * low);
        let comes = (low - last.share).max(0.0) * time / (time + COMES);
        let goes = (last.share - low).max(0.0) * time / (time + GOES);
        Needed {
            angle: average,
            share: last.share + comes - goes,
            swung,
            rested,
        }
    }
}
