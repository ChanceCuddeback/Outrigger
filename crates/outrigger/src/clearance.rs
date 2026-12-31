//! Lifts the toes higher for the next steps if they came too close to the floor.
//!
//! [`Lift`](crate::swing::Lift) holds the toes at one neutral angle. That is enough on level ground, and too low on stairs. [`Clearance`] moves that
//! angle, with the number that also warns of a fall: how far the ball is above the floor while the leg swings forward.
//!
//! If the gap is too small, the ankle would have to be higher by what is missing, divided by how far the ball is in front of the ankle. That is
//! geometry, and nothing to tune. The new angle counts from where the ankle was at that moment, and not from neutral, because the ankle may be far
//! above neutral, and the toes still too low. It then goes back to neutral within some seconds. So there is no list of steps, no kind of ground
//! and no switch: more is missing, more is lifted.
//!
//! # Why the next step, and not this one
//!
//! The distance sensor looks straight down. On stairs, it sees the step below until the ball has passed the edge. Only then does it tell how close
//! that was. The foot also needs 0.1 s to turn. So this cannot save the first step.
//!
//! # What does not work
//!
//! - The first step on stairs, or a single thing on the floor, gets no help.
//! - It only sees below the ball. The tip of the shoe is further ahead, so ask for some more than the toes need.
//! - A sensor that always reads "on the floor" lifts the toes up to the highest angle, until the [doubts](crate::smooth) notice it.
//! - Somebody who shuffles on purpose gets lifted toes.

use trimline::nalgebra::ComplexField;

/// How much room the toes shall have, and how far it may go for that.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Clearance {
    /// The least gap between ball and floor while the leg swings forward, in m. With 0, it does nothing.
    pub least: f32,
    /// It never asks for a higher angle of the ankle than this, in rad. An ankle that has to go further than it can hurts.
    pub highest: f32,
    /// After so long, in s, about a third of the extra angle is left.
    pub keeps: f32,
}

/// If so much is missing, in m, it counts in full. Below that, it begins softly.
const COUNTS: f32 = 0.004;
/// The gap is only small for a moment, so it follows within this time, in s. That is one reading of a sensor with 100 of them per second.
const FOLLOWS: f32 = 0.01;

impl Clearance {
    /// Never lifts higher.
    pub const NONE: Self = Self {
        least: 0.0,
        highest: 0.0,
        keeps: 1.0,
    };

    /// The angle of the ankle in rad with which the toes would have had enough room, if the ball is `gap` above the floor at `angle`.
    /// `ball` is how far the ball is in front of the ankle, in m.
    #[must_use]
    pub fn needed(&self, angle: f32, gap: f32, ball: f32) -> f32 {
        angle + (self.least - gap).max(0.0) / ball
    }

    /// The next angle to hold the toes at, in rad above `neutral`, from the last one.
    ///
    /// `swings` says from 0 to 1 how surely the leg swings forward and the sensor sees something. Bad numbers change nothing.
    #[must_use]
    pub fn raised(
        &self,
        last: f32,
        [neutral, angle, gap, ball]: [f32; 4],
        swings: f32,
        seconds: f32,
    ) -> f32 {
        let Self {
            least,
            highest,
            keeps,
        } = *self;
        let numbers = [
            least, highest, keeps, last, neutral, angle, gap, ball, swings, seconds,
        ];
        if !numbers.iter().all(ComplexField::is_finite)
            || least <= 0.0
            || keeps <= 0.0
            || ball <= 0.0
            || seconds <= 0.0
        {
            return if last.is_finite() { last } else { 0.0 };
        }
        let kept = last * keeps / (keeps + seconds);
        let counts = ((least - gap) / COUNTS).clamp(0.0, 1.0) * swings.clamp(0.0, 1.0);
        let more = self.needed(angle, gap, ball).min(highest) - neutral - kept;
        kept + more.max(0.0) * counts * seconds / (seconds + FOLLOWS)
    }
}
