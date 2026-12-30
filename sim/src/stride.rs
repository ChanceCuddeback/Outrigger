//! Where one stride ends and the next one begins, and what the leg did in between.
//!
//! A stride goes from one touch of the foot to the next one of the same foot. When a foot touches the floor, it bounces: the load goes up, back
//! to 0 and up again within some 10 ms. And the toes may brush over the floor while the leg swings. So a foot only lands if
//!
//! - it carries more than a tenth of the weight,
//! - it was in the air for 0.1 s without a break, and
//! - the last landing was at least 0.4 s ago. People who run fast take 0.6 s for a stride, and those who walk about 1.1 s.
//!
//! # Which torque
//!
//! That of the muscles and that of the motor, while both together push the toes down, on average over the whole stride. So their sum is how
//! much the ankle pushed in this stride. In the rest of the stride, the foot slaps onto the floor and gets lifted, which has nothing to do with
//! the calf. With that in it, the average differs by 8 to 25 % from stride to stride in walks without a motor, and without it by 6 to 19 %. The
//! peak differs about as much. The friction of a motor without a cuff is in none of it.
//!
//! # What does not work
//!
//! A foot that never leaves the floor, as in shuffling, never lands. Then the stride goes on and on, and once it ends, it is much too long.

use crate::adapt::{Moments, Stride};
use crate::walker::Leg;

/// A foot that carries more than this share of the weight is on the floor.
const LANDS: f64 = 0.1;
/// A foot that carries less than this share of the weight is in the air.
const LIFTED: f64 = 0.02;
/// So long the foot has to be in the air before it can land, in s.
const IN_THE_AIR: f64 = 0.1;
/// The shortest time between two landings, in s.
const SHORTEST: f64 = 0.4;

/// Measures the strides of one leg.
#[derive(Clone, Copy, Debug)]
pub struct Meter {
    /// Weight of the person in N.
    weight: f64,
    /// For how long the foot has been in the air, in s.
    air: f64,
    /// It was in the air for long enough, and has not landed since.
    ready: bool,
    /// What happened since the last landing. `None` before the first one.
    since: Option<Since>,
}

#[derive(Clone, Copy, Debug, Default)]
struct Since {
    seconds: f64,
    // Each one is a sum over time.
    own: f64,
    helped: f64,
    load: f64,
    effort: f64,
}

impl Meter {
    /// For a person of this weight, in N.
    pub const fn new(weight: f64) -> Self {
        Self {
            weight,
            air: 0.0,
            ready: false,
            since: None,
        }
    }

    /// Notes what the leg did for so many `seconds`, and how much all muscles worked. If the foot landed at their beginning, it gives the stride
    /// that is over: the torque of muscles and motor at the ankle, as in the [module docs](self), and the average load.
    pub fn note(&mut self, leg: &Leg, effort: f64, seconds: f64) -> Option<Stride> {
        let load = leg.load / self.weight;
        let on_floor = load > LANDS;
        let landed =
            self.ready && on_floor && self.since.is_none_or(|since| since.seconds >= SHORTEST);
        self.air = if load < LIFTED {
            self.air + seconds
        } else {
            0.0
        };
        // Half a step makes up for rounding.
        self.ready = !on_floor && (self.ready || self.air > IN_THE_AIR - seconds / 2.0);
        let over = if landed {
            self.since.replace(Since::default())
        } else {
            None
        };
        if let Some(since) = &mut self.since {
            since.seconds += seconds;
            if leg.own + leg.helped > 0.0 {
                since.own += leg.own * seconds;
                since.helped += leg.helped * seconds;
            }
            since.load += load * seconds;
            since.effort += effort * seconds;
        }
        over.map(|over| Stride {
            own: Moments::at_ankle(over.own / over.seconds),
            helped: Moments::at_ankle(over.helped / over.seconds),
            load: over.load / over.seconds,
            seconds: over.seconds,
            effort: over.effort / over.seconds,
        })
    }
}
