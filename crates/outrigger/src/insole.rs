//! An insole with force sensors: how hard the floor pushes, and where.
//!
//! Such sensors (FSRs) are cheap, thin and not precise. Each one reads something that grows with the force on it. So
//! [`FitInsole`] learns the scale while the person walks, and [`Insole`] works out two numbers from all of them:
//!
//! - the force for each kg of the person, and
//! - its center, as a distance in front of the ankle.
//!
//! Both together say how the floor turns the foot. That is most of what the calf has to hold, also on stairs and slopes, where the
//! angles alone are misleading. [`Amplified`] uses that.
//!
//! # What does not work
//!
//! - The scale is off if the person limps, because it takes both legs to carry the same. It is off as well if one leg was weighed while
//!   standing.
//! - Sensors wear out and creep. Learn the scale again each time.
//! - It feels the shoe as well. Anything below 3 % of the weight counts as nothing.

use trimline::{
    imu::GRAVITY,
    skeg::{Controller, Elapsed},
};

use crate::{
    ankle::Ankle,
    assist::Law,
    shaping::{SPRINGS, Shaping, terms},
    steps::Gait,
};

/// How the floor pushes on a foot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Load {
    /// In N for each kg of the person. Standing on one leg is 9.81. It is 0 in the air.
    pub force: f32,
    /// How far in front of the ankle it pushes, in m. 0 in the air.
    pub center: f32,
}

/// Turns the readings of `N` force sensors into a [`Load`].
#[derive(Clone, Copy, Debug)]
pub struct Insole<const N: usize> {
    places: [f32; N],
    scale: f32,
    cutoff: f32,
    state: Option<InsoleState>,
}

/// What [`Insole`] remembers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InsoleState {
    /// In N/kg.
    force: f32,
    /// The force times its distance, in N·m/kg.
    moment: f32,
}

/// What is slower than this comes through, in Hz, if nobody asks for something else.
const CUTOFF: f32 = 15.0;
/// Below 3 % of the weight, the foot is in the air. In N/kg.
const AIR: f32 = 0.03 * GRAVITY as f32;
/// After a longer gap than this, in s, it starts anew.
const LONGEST_GAP: f32 = 0.1;

impl<const N: usize> Insole<N> {
    /// `places` says how far in front of the ankle each sensor is, in m, while the foot is level. `scale` comes from [`FitInsole`].
    #[must_use]
    pub const fn new(places: [f32; N], scale: f32) -> Self {
        Self {
            places,
            scale,
            cutoff: CUTOFF,
            state: None,
        }
    }

    /// Lets through what is slower than so many Hz. It is 15 otherwise. More makes it less late, and lets more noise through.
    #[must_use]
    pub const fn cutoff(self, hertz: f32) -> Self {
        Self {
            cutoff: hertz,
            ..self
        }
    }
}

impl<const N: usize> Controller for Insole<N> {
    type Scalar = f32;
    type Input = [f32; N];
    type Output = Load;
    type State = Option<InsoleState>;

    /// `None` if one of the readings or the time makes no sense, such as NaN.
    fn step(&mut self, readings: &[f32; N], time: Elapsed<f32>) -> Option<Load> {
        if !(time.is_valid() && readings.iter().all(|reading| reading.is_finite())) {
            return None;
        }
        let force = self.scale * readings.iter().sum::<f32>();
        let moment = self.scale
            * readings
                .iter()
                .zip(&self.places)
                .map(|(reading, place)| reading * place)
                .sum::<f32>();
        let seconds = time.since_last;
        let now = match self.state.filter(|_| seconds <= LONGEST_GAP) {
            None => InsoleState { force, moment },
            Some(last) => {
                // A low-pass that does not mind if the time between two readings changes.
                let share = seconds / (seconds + 1.0 / (core::f32::consts::TAU * self.cutoff));
                InsoleState {
                    force: last.force + (force - last.force) * share,
                    moment: last.moment + (moment - last.moment) * share,
                }
            }
        };
        self.state = Some(now);
        if now.force < AIR {
            return Some(Load {
                force: 0.0,
                center: 0.0,
            });
        }
        Some(Load {
            force: now.force,
            center: now.moment / now.force,
        })
    }

    fn state(&self) -> Self::State {
        self.state
    }

    fn restore(&mut self, state: Self::State) {
        self.state = state;
    }
}

/// Learns the scale of an insole while the person walks.
///
/// Over many steps, both legs together carry exactly the weight. So each one carries half of it.
#[derive(Clone, Copy, Debug, Default)]
pub struct FitInsole {
    seconds: f32,
    average: f32,
}

/// So long it has to watch, in s.
const LONG_ENOUGH: f32 = 5.0;

impl FitInsole {
    /// Has seen nothing yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Watches one reading of all sensors, so many s after the last one. It skips what makes no sense.
    pub fn add(&mut self, readings: &[f32], seconds: f32) {
        let sum: f32 = readings.iter().sum();
        if sum.is_finite() && seconds.is_finite() && seconds > 0.0 {
            self.seconds += seconds;
            self.average += (sum - self.average) * seconds / self.seconds;
        }
    }

    /// What to multiply the readings with to get N/kg. `None` before 5 s, or if nothing pushed.
    #[must_use]
    pub fn scale(&self) -> Option<f32> {
        (self.seconds >= LONG_ENOUGH && self.average > 0.0)
            .then_some(0.5 * GRAVITY as f32 / self.average)
    }
}

/// How many terms go with the force of the floor.
pub const FLOOR_TERMS: usize = 11;

/// The terms that go with the force of the floor: those of the [`terms`] that depend on shank and foot, but not on speed.
#[must_use]
pub fn floor_terms(ankle: f32, shank: f32) -> [f32; FLOOR_TERMS] {
    let all = terms(ankle, shank, 0.0);
    core::array::from_fn(|i| all[SPRINGS + i])
}

/// [`Shaping`] that also makes the push of the floor count for less, from the same work of Robert Gregg's lab.
///
/// The floor turns the foot up with its force times its distance to the ankle. Adding a share of that to the motor takes the same share
/// off the calf, whatever the person does.
///
/// **This can feed itself.** If the motor pushes harder, the floor does too, and then the motor again. The lab saw that shake in a person
/// who sat. So the search for the numbers also has a price for these terms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Amplified {
    /// The part without the floor. Its scale counts for all.
    pub shaping: Shaping,
    /// What each of the [`floor_terms`] times the force is multiplied with, in m.
    pub force: [f32; FLOOR_TERMS],
    /// The same for the force times its distance. No unit.
    pub moment: [f32; FLOOR_TERMS],
}

impl Law for Amplified {
    /// Always 0, because this law needs an insole.
    fn torque(&self, _: &Gait, _: &Ankle) -> f32 {
        0.0
    }

    fn torque_on(&self, gait: &Gait, ankle: &Ankle, load: Option<&Load>) -> f32 {
        let (Some(load), Some(_)) = (load, gait.since_strike) else {
            return 0.0;
        };
        // The insole knows better than the IMUs whether the foot is on the floor.
        let shaped = self.shaping.sum(load.force > 0.0, ankle);
        let floor = floor_terms(-ankle.angle, -ankle.shank_tilt);
        let sum = |numbers: &[f32; FLOOR_TERMS]| {
            numbers
                .iter()
                .zip(floor)
                .map(|(number, term)| number * term)
                .sum::<f32>()
        };
        let amplified = load.force * (sum(&self.force) + load.center * sum(&self.moment));
        self.shaping.scale * (shaped + amplified)
    }
}
