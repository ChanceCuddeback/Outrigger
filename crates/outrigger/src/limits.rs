//! Keeps a motor within what it can do, whatever a controller wants.
//!
//! This makes a mistake less bad. It does not make a device safe. That takes a way to cut the power that works without software.

use trimline::skeg::{Controller, Elapsed};

/// What a motor may do. Torques are at the joint, and all of these are positive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    /// The torque that it may never exceed, in N·m, in both directions.
    pub strongest: f32,
    /// The torque that it can keep up forever without getting too hot, in N·m. Datasheets call it rated or continuous.
    pub average: f32,
    /// How long it takes to warm up, in s. More precisely, the time constant of its windings.
    pub seconds: f32,
    /// How fast the torque may change, in N·m/s. It also says how fast it lets go.
    pub rate: f32,
}

/// Turns what a controller wants into what a motor may do.
///
/// The input is a torque in N·m, or `None` if nobody knows. Then it lets go, no faster than [`Limits::rate`] says. A step after more
/// than 0.1 s lets go at once, because the motor should have been switched off by then.
///
/// Heat goes with the square of the torque. If the average of that comes close to what the motor can stand, less torque is allowed.
#[derive(Clone, Copy, Debug)]
pub struct Guard {
    limits: Limits,
    state: GuardState,
}

/// What [`Guard`] remembers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GuardState {
    /// The last torque, in N·m.
    torque: f32,
    /// The average of its square, in N²·m².
    heat: f32,
}

/// In s. A motor that got no command for so long should not go on.
const LONGEST_GAP: f32 = 0.1;
/// From this share of the heat that it can stand, less torque is allowed.
const WARM: f32 = 0.8;

impl Guard {
    /// For a cold motor that does not push. With limits that make no sense, such as NaN or negative ones, it never does.
    #[must_use]
    pub fn new(limits: Limits) -> Self {
        // `max` takes the number if the other one is NaN.
        let sane = |limit: f32| limit.max(0.0);
        let average = f32::min(sane(limits.average), sane(limits.strongest));
        Self {
            limits: Limits {
                strongest: if average > 0.0 {
                    sane(limits.strongest)
                } else {
                    0.0
                },
                average,
                seconds: sane(limits.seconds),
                rate: sane(limits.rate),
            },
            state: GuardState::default(),
        }
    }

    /// The torque that is allowed now, in N·m.
    fn allowed(&self) -> f32 {
        let Limits {
            strongest, average, ..
        } = self.limits;
        let most = average * average;
        let left = ((most - self.state.heat) / ((1.0 - WARM) * most)).clamp(0.0, 1.0);
        f32::min(strongest, average + (strongest - average) * left)
    }
}

impl Controller for Guard {
    type Scalar = f32;
    type Input = Option<f32>;
    type Output = f32;
    type State = GuardState;

    /// The torque for the motor, in N·m. `None` only if the time makes no sense.
    fn step(&mut self, wanted: &Option<f32>, time: Elapsed<f32>) -> Option<f32> {
        if !time.is_valid() {
            return None;
        }
        let allowed = self.allowed();
        // Not `clamp`, which panics if a bound is NaN.
        let wanted = wanted
            .filter(|torque| !torque.is_nan())
            .unwrap_or(0.0)
            .max(-allowed)
            .min(allowed);
        let seconds = time.since_last;
        let state = &mut self.state;
        state.torque = if seconds > LONGEST_GAP {
            0.0
        } else {
            // With an endless rate and no time, this is NaN, and then 0.
            let step = (self.limits.rate * seconds).max(0.0);
            wanted.max(state.torque - step).min(state.torque + step)
        };
        let share = seconds / (self.limits.seconds + seconds);
        // NaN if both are 0. Then no heat was added.
        state.heat +=
            ((state.torque * state.torque - state.heat) * share.max(0.0)).max(-state.heat);
        Some(state.torque)
    }

    fn state(&self) -> GuardState {
        self.state
    }

    fn restore(&mut self, state: GuardState) {
        self.state = state;
    }
}
