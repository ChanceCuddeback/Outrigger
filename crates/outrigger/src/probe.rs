//! Checks the insole with small pushes of the motor.
//!
//! The motor is the one thing whose torque is known. So it pushes a little, back and forth, at moments that have nothing to do with the
//! step ([`Wiggle`]). The floor has to push back by the same amount, and the insole should see that. What the calf does at the same time
//! averages out over many steps. So [`Probe`] learns how much the insole reads for each N·m.
//!
//! # What does not work
//!
//! - **While somebody walks, it learns too little.** On a simulated person, the answer was still uncertain by 0.5 to 0.9 after 40 s, where it
//!   should have been 1. The calf pushes many times harder than the wiggle, and just as fast.
//! - While somebody stands on that foot for 40 s, the uncertainty is about 0.1. But a calf that gives in to the push hides a part of it. So the
//!   answer was 0.74 instead of 1. Compare it with the answer of the first day, and not with 1.
//! - The person feels it a little.

use trimline::skeg::{Controller, Elapsed};

/// Pushes with one of three torques, for 20 to 60 ms each, while the foot is on the floor. The input is whether it is.
#[derive(Clone, Copy, Debug)]
pub struct Wiggle {
    /// In N·m.
    size: f32,
    state: WiggleState,
}

/// What [`Wiggle`] remembers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WiggleState {
    /// The next random number depends on it.
    seed: u32,
    /// What is left of this push, in µs.
    left: u32,
    way: i8,
}

impl Wiggle {
    /// Of so many N·m. 2 or 3 are enough.
    #[must_use]
    pub const fn new(size: f32) -> Self {
        Self {
            size,
            state: WiggleState {
                seed: 0x2545_f491,
                left: 0,
                way: 0,
            },
        }
    }
}

impl Controller for Wiggle {
    type Scalar = f32;
    type Input = bool;
    type Output = f32;
    type State = WiggleState;

    fn step(&mut self, on_floor: &bool, time: Elapsed<f32>) -> Option<f32> {
        if !time.is_valid() {
            return None;
        }
        let state = &mut self.state;
        let passed = (time.since_last * 1e6) as u32;
        state.left = state.left.saturating_sub(passed);
        if state.left == 0 {
            // A shift register gives numbers that look random enough. (xorshift)
            state.seed ^= state.seed << 13;
            state.seed ^= state.seed >> 17;
            state.seed ^= state.seed << 5;
            state.left = 20_000 + (state.seed >> 8) % 40_000;
            state.way = ((state.seed >> 4) % 3) as i8 - 1;
        }
        Some(if *on_floor {
            self.size * f32::from(state.way)
        } else {
            0.0
        })
    }

    fn state(&self) -> WiggleState {
        self.state
    }

    fn restore(&mut self, state: WiggleState) {
        self.state = state;
    }
}

/// Learns how much the insole reads for each N·m of the motor.
///
/// The input is what the motor does and what the floor does by the insole, both in N·m.
#[derive(Clone, Copy, Debug, Default)]
pub struct Probe {
    state: ProbeState,
}

/// What [`Probe`] remembers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ProbeState {
    /// Two smoothed versions of each input, again and again. Their difference has only what is fast.
    quick: [[f32; ROUNDS]; 2],
    slow: [[f32; ROUNDS]; 2],
    /// Averages of motor², motor times floor, and floor².
    products: [f32; 3],
    seconds: f32,
}

/// What is slower than the first comes through, and what is slower than the second is taken away, as time constants in s.
const BAND: (f32, f32) = (0.008, 0.03);
/// How often it does that. Once would leave too much of the calf, which pushes many times harder than the wiggle.
const ROUNDS: usize = 3;
/// How far it looks back, in s.
const MEMORY: f32 = 60.0;
/// The same push lasts so long, in s. So this much time is about one independent look.
const LOOK: f32 = 0.04;

impl Probe {
    /// Has seen nothing yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// How much the insole reads for each N·m, and how uncertain that is. (A standard deviation)
    ///
    /// `None` if the motor did not wiggle, or for less than 3 s.
    #[must_use]
    pub fn gain(&self) -> Option<(f32, f32)> {
        let ProbeState {
            products: [motor, both, floor],
            seconds,
            ..
        } = self.state;
        if seconds < 3.0 || motor <= 1e-4 {
            return None;
        }
        let gain = both / motor;
        let rest = (floor - gain * both).max(0.0);
        let looks = seconds.min(MEMORY) / LOOK;
        Some((
            gain,
            trimline::nalgebra::ComplexField::sqrt(rest / motor / looks),
        ))
    }
}

impl Controller for Probe {
    type Scalar = f32;
    type Input = [f32; 2];
    type Output = ();
    type State = ProbeState;

    /// `None` if something is not a number.
    fn step(&mut self, input: &[f32; 2], time: Elapsed<f32>) -> Option<()> {
        if !(time.is_valid() && input.iter().all(|x| x.is_finite())) {
            return None;
        }
        let (state, seconds) = (&mut self.state, time.since_last);
        let mut fast = [0.0; 2];
        for (i, value) in input.iter().enumerate() {
            fast[i] = *value;
            for (quick, slow) in state.quick[i].iter_mut().zip(&mut state.slow[i]) {
                *quick += (fast[i] - *quick) * seconds / (seconds + BAND.0);
                *slow += (fast[i] - *slow) * seconds / (seconds + BAND.1);
                fast[i] = *quick - *slow;
            }
        }
        state.seconds += seconds;
        let share = (seconds / state.seconds.min(MEMORY)).min(1.0);
        for (product, now) in
            state
                .products
                .iter_mut()
                .zip([fast[0] * fast[0], fast[0] * fast[1], fast[1] * fast[1]])
        {
            *product += (now - *product) * share;
        }
        Some(())
    }

    fn state(&self) -> ProbeState {
        self.state
    }

    fn restore(&mut self, state: ProbeState) {
        self.state = state;
    }
}
