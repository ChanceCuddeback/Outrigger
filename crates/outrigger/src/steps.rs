//! Finds the steps from how fast the foot and the shank turn.
//!
//! While you walk, both turn in the same way in every step:
//!
//! 1. **Heel strike.** The heel touches the floor, and the foot slaps down. Before that, both have swung forward.
//! 2. **Flat.** The foot lies on the floor and does not turn.
//! 3. **Heel off.** The heel comes up, faster and faster, until the toes leave the floor.
//! 4. **Swing.** Foot and shank turn the other way, until the next heel strike.
//!
//! Down stairs, the toes land first and the heel comes down after that. A landing also shakes the foot. With [`feel`](Steps::feel), the accelerometer
//! tells when that is, whichever part of the foot lands.
//!
//! [`Steps`] looks for these marks, one after the other. How large they have to be depends on the last steps, so that slow
//! walking works as well.
//!
//! # What does not work
//!
//! - **It only knows the past.** It takes the heel strike to be 35 ms after the foot has begun to turn with the toes down. That fitted
//!   one recorded person and one simulated one to about 10 ms. Others may lower their foot sooner or later.
//! - It cannot see the floor. A leg that swings in the air and stops looks like a step.
//! - Steps in which the shank turns forward with less than 1 rad/s, such as shuffling, are not found.
//! - **Without [`feel`](Steps::feel), it is wrong down stairs.** There the toes land first. They point down well before that, which looks like a heel
//!   strike. With the gyroscopes alone, 87 of 210 landings of three people were found within 0.1 s, and 201 with it.
//! - Somebody who kicks something at the end of the swing seems to land. The knee hitting its stop is no landing, so a jolt does not count in the
//!   first 0.04 s after the shank gets slow.
//! - It has been tried on recordings of healthy people, see `recordings/README.md`, and in simulation, but not on the sensors of a device. An
//!   accelerometer with a strong filter may not feel the jolt.

use trimline::{
    nalgebra::{ComplexField, Vector3},
    skeg::{Controller, Elapsed},
};

/// What the foot does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Nobody knows yet, as at the start or after a gap in the readings. Do not push.
    Unknown,
    /// The leg swings forward. The foot is in the air.
    Swing,
    /// The heel is on the floor, and the toes come down.
    HeelStrike,
    /// The whole foot is on the floor.
    Flat,
    /// The heel is up, and the toes are on the floor.
    HeelOff,
}

/// Where in the step the leg is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gait {
    /// What the foot does.
    pub phase: Phase,
    /// The time since the heel touched the floor, in s. `None` if there was no step in the last 3 s.
    pub since_strike: Option<f32>,
    /// How much of the time on the floor is over, from 0 to 1, if this step is like the last ones. `None` in the air, and
    /// until it has seen a whole step.
    pub stance: Option<f32>,
}

/// Finds steps. See the [module docs](self).
///
/// The input is how fast the foot and the shank turn around the axis of the ankle, in rad/s. The way in which both turn while
/// the leg swings forward is positive.
///
/// The time is that since the last reading that was used, so a gap adds up. After more than 0.1 s, it starts anew.
#[derive(Clone, Copy, Debug, Default)]
pub struct Steps {
    state: StepsState,
}

/// What [`Steps`] remembers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepsState {
    phase: Phase,
    /// The fastest forward turn of the shank in this swing, in rad/s. 0 until it is fast enough.
    swing: f32,
    /// The same in the last steps. 0 if there were none.
    usual_swing: f32,
    /// The fastest turn with the toes down since the heel came up, in rad/s, as a positive number.
    push: f32,
    /// For how long the foot has hardly turned, in s.
    quiet: f32,
    /// For how long the foot has turned with the toes down, in s.
    down: f32,
    /// For how long the foot has hardly turned while the shank tips forward over it, in s.
    carried: f32,
    /// For how long the shank has been slow after a swing, in s.
    settled: f32,
    /// How long ago the two gyroscopes alone would have said that the heel touched the floor, in s.
    guess: Option<f32>,
    felt: Option<Felt>,
    since_strike: Option<f32>,
    /// How long the foot was on the floor in the last steps, in s.
    usual_stance: Option<f32>,
}

/// What the accelerometer of the foot tells about landings.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Felt {
    /// What it read in the last moments, in m/s².
    usual: Vector3<f32>,
    /// How long ago there was a jolt, in s.
    since_jolt: f32,
    /// In which share of the last steps there was one, from 0 to 1.
    often: f32,
}

impl Default for StepsState {
    fn default() -> Self {
        Self {
            phase: Phase::Unknown,
            swing: 0.0,
            usual_swing: 0.0,
            push: 0.0,
            quiet: 0.0,
            down: 0.0,
            carried: 0.0,
            settled: 0.0,
            guess: None,
            felt: None,
            since_strike: None,
            usual_stance: None,
        }
    }
}

/// In a gap longer than this, in s, a whole phase can hide.
const LONGEST_GAP: f32 = 0.1;
/// Without a step for so many s, the last ones say nothing anymore.
const FORGET: f32 = 3.0;
/// The shank turns at least this fast in a swing, in rad/s.
const SLOWEST_SWING: f32 = 1.0;
/// So many s before the heel touches the floor, the foot already begins to turn with the toes down. It was about 0.03 in a recording
/// of one person, and 0.04 in a simulated one.
const LOWERING: f32 = 0.035;
/// If the foot hardly turns for so many s after a swing, it is on the floor. Before a heel strike it does so for a moment, too.
const FLAT_LANDING: f32 = 0.1;
/// A foot that lands changes what its accelerometer reads by more than this, in m/s², compared to the moments before.
const JOLT: f32 = 12.0;
/// The same for each rad/s with which the shank swung forward, in m/s² per rad/s.
const SHAKY: f32 = 3.0;
/// A jolt less than so many s after the shank was still swinging is no landing. Then the knee has hit its stop.
const KNEE: f32 = 0.04;
/// How long these moments are, in s.
const BEFORE: f32 = 0.01;
/// A jolt is noticed about so many s after the foot has touched the floor.
const SHAKES: f32 = 0.01;
/// How much the last step counts among the usual ones.
const NEWEST: f32 = 0.3;

impl Steps {
    /// Knows nothing yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Takes what the accelerometer of the foot reads, in m/s², along any axes. Call it right before each [`step`](Controller::step), with the same time.
    ///
    /// With that, it waits for the jolt of the landing. Without it, it has to guess from how the foot turns, and then it is wrong down stairs. If
    /// there is no jolt in the last steps, as on a soft sole, it goes back to guessing. Readings that make no sense are skipped.
    pub fn feel(&mut self, accel: &Vector3<f32>, time: Elapsed<f32>) {
        if !(accel.iter().all(ComplexField::is_finite) && time.is_valid()) {
            return;
        }
        let seconds = time.since_last;
        let new = Felt {
            usual: *accel,
            since_jolt: f32::INFINITY,
            often: 1.0,
        };
        // A fast leg shakes more, also in the air.
        let jolt = JOLT.max(SHAKY * self.state.swing);
        let felt = self.state.felt.get_or_insert(new);
        if seconds > LONGEST_GAP {
            (felt.usual, felt.since_jolt) = (new.usual, new.since_jolt);
            return;
        }
        let change = accel - felt.usual;
        felt.since_jolt = if change.norm() > jolt {
            0.0
        } else {
            felt.since_jolt + seconds
        };
        felt.usual += change * (seconds / (seconds + BEFORE));
    }
}

impl StepsState {
    fn step(&mut self, foot: f32, shank: f32, time: f32) {
        if time > LONGEST_GAP {
            // The usual step is still the same, but nobody knows which phase this is.
            self.phase = Phase::Unknown;
            (self.swing, self.push, self.quiet, self.down) = (0.0, 0.0, 0.0, 0.0);
            (self.carried, self.settled, self.guess) = (0.0, 0.0, None);
        }
        self.since_strike = self
            .since_strike
            .map(|since| since + time)
            .filter(|since| *since < FORGET);
        if self.since_strike.is_none() {
            (self.usual_swing, self.usual_stance) = (0.0, None);
        }

        // A slow step has a slow slap and a slow push, too.
        let slow = f32::max(0.4, 0.1 * self.usual_swing);
        self.quiet = if foot.abs() < slow {
            self.quiet + time
        } else {
            0.0
        };
        self.down = if foot < 0.0 { self.down + time } else { 0.0 };

        self.carried = if foot.abs() < slow && shank < 0.0 {
            self.carried + time
        } else {
            0.0
        };
        self.guess = self.guess.map(|ago| ago + time);

        // This is the clearest mark of all, so it counts in every phase.
        let fast = f32::max(SLOWEST_SWING, 0.4 * self.usual_swing);
        if shank > fast && self.phase != Phase::Swing {
            self.phase = Phase::Swing;
            (self.swing, self.guess) = (0.0, None);
        }
        match self.phase {
            Phase::Unknown => {
                if self.quiet > 0.1 {
                    self.phase = Phase::Flat;
                }
            }
            Phase::Swing => {
                if shank > fast {
                    self.swing = self.swing.max(shank);
                }
                let swung = self.swing > 0.0 && shank < 0.25 * self.swing;
                self.settled = if swung { self.settled + time } else { 0.0 };
                // The foot slaps down, or it was put down flat and lies still.
                let guess = if swung && foot < -slow && self.down > LOWERING {
                    Some(self.down - LOWERING)
                } else if swung && self.quiet > FLAT_LANDING {
                    Some(self.quiet)
                } else {
                    None
                };
                self.guess = self.guess.or(guess);
                // Down stairs, the toes come down long before they touch the floor. So if landings can be felt, wait for that.
                let waits = self.felt.is_some_and(|felt| felt.often > 0.5);
                let landed = self.felt.is_some_and(|felt| felt.since_jolt == 0.0);
                if self.settled > KNEE && landed {
                    self.strike(SHAKES);
                } else if let Some(ago) = self.guess
                    && (!waits || self.carried > FLAT_LANDING)
                {
                    self.strike(ago);
                } else if self.swing == 0.0 && self.quiet > 0.1 {
                    // The foot was lifted and put down again.
                    self.phase = Phase::Flat;
                }
            }
            Phase::HeelStrike => {
                if self.quiet > 0.02 {
                    self.phase = Phase::Flat;
                }
            }
            Phase::Flat => {
                if self.down > 0.02 && foot < -2.0 * slow {
                    self.phase = Phase::HeelOff;
                    self.push = 0.0;
                }
            }
            Phase::HeelOff => {
                self.push = self.push.max(-foot);
                if -foot < 0.5 * self.push {
                    self.lift();
                }
            }
        }
    }

    /// The heel has touched the floor, so many s ago.
    fn strike(&mut self, ago: f32) {
        self.usual_swing = if self.usual_swing > 0.0 {
            self.usual_swing + NEWEST * (self.swing - self.usual_swing)
        } else {
            self.swing
        };
        self.phase = Phase::HeelStrike;
        self.since_strike = Some(ago);
        self.guess = None;
        self.swing = 0.0;
    }

    /// The toes have left the floor, or the heel has come down again.
    fn lift(&mut self) {
        // A step has a strong push. Without one, somebody only shifted their weight.
        if self.push < SLOWEST_SWING {
            self.phase = Phase::Flat;
            return;
        }
        self.phase = Phase::Swing;
        (self.swing, self.guess) = (0.0, None);
        if let Some(stance) = self.since_strike {
            if let Some(felt) = &mut self.felt {
                let jolt = felt.since_jolt < stance + LONGEST_GAP;
                felt.often += NEWEST * (f32::from(u8::from(jolt)) - felt.often);
            }
            let usual = self.usual_stance.unwrap_or(stance);
            self.usual_stance = Some(usual + NEWEST * (stance - usual));
        }
    }
}

impl Controller for Steps {
    type Scalar = f32;
    type Input = [f32; 2];
    type Output = Gait;
    type State = StepsState;

    /// Uses a reading. `None` if it or the time makes no sense, such as NaN.
    fn step(&mut self, &[foot, shank]: &[f32; 2], time: Elapsed<f32>) -> Option<Gait> {
        if !(foot.is_finite() && shank.is_finite() && time.is_valid()) {
            return None;
        }
        let state = &mut self.state;
        state.step(foot, shank, time.since_last);
        let on_floor = matches!(
            state.phase,
            Phase::HeelStrike | Phase::Flat | Phase::HeelOff
        );
        let stance = state
            .since_strike
            .zip(state.usual_stance)
            .filter(|_| on_floor);
        Some(Gait {
            phase: state.phase,
            since_strike: state.since_strike,
            stance: stance.map(|(since, usual)| (since / usual).min(1.0)),
        })
    }

    fn state(&self) -> StepsState {
        self.state
    }

    fn restore(&mut self, state: StepsState) {
        self.state = state;
    }
}
