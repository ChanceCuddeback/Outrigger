//! Decides when the device does not know enough to push.
//!
//! It never asks whether a movement looks familiar. Stepping over a log is new each time, and still fine. It only asks whether the
//! **sensors contradict each other**, or physics. If they do, the motor lets go, and only comes back after a second without any
//! contradiction. If the same happens again soon, it waits twice as long each time, up to 16 s.
//!
//! | Doubt | What cannot be |
//! | --- | --- |
//! | [`nonsense`](Doubts::nonsense) | A reading that is not a number |
//! | [`flying`](Doubts::flying) | The toes come up fast, as only in the air, and the insole says that somebody stands on it |
//! | [`bent`](Doubts::bent) | The encoder of the motor and the IMUs disagree about how the ankle moves, by more than the cuff gives, or about where it is on average |
//! | [`steep`](Doubts::steep) | The ground is steeper than anybody walks on, so the IMU on the foot has slipped |
//! | [`weight`](Doubts::weight) | Both insoles together do not carry the person, on average over 2 s |
//!
//! # What it does not notice
//!
//! - An insole that reads somewhat too much or too little. [`Probe`](crate::probe::Probe) looks for that.
//! - An IMU that has slowly turned by less than 17°. On the foot, that makes the torque wrong by up to 25 %.
//! - Anything about the insole of a device for one leg, as long as it reads nothing in the air.
//! - It lets go when somebody sits down, because the chair carries a part of the weight. That is on purpose.

use trimline::{
    imu::GRAVITY,
    skeg::{Controller, Elapsed},
};

/// What the sensors say at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Evidence {
    /// Whether all readings are numbers.
    pub sensible: bool,
    /// How hard the floor pushes on this foot, in N/kg.
    pub force: f32,
    /// How fast the toes go up, in rad/s.
    pub foot_rate: f32,
    /// The angle of the ankle by the encoder of the motor, in rad. It is 0 where that of the IMUs is.
    pub motor: f32,
    /// The angle of the ankle by the IMUs, in rad, and how fast it changes, in rad/s.
    pub ankle: f32,
    /// See `ankle`.
    pub ankle_rate: f32,
    /// What the motor does, in N·m. The more it is, the more the cuff gives.
    pub torque: f32,
    /// How hard the floor pushes on both feet together, in N/kg. `None` if there is only one insole.
    pub both: Option<f32>,
    /// Whether the ground seems steeper than anybody walks on.
    pub steep: bool,
}

/// Why the motor has to let go.
#[expect(
    clippy::struct_excessive_bools,
    reason = "each of them can be true at the same time as any other"
)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Doubts {
    /// A reading is not a number.
    pub nonsense: bool,
    /// The foot flies, and is loaded.
    pub flying: bool,
    /// Encoder and IMUs disagree.
    pub bent: bool,
    /// The insoles do not carry the person.
    pub weight: bool,
    /// The ground cannot be so steep.
    pub steep: bool,
    /// There was a doubt less than a second ago, or it has just begun.
    pub waiting: bool,
}

impl Doubts {
    /// Whether the motor may push.
    #[must_use]
    pub const fn sure(&self) -> bool {
        !(self.nonsense || self.flying || self.bent || self.weight || self.steep || self.waiting)
    }
}

/// Collects evidence, and says when to let go.
#[derive(Clone, Copy, Debug, Default)]
pub struct Caution {
    state: CautionState,
}

/// What [`Caution`] remembers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CautionState {
    /// For how long there was no doubt, in s.
    calm: f32,
    /// How long that has to be, in s.
    wait: f32,
    /// For how long something was wrong with the foot and with the bend, in s.
    flying: f32,
    bent: f32,
    /// The last angle by the encoder, in rad.
    motor: Option<f32>,
    /// How far encoder and gyroscopes have moved apart lately, in rad.
    moved: f32,
    /// How far encoder and IMUs are apart on average, in rad.
    apart: f32,
    /// The average force on both feet, in N/kg.
    both: Option<f32>,
}

impl Default for CautionState {
    fn default() -> Self {
        Self {
            calm: 0.0,
            wait: CALM,
            flying: 0.0,
            bent: 0.0,
            motor: None,
            moved: 0.0,
            apart: 0.0,
            both: None,
        }
    }
}

/// So long there must be no doubt before it pushes again, in s.
const CALM: f32 = 1.0;
/// It waits so long at most, in s, if there is a new doubt again and again.
const LONGEST_CALM: f32 = 16.0;
/// After so much time without a doubt, in s, the past is forgotten.
const FORGIVES: f32 = 20.0;
/// The toes only come up this fast in the air, in rad/s.
const FLIES: f32 = 3.0;
/// This much on the insole is more than noise, in N/kg. It is 20 % of the weight.
const LOADED: f32 = 0.2 * GRAVITY as f32;
/// So long it has to last, in s. When the foot leaves the floor, the insole is a bit late.
const FLYING_FOR: f32 = 0.04;
/// How far encoder and gyroscopes may move apart, in rad: 7°, and more for each N·m of the motor.
const BEND: (f32, f32) = (0.12, 0.006);
/// So much of the past counts for that, in s. The gyroscopes drift, so it cannot be long.
const LATELY: f32 = 2.0;
/// How far encoder and IMUs may be apart on average, in rad. It is 17°, because the shank's IMU is off by 10° and more while
/// somebody walks.
const APART: f32 = 0.3;
/// So long that has to last, in s.
const BENT_FOR: f32 = 0.05;
/// How long the average of the weight reaches back, in s.
const WEIGH: f32 = 1.0;
/// What the average may be, as shares of the weight. Going down stairs or stopping changes it for a while.
const WEIGHT: (f32, f32) = (0.7, 1.35);
/// After a longer gap than this, in s, it starts anew.
const LONGEST_GAP: f32 = 0.1;

impl Caution {
    /// Not sure yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
}

impl Controller for Caution {
    type Scalar = f32;
    type Input = Evidence;
    type Output = Doubts;
    type State = CautionState;

    /// `None` only if the time makes no sense.
    fn step(&mut self, evidence: &Evidence, time: Elapsed<f32>) -> Option<Doubts> {
        if !time.is_valid() {
            return None;
        }
        let seconds = time.since_last;
        if seconds > LONGEST_GAP {
            self.state = CautionState::default();
        }
        let state = &mut self.state;
        let numbers = [
            evidence.force,
            evidence.foot_rate,
            evidence.motor,
            evidence.ankle,
            evidence.ankle_rate,
            evidence.torque,
            evidence.both.unwrap_or(0.0),
        ];
        let nonsense = !(evidence.sensible && numbers.iter().all(|number| number.is_finite()));
        let lasts = |before: f32, now: bool| if now { before + seconds } else { 0.0 };
        if !nonsense {
            state.flying = lasts(
                state.flying,
                evidence.foot_rate > FLIES && evidence.force > LOADED,
            );
            let turned = state.motor.map_or(0.0, |last| {
                evidence.motor - last - evidence.ankle_rate * seconds
            });
            state.motor = Some(evidence.motor);
            let share = seconds / (seconds + LATELY);
            state.moved = (state.moved + turned) * (1.0 - share);
            state.apart += (evidence.motor - evidence.ankle - state.apart) * share;
            let most = BEND.0 + BEND.1 * evidence.torque.abs();
            state.bent = lasts(
                state.bent,
                state.moved.abs() > most || state.apart.abs() > APART,
            );
            state.both = evidence.both.map(|both| {
                // It begins with what should be, so that the first steps are no surprise.
                let last = state.both.unwrap_or(GRAVITY as f32);
                last + (both - last) * seconds / (seconds + WEIGH)
            });
        }
        let share = state.both.map_or(1.0, |both| both / GRAVITY as f32);
        let mut doubts = Doubts {
            nonsense,
            flying: state.flying > FLYING_FOR,
            bent: state.bent > BENT_FOR,
            weight: !(WEIGHT.0..=WEIGHT.1).contains(&share),
            steep: evidence.steep,
            waiting: false,
        };
        if doubts.sure() {
            state.calm += seconds;
        } else {
            // A doubt that follows a short calm makes the next wait longer.
            if state.calm > FORGIVES {
                state.wait = CALM;
            } else if state.calm >= CALM {
                state.wait = (2.0 * state.wait).min(LONGEST_CALM);
            }
            state.calm = 0.0;
        }
        doubts.waiting = state.calm < state.wait;
        Some(doubts)
    }

    fn state(&self) -> CautionState {
        self.state
    }

    fn restore(&mut self, state: CautionState) {
        self.state = state;
    }
}
