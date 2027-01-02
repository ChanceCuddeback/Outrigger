//! Helps the ankle to push off, from the IMUs to the torque.
//!
//! [`Assist`] puts the parts together: the angle of the ankle, the phase of the step, a [`Law`] that says how much to push, and the
//! limits of the motor.
//!
//! | Law | How it decides | Good to know |
//! | --- | --- | --- |
//! | [`Rest`] | Never pushes | What the others have to beat |
//! | [`Profile`] | By how much of the step is over | Expects a step like the last ones |
//! | [`Follow`] | By how far the shank leans forward | Follows the person, also if a step takes longer |
//! | [`Shaping`](crate::shaping::Shaping) | By where the whole leg is | Trained on the torques of healthy ankles |
//! | [`Amplified`](crate::insole::Amplified) | By that, and by how the floor pushes | Needs an insole, see [`Assist::step_on`] |
//!
//! All torques here push the toes **down** if they are positive.
//!
//! For two legs, take one [`Assist`] for each.
//!
//! These laws are simple, and a person may walk worse with them than without the device. Nothing here is safe to wear.

use trimline::{
    imu::Imu,
    skeg::{Controller, Elapsed},
};

use crate::{
    ankle::{Ankle, Hinge, JointAngle, JointAngleState},
    insole::Load,
    limits::{Guard, GuardState, Limits},
    steps::{Gait, Phase, Steps, StepsState},
};

/// Says how much to push at a moment.
pub trait Law {
    /// The torque that pushes the toes down, in N·m.
    fn torque(&self, gait: &Gait, ankle: &Ankle) -> f32;

    /// The same with an insole. `None` if there is none, or if it failed. Most laws do not need it.
    fn torque_on(&self, gait: &Gait, ankle: &Ankle, load: Option<&Load>) -> f32 {
        let _ = load;
        self.torque(gait, ankle)
    }
}

/// Never pushes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Rest;

impl Law for Rest {
    fn torque(&self, _: &Gait, _: &Ankle) -> f32 {
        0.0
    }
}

/// Pushes a bit later than in the middle of the step, up to a peak, and lets go before the toes leave the floor.
///
/// The times are shares of the time that the foot is on the floor, from 0 to 1, in this order. Zhang and others found the best
/// ones for each person by measuring breath (Science, 2017).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Profile {
    /// The torque at the peak, in N·m.
    pub torque: f32,
    /// When it starts.
    pub start: f32,
    /// When the peak is.
    pub peak: f32,
    /// When it is over.
    pub end: f32,
}

/// Pushes like a spring between the shank and the foot, that begins to tighten when the shank leans forward.
///
/// The shank leans most when the toes leave the floor. So the spring gets weaker in the last fifth of the time on the floor, and is
/// gone at the end of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Follow {
    /// In N·m/rad.
    pub stiffness: f32,
    /// How far the shank leans forward when it starts, in rad. This depends on where 0 is, see [`JointAngle::stand`].
    pub from: f32,
}

/// From this share of the time on the floor, [`Follow`] lets go.
const FADE: f32 = 0.8;

/// Whether the foot can push against the floor, in a step that is like the last ones.
fn can_push(gait: &Gait) -> Option<f32> {
    gait.stance
        .filter(|_| matches!(gait.phase, Phase::Flat | Phase::HeelOff))
}

impl Law for Profile {
    fn torque(&self, gait: &Gait, _: &Ankle) -> f32 {
        let Some(stance) = can_push(gait) else {
            return 0.0;
        };
        let way = if stance < self.peak {
            (stance - self.start) / (self.peak - self.start)
        } else {
            (self.end - stance) / (self.end - self.peak)
        };
        // Smooth at both ends. If two times are the same, this is NaN, and the guard lets go.
        let way = way.clamp(0.0, 1.0);
        self.torque * way * way * (3.0 - 2.0 * way)
    }
}

impl Law for Follow {
    fn torque(&self, gait: &Gait, ankle: &Ankle) -> f32 {
        // A person who stands can lean forward, too. Only a step counts.
        let Some(stance) = can_push(gait) else {
            return 0.0;
        };
        let fade = ((1.0 - stance) / (1.0 - FADE)).clamp(0.0, 1.0);
        (self.stiffness * (-ankle.shank_tilt - self.from)).max(0.0) * fade
    }
}

/// What the motor has to do, and why.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    /// The torque that pushes the toes down, in N·m.
    pub torque: f32,
    /// Where in the step the leg is. `None` if the last reading made no sense.
    pub gait: Option<Gait>,
    /// The angles. `None` if the last reading made no sense.
    pub ankle: Option<Ankle>,
}

/// All of it, from the readings of both IMUs to the torque. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Assist<L> {
    angle: JointAngle,
    steps: Steps,
    law: L,
    guard: Guard,
    /// The time since the last reading that made sense, in s.
    missed: f32,
}

/// What [`Assist`] remembers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AssistState {
    angle: JointAngleState,
    steps: StepsState,
    guard: GuardState,
    missed: f32,
}

impl<L: Law> Assist<L> {
    /// For IMUs that sit in this way.
    #[must_use]
    pub fn new(hinge: Hinge, law: L, limits: Limits) -> Self {
        Self {
            angle: JointAngle::new(hinge),
            steps: Steps::new(),
            law,
            guard: Guard::new(limits),
            missed: 0.0,
        }
    }

    /// Like [`step`](Controller::step), with what an insole says at the same time.
    pub fn step_on(
        &mut self,
        imus: &[Imu<f32>; 2],
        load: Option<&Load>,
        time: Elapsed<f32>,
    ) -> Option<Command> {
        if !time.is_valid() {
            return None;
        }
        let since_used = Elapsed::seconds(self.missed + time.since_last);
        let ankle = self.angle.step(imus, since_used);
        let gait = ankle.and_then(|ankle| {
            self.steps.feel(&imus[0].accel, since_used);
            self.steps.step(&ankle.turning, since_used)
        });
        self.missed = if gait.is_some() {
            0.0
        } else {
            since_used.since_last
        };
        let wanted = gait
            .zip(ankle)
            .map(|(gait, ankle)| self.law.torque_on(&gait, &ankle, load));
        Some(Command {
            torque: self.guard.step(&wanted, time)?,
            gait,
            ankle,
        })
    }

    /// Makes the present angles 0, see [`JointAngle::stand`].
    pub fn stand(&mut self) -> bool {
        self.angle.stand()
    }
}

impl<L: Law> Controller for Assist<L> {
    type Scalar = f32;
    type Input = [Imu<f32>; 2];
    type Output = Command;
    type State = AssistState;

    /// Uses a reading of foot and shank. If it makes no sense, such as NaN, the motor lets go, and that is the command.
    ///
    /// `None` only if the time makes no sense. Switch the motor off if that goes on.
    fn step(&mut self, imus: &[Imu<f32>; 2], time: Elapsed<f32>) -> Option<Command> {
        self.step_on(imus, None, time)
    }

    fn state(&self) -> AssistState {
        AssistState {
            angle: self.angle.state(),
            steps: self.steps.state(),
            guard: self.guard.state(),
            missed: self.missed,
        }
    }

    fn restore(&mut self, state: AssistState) {
        self.angle.restore(state.angle);
        self.steps.restore(state.steps);
        self.guard.restore(state.guard);
        self.missed = state.missed;
    }
}
