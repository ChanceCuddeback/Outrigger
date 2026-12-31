//! A controller that only reacts to what happens now.
//!
//! It never guesses where in a step somebody is, or what comes next. So it does not matter whether the person walks, climbs stairs, stands,
//! or steps over a log. In each moment:
//!
//! 1. The insole and the tilt of the foot say how much torque the ankle has to hold. See [`moment`](crate::moment).
//! 2. The motor takes a fixed share of that.
//! 3. If the sensors contradict each other, the motor lets go, until they have agreed for a second. See [`doubt`](crate::doubt).
//!
//! # What it needs
//!
//! An insole **under** the plate of the exoskeleton, so that it feels calf and motor together. IMUs on foot and shank, and the encoder
//! of the motor. Call [`Reactive::stand`] once while the person stands upright on level ground.
//!
//! # Is this the best torque?
//!
//! It is the best one for a simple goal: as little effort of the calf as possible, for as little heat of the motor. If both grow with the
//! square of the torque, the best motor takes the same share in each moment, whatever the movement is. What is left to win is then to know
//! the torque of the ankle better, and sooner.
//!
//! A person may want something else, such as more help at push-off. That is another goal, and only people can tell.
//!
//! # What does not work
//!
//! - It feeds itself a little. The motor pushes the floor, the insole feels that, and the motor pushes more. With a share of 15 %, that is a
//!   factor of 1.18 and calms down. This is why the share is never more than a half.
//! - It only helps to push the toes down. It does not lift the toes in the air.

use trimline::{
    imu::Imu,
    skeg::{Controller, Elapsed},
};

use crate::{
    ankle::{Ankle, Hinge, JointAngle},
    doubt::{Caution, Doubts, Evidence},
    insole::{Insole, Load},
    limits::{Guard, Limits},
    moment::Correction,
    probe::{Probe, Wiggle},
};

/// What belongs to the person and to what they want.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// The weight of the person with everything they carry, in kg.
    pub kg: f32,
    /// How far the ankle is above the insole, in m.
    pub height: f32,
    /// Which part of the torque the motor takes, from 0 to 0.5.
    pub share: f32,
    /// This much it pushes at least while the foot is on the floor, in N·m, so that the cuff has no slack when it matters. Slightly more
    /// than the friction of the motor is enough.
    pub snug: f32,
    /// How hard it wiggles to check the insole, in N·m. 0 if it should not. See [`probe`](crate::probe).
    pub wiggle: f32,
    /// What was learned from recordings. All 0 for physics alone.
    pub correction: Correction,
}

/// What the sensors of one leg read at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Senses<const N: usize> {
    /// On foot and shank.
    pub imus: [Imu<f32>; 2],
    /// The force sensors.
    pub insole: [f32; N],
    /// The angle of the ankle by the motor, in rad. Toes up is positive. It does not matter where 0 is.
    pub encoder: f32,
    /// How hard the floor pushes on the other foot, in N/kg, from its own [`Answer`]. `None` without another device.
    pub other: Option<f32>,
}

/// What comes out, and why.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Answer {
    /// What the motor has to do, in N·m. Positive pushes the toes down.
    pub torque: f32,
    /// What the ankle has to hold, calf and motor together, in N·m. It says so even if it is not sure. `None` without good readings.
    pub needs: Option<f32>,
    /// What the floor does.
    pub load: Option<Load>,
    /// How ankle and shank are turned, by the IMUs.
    pub ankle: Option<Ankle>,
    /// Why it does not push.
    pub doubts: Doubts,
}

/// The controller for one ankle. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Reactive<const N: usize> {
    settings: Settings,
    ankle: JointAngle,
    insole: Insole<N>,
    caution: Caution,
    guard: Guard,
    wiggle: Wiggle,
    probe: Probe,
    /// Encoder minus IMUs, now and while standing, in rad.
    apart: Option<f32>,
    zero: Option<f32>,
    /// The last torque, and the wiggle as late as the insole is, in N·m.
    torque: f32,
    wiggled: f32,
}

/// More would leave the floor to answer to the motor more than to the person.
const LARGEST_SHARE: f32 = 0.5;
/// What is slower than this comes through the insole, in Hz. Late torque is wrong torque.
const CUTOFF: f32 = 40.0;
/// As late as the motor and the insole are together, as a time constant in s.
const LATE: f32 = 0.008;

impl<const N: usize> Reactive<N> {
    /// `places` and `scale` are those of the [`Insole`]. With settings that make no sense, such as NaN or negative ones, it never pushes.
    #[must_use]
    pub fn new(
        hinge: Hinge,
        places: [f32; N],
        scale: f32,
        settings: Settings,
        limits: Limits,
    ) -> Self {
        let Settings {
            kg,
            height,
            share,
            snug,
            wiggle,
            ..
        } = settings;
        let sane = [kg, height, share, snug, wiggle]
            .iter()
            .all(|number| number.is_finite() && *number >= 0.0);
        let limits = if sane {
            limits
        } else {
            Limits {
                strongest: 0.0,
                ..limits
            }
        };
        Self {
            settings: Settings {
                share: share.min(LARGEST_SHARE),
                ..settings
            },
            ankle: JointAngle::new(hinge),
            insole: Insole::new(places, scale).cutoff(CUTOFF),
            caution: Caution::new(),
            guard: Guard::new(limits),
            wiggle: Wiggle::new(wiggle),
            probe: Probe::new(),
            apart: None,
            zero: None,
            torque: 0.0,
            wiggled: 0.0,
        }
    }

    /// Learns where 0 is, from a person who stands upright and still. `false` if there was no good reading yet.
    ///
    /// Before this and for a second after it, it does not push.
    pub fn stand(&mut self) -> bool {
        let Some(apart) = self.apart else {
            return false;
        };
        let Some([foot, shank]) = self.ankle.tilts() else {
            return false;
        };
        // Afterwards, the IMUs say 0.
        self.zero = Some(apart + foot - shank);
        // All angles have jumped, so it has to begin anew.
        self.caution = Caution::new();
        self.ankle.stand()
    }

    /// How much the insole reads for each N·m of the motor, and how uncertain that is. It should be 1.
    ///
    /// `None` without a wiggle. It only works while somebody stands, and tends to be too low. See [`probe`](crate::probe).
    #[must_use]
    pub fn insole_gain(&self) -> Option<(f32, f32)> {
        let (gain, spread) = self.probe.gain()?;
        // The motor also answers to what the insole feels of the wiggle.
        let more = 1.0 + self.settings.share * gain.max(0.0);
        Some((gain / more, spread / more))
    }

    /// Uses one reading. `None` only if the time makes no sense, such as NaN. Then nothing is remembered.
    pub fn step(&mut self, senses: &Senses<N>, time: Elapsed<f32>) -> Option<Answer> {
        if !time.is_valid() {
            return None;
        }
        let settings = &self.settings;
        let ankle = self.ankle.step(&senses.imus, time);
        let load = self.insole.step(&senses.insole, time);
        let apart = ankle
            .map(|ankle| senses.encoder - ankle.angle)
            .filter(|apart| apart.is_finite());
        self.apart = apart.or(self.apart);
        let force = load.map_or(0.0, |load| load.force);
        let doubts = self.caution.step(
            &Evidence {
                sensible: load.is_some() && apart.is_some(),
                force,
                foot_rate: ankle.map_or(0.0, |ankle| ankle.turning[0]),
                // Without a 0, only the movement can be compared.
                motor: ankle.zip(apart).map_or(0.0, |(ankle, apart)| {
                    ankle.angle + apart - self.zero.unwrap_or(apart)
                }),
                ankle: ankle.map_or(0.0, |ankle| ankle.angle),
                ankle_rate: ankle.map_or(0.0, |ankle| ankle.rate),
                torque: self.torque,
                both: senses.other.map(|other| other + force),
                steep: false,
            },
            time,
        )?;
        let needs = load.zip(ankle).map(|(load, ankle)| {
            // The encoder knows the shank better than its own IMU does.
            let bend = self.zero.map_or(ankle.angle, |zero| senses.encoder - zero);
            let tilt = ankle.angle + ankle.shank_tilt;
            let shank = if bend.is_finite() {
                tilt - bend
            } else {
                ankle.shank_tilt
            };
            settings.kg
                * settings
                    .correction
                    .corrected(&load, tilt, shank, settings.height)
        });
        let sure = doubts.sure() && self.zero.is_some();
        let on_floor = sure && force > 0.0;
        // In the air, and as long as it is not sure, that is nothing.
        let steady = needs.map(|needs| {
            if on_floor {
                (settings.share * needs).max(settings.snug)
            } else {
                0.0
            }
        });
        // It only wiggles if there is room for it, because it cannot pull.
        let room = on_floor && steady.is_some_and(|steady| steady >= settings.wiggle);
        let wiggle = self.wiggle.step(&room, time)?;
        let wanted = steady.map(|steady| steady + wiggle);
        self.torque = self.guard.step(&wanted, time)?;
        if settings.wiggle > 0.0 {
            self.wiggled += (wiggle - self.wiggled) * time.since_last / (time.since_last + LATE);
            self.probe.step(&[self.wiggled, needs.unwrap_or(0.0)], time);
        }
        Some(Answer {
            torque: self.torque,
            needs,
            load,
            ankle,
            doubts,
        })
    }
}
