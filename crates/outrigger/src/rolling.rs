//! A controller that only reacts to what happens now, and needs no force sensor: only IMUs on foot and shank, and the encoder of the motor.
//!
//! A distance sensor on each foot can help, but it works without, too. It is the smaller sister of [`reactive`](crate::reactive). It knows no steps, and nothing was trained. In each moment:
//!
//! 1. [`Footing`] finds out which part of the foot stands on the floor.
//! 2. That says **where** the floor pushes. With a flat foot, it follows the [`arc`] of a wheel under the shank, as people do. While the heel
//!    comes up, it moves on to the ball.
//! 3. Both devices tell each other which foot is on the floor. That says **how much** of the weight each foot carries.
//! 4. Force times distance is the torque of the ankle, and the motor takes a fixed share of it.
//!
//! On the way, it learns the errors of the gyroscopes, where the ball of the foot is, and how long the person takes to shift the weight.
//!
//! # When it does not push
//!
//! - A reading is missing, or the other device is silent.
//! - Encoder and gyroscopes disagree about how the ankle moves.
//! - The ground seems steeper than 20°. Then the IMU on the foot has slipped.
//! - Nothing has moved for a second or so. It cannot tell somebody who sits from somebody who stands.
//!
//! # What does not work
//!
//! - **It only believes that the feet carry the person.** If hands on a railing or a chair do, it pushes too hard for the ankle.
//! - Somebody who sits and moves the knees by 10° gets up to 4 N·m, with 78 kg and a share of 15 %.
//! - It takes the force to be the weight. If somebody lands hard or pushes off, the real force is larger.
//! - It needs one device on each leg.

use trimline::{
    imu::{GRAVITY, Imu},
    nalgebra::ComplexField,
    skeg::{Controller, Elapsed},
};

use crate::{
    ankle::{Ankle, Hinge, JointAngle},
    doubt::{Caution, Doubts, Evidence},
    footing::{Contact, Footing, Motion, Sole, arc},
    limits::{Guard, Limits},
};

/// What belongs to the person and to what they want.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// The weight of the person with everything they carry, in kg.
    pub kg: f32,
    /// How long the leg is from the hip to the floor, in m. It is about 0.53 times the height of the person.
    pub leg: f32,
    /// The shape of the foot.
    pub sole: Sole,
    /// Which part of the torque the motor takes, from 0 to 0.5.
    pub share: f32,
    /// This much it pushes at least while the foot carries, in N·m, so that the cuff has no slack when it matters.
    pub snug: f32,
}

/// What the sensors of one leg read at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Senses {
    /// On foot and shank.
    pub imus: [Imu<f32>; 2],
    /// The angle of the ankle by the motor, in rad. Toes up is positive. It does not matter where 0 is.
    pub encoder: f32,
    /// What a distance sensor beside the ball of the foot reads, in m, looking straight down along the foot. `None` without one, or if it sees
    /// nothing. It may come at a slower rate. Then give the last reading again.
    pub distance: Option<f32>,
    /// What the other foot does, from the last [`Answer`] of its own device. `None` if that is silent or does not know.
    pub other: Option<Contact>,
}

/// What comes out, and why.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Answer {
    /// What the motor has to do, in N·m. Positive pushes the toes down.
    pub torque: f32,
    /// What the ankle has to hold, calf and motor together, in N·m, if the feet carry the person. It says so even if it is not sure.
    pub needs: Option<f32>,
    /// What the foot does. The other device needs that. `None` without good readings, and then the other one lets go as well.
    pub contact: Option<Contact>,
    /// Why it does not push.
    pub doubts: Doubts,
}

/// The controller for one ankle. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Rolling {
    settings: Settings,
    ankle: JointAngle,
    footing: Footing,
    caution: Caution,
    guard: Guard,
    /// The last reading of the encoder, and that while standing, in rad.
    encoder: Option<f32>,
    zero: Option<f32>,
    /// The same for the distance sensor, in m.
    distance: Option<f32>,
    floor: Option<f32>,
    /// Which share of the weight this foot carries, from 0 to 1.
    carries: f32,
    /// Where the floor pushed when the heel came up, in m in front of the ankle, and how far up it was then, in rad.
    lifted: Option<(f32, f32)>,
    /// How long this person takes to shift the weight, in s, and how long ago the other foot has landed while this one was on the floor.
    shifts: f32,
    shifting: Option<f32>,
    /// What both feet did last.
    before: [Contact; 2],
    /// How far the shank leans on average, and how much it has moved lately, in rad.
    leaned: f32,
    moved: f32,
    torque: f32,
}

/// More would leave the calf less than the motor does.
const LARGEST_SHARE: f32 = 0.5;
/// The radius of the wheel under the shank, for each m of the leg.
const RADIUS: f32 = 0.3;
/// Where it touches the floor while the shank is upright, in m in front of the ankle. It differs by some cm between people. This is a guess.
/// Learning it from where the push is when the heel comes up made the torque worse on one of two simulated persons.
const OFFSET: f32 = 0.04;
/// Once the heel is up by this angle, in rad, the push has gone all the way to the tip.
const HEEL_UP: f32 = 0.25;
/// But it takes at least this much more, in rad.
const UPS: f32 = 0.1;
/// How long it takes to shift the weight from one foot to the other, in s, before it has learned that. And the least and the most.
const SHIFT: f32 = 0.12;
const SHIFTS: (f32, f32) = (0.06, 0.25);
/// How much a new step counts for that.
const NEW: f32 = 0.2;
/// How fast a foot that has left the floor is empty, in s.
const EMPTY: f32 = 0.02;
/// If the ground seems steeper than this, in rad, the IMU has slipped.
const STEEPEST: f32 = 0.35;
/// If the shank has moved less than the first, in rad, it does not help. From the second on, it helps in full.
const MOVES: (f32, f32) = (0.035, 0.105);
/// How long it remembers that, in s.
const REMEMBERS: f32 = 0.7;

impl Rolling {
    /// With settings that make no sense, such as NaN or negative ones, it never pushes.
    #[must_use]
    pub fn new(hinge: Hinge, settings: Settings, limits: Limits) -> Self {
        let Settings {
            kg,
            leg,
            sole,
            share,
            snug,
        } = settings;
        let positive = [kg, leg, sole.height, share, snug]
            .iter()
            .all(|number| number.is_finite() && *number >= 0.0);
        let sane = positive
            && [
                sole.heel,
                sole.ball,
                sole.tip,
                sole.imu[0],
                sole.imu[1],
                sole.eye,
            ]
            .iter()
            .all(ComplexField::is_finite);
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
            footing: Footing::new(sole),
            caution: Caution::new(),
            guard: Guard::new(limits),
            encoder: None,
            zero: None,
            distance: None,
            floor: None,
            carries: 0.5,
            lifted: None,
            shifts: SHIFT,
            shifting: None,
            before: [Contact::Flat; 2],
            leaned: 0.0,
            moved: 0.0,
            torque: 0.0,
        }
    }

    /// Learns where 0 is, from a person who stands upright and still, with straight knees, on level ground. `false` if there was no good
    /// reading yet.
    ///
    /// Before this and for a second after it, it does not push.
    pub fn stand(&mut self) -> bool {
        let Some(encoder) = self.encoder else {
            return false;
        };
        if !self.ankle.stand() {
            return false;
        }
        self.zero = Some(encoder);
        self.floor = self.distance;
        // All angles have jumped, so these have to begin anew.
        (self.footing, self.caution) = (Footing::new(self.footing.sole()), Caution::new());
        true
    }

    /// How long this person takes to shift the weight from one foot to the other, as learned, in s.
    #[must_use]
    pub const fn shifts(&self) -> f32 {
        self.shifts
    }

    /// The shape of the foot, with the ball where it was found to be.
    #[must_use]
    pub fn sole(&self) -> Sole {
        self.footing.sole()
    }

    /// Which share of the weight this foot carries by now, from what both feet do.
    fn shift(&mut self, mine: Contact, other: Contact, seconds: f32) -> f32 {
        let goal = match (mine, other) {
            (Contact::Air, _) => 0.0,
            (_, Contact::Air) => 1.0,
            // Somebody whose heel is up is about to leave.
            (Contact::Ball, Contact::Ball) => 0.5,
            (Contact::Ball, _) => 0.0,
            (_, Contact::Ball) => 1.0,
            _ => 0.5,
        };
        // From when the other foot lands until this one leaves, the weight goes over. Each step shows how long that takes.
        let [mine_before, other_before] = core::mem::replace(&mut self.before, [mine, other]);
        if mine == Contact::Air {
            if let Some(took) = self.shifting.take().filter(|_| mine_before != Contact::Air) {
                self.shifts += (took.max(SHIFTS.0).min(SHIFTS.1) - self.shifts) * NEW;
            }
        } else if other_before == Contact::Air && other != Contact::Air {
            self.shifting = Some(0.0);
        } else {
            self.shifting = self
                .shifting
                .map(|since| since + seconds)
                .filter(|since| *since < 2.0 * SHIFTS.1);
        }
        let most = seconds
            / if mine == Contact::Air {
                EMPTY
            } else {
                self.shifts
            };
        self.carries += (goal - self.carries).max(-most).min(most);
        self.carries
    }

    /// Uses one reading. `None` only if the time makes no sense, such as NaN. Then nothing is remembered.
    pub fn step(&mut self, senses: &Senses, time: Elapsed<f32>) -> Option<Answer> {
        if !time.is_valid() {
            return None;
        }
        let seconds = time.since_last;
        let ankle = self.ankle.step(&senses.imus, time);
        let encoder = Some(senses.encoder).filter(ComplexField::is_finite);
        self.encoder = encoder.or(self.encoder);
        let distance = senses
            .distance
            .filter(|distance| distance.is_finite() && *distance > 0.0);
        self.distance = distance.or(self.distance);
        let gap = distance
            .zip(self.floor)
            .map(|(distance, floor)| distance - floor);
        let motion = ankle.and_then(|ankle| {
            let push = self.ankle.foot_push(&senses.imus[0])?;
            Some(Motion {
                tilt: ankle.angle + ankle.shank_tilt,
                rate: ankle.turning[0],
                push,
                gap,
            })
        });
        let contact = motion.and_then(|motion| self.footing.step(&motion, time));
        // The encoder knows the ankle better than two IMUs, and the foot is calm more often than the shank.
        let seen = encoder
            .zip(motion)
            .zip(contact)
            .map(|((encoder, motion), contact)| {
                (encoder - self.zero.unwrap_or(encoder), motion.tilt, contact)
            });
        let steep = self.footing.ground().abs() > STEEPEST;
        let doubts = self.caution.step(
            &self.evidence(seen.map(|seen| seen.0), ankle, senses.other, steep),
            time,
        )?;

        let needs = seen
            .zip(senses.other)
            .map(|((bend, tilt, contact), other)| {
                let carries = self.shift(contact, other, seconds);
                let lean = bend - tilt;
                self.leaned += (lean - self.leaned) * seconds / (seconds + REMEMBERS);
                self.moved = (self.moved * REMEMBERS / (REMEMBERS + seconds))
                    .max((lean - self.leaned).abs());
                self.moment(contact, lean, tilt) * carries
            });
        let works = doubts.sure()
            && self.zero.is_some()
            && contact.is_some_and(|contact| contact != Contact::Air);
        let help = ((self.moved - MOVES.0) / (MOVES.1 - MOVES.0)).clamp(0.0, 1.0);
        let Settings { share, snug, .. } = self.settings;
        let wanted = needs.map(|needs| {
            if works {
                help * (share * needs).max(snug * self.carries)
            } else {
                0.0
            }
        });
        self.torque = self.guard.step(&wanted, time)?;
        Some(Answer {
            torque: self.torque,
            needs,
            contact,
            doubts,
        })
    }

    /// Where the floor pushes on this foot, in m in front of the ankle.
    fn place(&mut self, contact: Contact, lean: f32, tilt: f32) -> f32 {
        let sole = self.footing.sole();
        let radius = RADIUS * self.settings.leg;
        let flat = arc(lean, radius, OFFSET, sole.height)
            .max(sole.heel)
            .min(sole.tip);
        if contact != Contact::Ball {
            self.lifted = None;
            return if contact == Contact::Heel {
                sole.heel
            } else {
                flat
            };
        }
        // It goes on from where it was, so that the motor does not jump.
        let up = self.footing.ground() - tilt;
        let (from, before) = *self.lifted.get_or_insert((flat, up));
        from + (sole.tip - from) * ((up - before) / (HEEL_UP - before).max(UPS)).clamp(0.0, 1.0)
    }

    /// What the ankle has to hold if this foot carries the whole person, in N·m.
    fn moment(&mut self, contact: Contact, lean: f32, tilt: f32) -> f32 {
        let (kg, height) = (self.settings.kg, self.settings.sole.height);
        let place = self.place(contact, lean, tilt);
        if contact == Contact::Air {
            return 0.0;
        }
        let (sin, cos) = ComplexField::sin_cos(tilt);
        kg * GRAVITY as f32 * (place * cos + height * sin)
    }

    fn evidence(
        &self,
        bend: Option<f32>,
        ankle: Option<Ankle>,
        other: Option<Contact>,
        steep: bool,
    ) -> Evidence {
        let bend_or_zero = bend.unwrap_or(0.0);
        Evidence {
            sensible: bend.is_some() && ankle.is_some() && other.is_some(),
            force: 0.0,
            foot_rate: 0.0,
            motor: bend_or_zero,
            // The IMUs are off by many degrees while somebody walks, and only their gyroscopes are precise. So only the movement counts.
            ankle: bend_or_zero,
            ankle_rate: ankle.map_or(0.0, |ankle| ankle.rate),
            torque: self.torque,
            both: None,
            steep,
        }
    }
}
