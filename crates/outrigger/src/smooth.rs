//! A controller without states or phases: one smooth formula, from IMUs on foot and shank, the encoder of the motor, and a distance sensor.
//!
//! It does the same as [`rolling`](crate::rolling), but never decides that a foot is in the air, on its heel, flat or on its ball. In each
//! moment, the torque of the motor is
//!
//! ```text
//! share × trust × weight × load × push point
//! ```
//!
//! - **Contact** goes from 0 to 1. It is 1 while the ball of the foot is within some mm of the floor, and falls to 0 as the distance grows.
//! - **Load** says how much of the weight this foot carries, from 0 to 1. Both devices tell each other what their foot holds, and share the
//!   weight in that proportion. A foot holds less as its heel comes up, because it is about to leave.
//! - The **push point** is where the floor pushes, in m in front of the ankle. It rolls forward as the shank leans, like the
//!   [`arc`](crate::footing::arc) of a wheel, and as the heel comes up. It levels off at the heel and at the ball.
//! - **Trust** goes from 0 to 1. It falls as the sensors begin to contradict each other, and comes back after some seconds without that.
//!   With [`checking`](Smooth::checking), it also notices if the encoder or an IMU has slipped by 6°.
//!
//! With [`standing_on`](Smooth::standing_on), an error-state Kalman filter takes the tilt of the foot from the floor that its ball stands on, see [`tilt`](crate::tilt).
//! The simpler filter of [`ankle`](crate::ankle) goes on beside it. If they are 20° apart, there is no trust.
//!
//! With an insole, [`feel_calf`](Smooth::feel_calf) replaces load and push point by what the calf really does, as far as the insole is sure. That is for tests.
//!
//! With [`lifting`](Smooth::lifting), it also holds up the toes, as far as the foot is in the air, with the same trust. That torque is negative.
//! With [`clearing`](Smooth::clearing), it lifts them higher for the next steps if they came too close to the floor. With
//! [`looking`](Smooth::looking) and a small lidar, it lifts them higher before a step up.
//!
//! All of these change smoothly, so the motor has nothing to jump to. What it remembers are averages of the last moments, and the errors of
//! the gyroscopes.
//!
//! # The gap below the foot
//!
//! It is **required**. [`seeing`](crate::seeing) takes it from a small lidar on the shank, and is what a device should use. A distance sensor on the foot
//! works, too, and is what everything here was first tested with. It sits beside the ball of the foot, and looks straight down along the foot. While the ball is on the floor, it always
//! reads the same, even if the heel is up. The place of the ball is not learned: it is where you put the sensor.
//!
//! If it moves on the shoe, or the sole wears down, it finds the floor again within some steps: a foot that lies still while the shank tips
//! forward over it is on the floor, and the IMUs know that without it. If it has moved by 3 cm, it hangs loose, and the device lets go.
//!
//! If it reads nothing for 60 ms, the foot counts as in the air. After half a second, the device lets go and tells the other one.
//!
//! # When it does not push
//!
//! - A reading is missing. That is the one thing that lets go at once.
//! - Encoder and gyroscopes disagree about how the ankle moves, or the ground seems steeper than 20°.
//! - The distance sensor says that the foot is on the floor while the leg swings forward, again and again. Then it is stuck or dirty.
//! - The other device is silent for half a second.
//! - Nothing has moved for a second or so. It cannot tell somebody who sits from somebody who stands.
//!
//! # What does not work
//!
//! - If the distance sensor suddenly moves by more than 3 cm away from the floor, it takes some steps to notice. Until then, the foot always
//!   seems to be in the air. Let the person stand again to learn 0 anew.
//! - **It only believes that the feet carry the person.** If hands on a railing or a chair do, it pushes too hard for the ankle.
//! - It does not notice a foot that is only on its heel. The ankle has little to do then, but the other device also learns it late.
//! - It takes the force to be the weight. If somebody lands hard or pushes off, the real force is larger.
//! - Something between ball and floor, such as tall grass, looks like the floor. A soft floor looks as if the foot sank into it.
//! - It needs one device on each leg.

use trimline::{
    imu::{GRAVITY, Imu},
    nalgebra::{ComplexField, RealField},
    skeg::{Controller, Elapsed},
};

use crate::{
    ahead::{Ahead, Look},
    ankle::{Ankle, Hinge, JointAngle, wrap},
    calf::Felt,
    clearance::Clearance,
    joint::{Places, SharedJoint},
    limits::{Guard, Limits},
    need::{Need, Needed},
    swing::Lift,
    tilt::{FootTilt, Tilted},
    warmth::Warmth,
};

/// What belongs to the person and to what they want.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// The weight of the person with everything they carry, in kg.
    pub kg: f32,
    /// How long the leg is from the hip to the floor, in m. It is about 0.53 times the height of the person.
    pub leg: f32,
    /// How far the heel is in front of the ankle, in m. It is behind, so this is negative.
    pub heel: f32,
    /// How far the ball is in front of the ankle, with the distance sensor beside it, in m.
    pub ball: f32,
    /// How far the ankle is above the sole, in m.
    pub height: f32,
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
    /// What the distance sensor reads, in m. `None` if it sees nothing. If it is slower than this controller, give the last reading again.
    pub distance: Option<f32>,
    /// How much the other foot [holds](Answer::hold), from the last answer of its own device. `None` if that is silent or does not know.
    pub other: Option<f32>,
}

/// What comes out, and why.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Answer {
    /// What the motor has to do, in N·m. Positive pushes the toes down, and negative lifts them.
    pub torque: f32,
    /// What the ankle has to hold, calf and motor together, in N·m, if the feet carry the person. `None` without good readings.
    pub needs: Option<f32>,
    /// How much this foot is on the floor to stay, from 0 to 1. The other device needs that. `None` without good readings.
    pub hold: Option<f32>,
    /// How far it trusts its sensors, from 0 to 1.
    pub trust: f32,
}

/// The controller for one ankle. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Smooth {
    settings: Settings,
    lift: Lift,
    /// A small torque from [`feel`](crate::feel), in N·m.
    test: f32,
    ankle: JointAngle,
    guard: Guard,
    /// The last readings of the encoder in rad and of the distance sensor in m, and those while standing.
    last: (Option<f32>, Option<f32>),
    zero: Option<(f32, f32)>,
    /// How far the distance sensor has moved since, in m.
    shift: f32,
    state: State,
    ahead: Ahead,
    clearance: Clearance,
    /// How much higher than neutral it holds the toes, in rad. It outlives a gap in time, because the stairs do.
    raised: f32,
    need: Option<Need>,
    needed: Needed,
    /// The angle of the ankle without the encoder, to check that.
    check: Option<SharedJoint>,
    /// The tilt of the foot by the floor under it, and from the ball to its IMU, in m. Without that, it waits for calm moments.
    foot: Option<(FootTilt, [f32; 2])>,
    tilted: Option<Tilted>,
    /// For how long the angles of the ankle, the check and the foot have had no good reading, in s. They turned in that time.
    missed: [f32; 3],
    /// Keeps the motor cool, and which shares of push and lift it can afford now.
    warmth: Option<Warmth>,
    shares: [f32; 2],
    /// The share of the push for somebody who needs all of the lift. `None` if it is the same for all.
    weak: Option<f32>,
    /// How much the other leg needs the lift, from 0 to 1.
    other_needs: f32,
    /// What an insole says, if there is one.
    felt: Option<Felt>,
}

/// What changes from moment to moment. None of it is a decision.
#[derive(Clone, Copy, Debug, PartialEq)]
struct State {
    /// For how long the distance sensor has seen nothing, in s.
    blind: f32,
    /// The tilt of the ground, in rad.
    ground: f32,
    /// Which share of the weight this foot carries, from 0 to 1.
    load: f32,
    /// How far the ball is in the air, from 0 to 1.
    air: f32,
    /// What pushes the foot forward and up lately, without gravity, in m/s².
    pushed: [f32; 2],
    /// How far the shank leans on average, and how much it has moved lately, in rad.
    leaned: f32,
    moved: f32,
    /// The last angle by the encoder, how far encoder and gyroscopes have moved apart lately, and how far encoder and IMUs are apart on
    /// average, in rad.
    motor: Option<f32>,
    /// How far the two ways to know the tilt of the foot are apart, in rad.
    astray: f32,
    drift: f32,
    apart: f32,
    /// How much of the time the foot seemed to be on the floor while the leg swung forward, lately.
    stuck: f32,
    /// How much of the time the foot seemed to be in the air while it stood by the IMUs, lately.
    lost: f32,
    /// The worst contradiction lately: 1 is as much as it may be. See [`Smooth::doubt`].
    doubt: f32,
    /// What the insole said last about the calf, in N·m, and how much that counts.
    calf: (f32, f32),
    torque: f32,
}

/// More would leave the calf less than the motor does.
const LARGEST_SHARE: f32 = 0.5;
/// The radius of the wheel under the shank, for each m of the leg. For walking people it is 0.3 (Hansen, Childress and Knox, 2004).
const RADIUS: f32 = 0.3;
/// Where the floor pushes while the shank is upright and the foot flat, in m in front of the ankle. It differs by some cm between people.
const OFFSET: f32 = 0.04;
/// How far the push moves on as the heel comes up, in m for each rad. So it is at the ball when the heel is up by about 14°.
const LIFTS: f32 = 0.4;
/// The ball is on the floor up to the first distance, in m, and in the air from the second one on. The first is 3 times the noise.
const NEAR: (f32, f32) = (0.006, 0.018);
/// If the distance sensor sees nothing for the first time, in s, the foot begins to count as in the air, and after the second, it does.
const BLIND: (f32, f32) = (0.03, 0.06);
/// After this time without any reading, in s, it lets go.
const LOST: f32 = 0.5;
/// The leg swings if the shank turns back over the foot faster than this, in rad/s. On the floor, it leans forward, or turns slowly.
const SWINGS: (f32, f32) = (2.0, 4.0);
/// A foot that turns slower than this, in rad/s, shows the tilt of the ground, within so long, in s.
const LIES: (f32, f32) = (0.12, 0.38);
const GROUND: f32 = 0.05;
/// But if the heel seems to be up by this angle, in rad, that counts only half as much. A smaller one makes it slow on a new slope.
const TIPTOE: f32 = 0.15;
/// A foot that lies still is on the floor if the shank tips forward faster than the first, in rad/s, and surely from the second one on.
const TIPS: (f32, f32) = (0.3, 0.8);
/// After so much time like this, in s, most of the way to the new floor is learned. That takes about 5 steps.
const MOUNTS: f32 = 0.5;
/// If the floor seems further off than the first, in m, it begins to count less, and from the second on, not at all. Then somebody rather
/// holds the foot in the air while the body tips forward.
const STRAYS: (f32, f32) = (0.02, 0.035);
/// If the sensor has moved this far, in m, it hangs loose.
const FAR: f32 = 0.03;
/// If the heel is up by this angle, in rad, the foot holds half as much.
const LEAVES: f32 = 0.2;
/// How long the weight takes to go over, in s.
const SHIFTS: f32 = 0.03;
/// Over how long it takes the average of what pushes the foot, in s, so that the jolt of a landing does not shake the motor.
const JOLTS: f32 = 0.01;
/// A foot that holds less than this does not count, so that nothing is divided by 0.
const LEAST: f32 = 0.02;
/// If the shank has moved less than the first, in rad, it does not help. From the second on, it helps in full. It remembers that for so
/// long, in s.
const MOVES: (f32, f32) = (0.035, 0.105);
const REMEMBERS: f32 = 0.7;
/// How far encoder and gyroscopes may move apart, in rad, and more for each N·m of the motor, because the cuff gives. So much of the past
/// counts, in s. In healthy walks of simulated people, it was up to 0.15.
const BEND: (f32, f32) = (0.22, 0.006);
const LATELY: f32 = 2.0;
/// How far encoder and IMUs may be apart on average while the foot stands, in rad. In healthy walks, it was up to 0.19, because the shank does
/// not stand still over the foot. So much time on the floor counts, in s, which takes some steps.
const APART: f32 = 0.34;
const COMPARES: f32 = 1.0;
/// How far the encoder may be off from what both IMUs feel at the joint, in rad. That is 6°, and it begins to trust less from 4° on. In simulated walks with
/// the errors of real sensors, it was up to 2.9°.
const SLIPPED: f32 = 0.105;
/// How far the two ways to know the [tilt of the foot](Smooth::standing_on) may be apart, in rad. That is 20°, and it begins to trust less from 13° on. The one
/// that waits for calm moments was up to 13° off in simulated walks with nothing broken, because hard steps push it.
const ASTRAY: f32 = 0.35;
/// A foot that swings turns a lot in a longer time than this, in s. If readings of its IMU are missing for so long, the filter of the tilt starts anew.
const BRIDGES: f32 = 0.01;
/// How steep the ground may seem, in rad.
const STEEP: f32 = 0.35;
/// For which share of the time the foot may seem to be on the floor while the leg swings, on average.
const STUCK: f32 = 0.08;
/// For which share of the time the foot may stand by the IMUs while the distance sensor sees it in the air, on average over so long, in s.
/// Somebody who tips forward with one foot held in the air looks like that for about half a second, and that has to be fine.
const LOST_FLOOR: f32 = 0.1;
const WATCHES: f32 = 8.0;
/// So long the other device may be silent, in s.
const SILENT: f32 = 0.5;
/// With this much doubt, it begins to trust less, and with the second, it does not trust at all.
const DOUBTS: (f32, f32) = (0.65, 1.0);
/// More doubt than this does not count, and a reading that is missing counts as much. From there, it takes 3 to 5 s until the trust is
/// back.
const MOST_DOUBT: f32 = 2.0;
/// How long it remembers a doubt, in s.
const FORGIVES: f32 = 4.0;
/// How long the geometry takes to take over from an insole that is not sure anymore, in s, and the other way round.
const TAKES_OVER: f32 = 0.03;
/// After a longer gap than this, in s, it starts anew.
const LONGEST_GAP: f32 = 0.1;

impl State {
    const START: Self = Self {
        blind: 0.0,
        ground: 0.0,
        load: 0.5,
        air: 0.0,
        pushed: [0.0; 2],
        leaned: 0.0,
        moved: 0.0,
        motor: None,
        astray: 0.0,
        drift: 0.0,
        apart: 0.0,
        stuck: 0.0,
        lost: 0.0,
        doubt: DOUBTS.1,
        calf: (0.0, 0.0),
        torque: 0.0,
    };
}

/// 1 up to the first number, 0 from the second one on, and smooth in between.
pub(crate) fn fades(x: f32, (from, to): (f32, f32)) -> f32 {
    let left = ((to - x) / (to - from)).clamp(0.0, 1.0);
    left * left * (3.0 - 2.0 * left)
}

/// The share of a new value in an average over the last `memory` s.
fn new(seconds: f32, memory: f32) -> f32 {
    seconds / (seconds + memory)
}

/// How surely the foot stands, from 0 to 1, by the IMUs alone: it lies still while the shank tips forward over it.
fn stands(ankle: &Ankle) -> f32 {
    let [foot, shank] = ankle.turning;
    fades(foot.abs(), LIES) * (1.0 - fades(-shank, TIPS))
}

/// Where the floor pushes, in m in front of the ankle, if the shank leans forward by `lean` and the heel is up by `up`, in rad. If the toes
/// are up, `up` is negative.
#[must_use]
pub fn push_point(settings: &Settings, lean: f32, up: f32) -> f32 {
    let Settings {
        leg,
        heel,
        ball,
        height,
        ..
    } = *settings;
    let (middle, half) = (heel.midpoint(ball), (ball - heel) / 2.0);
    let wheel = OFFSET + (RADIUS * leg - height) * ComplexField::sin(lean) + LIFTS * up;
    middle + half * ComplexField::tanh((wheel - middle) / half)
}

impl Smooth {
    /// With settings that make no sense, such as NaN or negative ones, it never pushes.
    #[must_use]
    pub fn new(hinge: Hinge, settings: Settings, limits: Limits) -> Self {
        let Settings {
            kg,
            leg,
            heel,
            ball,
            height,
            share,
            snug,
        } = settings;
        let sane = [kg, leg, height, share, snug, ball - heel]
            .iter()
            .all(|number| number.is_finite() && *number >= 0.0)
            && ball > heel;
        Self {
            settings: Settings {
                share: share.min(LARGEST_SHARE),
                ..settings
            },
            lift: Lift::NONE,
            test: 0.0,
            ankle: JointAngle::new(hinge),
            guard: Guard::new(if sane {
                limits
            } else {
                Limits {
                    strongest: 0.0,
                    ..limits
                }
            }),
            last: (None, None),
            zero: None,
            shift: 0.0,
            state: State::START,
            clearance: Clearance::NONE,
            ahead: Ahead::new(Look::NONE),
            raised: 0.0,
            need: None,
            needed: Needed {
                angle: 0.0,
                share: 0.0,
            },
            check: None,
            foot: None,
            tilted: None,
            missed: [0.0; 3],
            warmth: None,
            shares: [1.0; 2],
            weak: None,
            other_needs: 0.0,
            felt: None,
        }
    }

    /// The same, but it pushes less before the motor gets too [warm](crate::warmth). Without this, only the average torque of the [limits](crate::limits) protects it,
    /// and that knows nothing of a hot day.
    #[must_use]
    pub const fn cooled(mut self, warmth: Warmth) -> Self {
        self.warmth = Some(warmth);
        self
    }

    /// The same, but it pushes less the more somebody needs the lift, and only takes this share of the push if they need all of it. In the simulations, people with
    /// drop foot fell more often the stronger the push was. It never makes the push larger. Something that is not a number means no push for them.
    #[must_use]
    pub const fn sparing(mut self, share: f32) -> Self {
        self.weak = Some(if share > 0.0 { share } else { 0.0 });
        self
    }

    /// Takes a reading of the thermistor in the motor, in °C, whenever there is one. Once per second is enough.
    pub fn feel_warmth(&mut self, celsius: f32) {
        if let Some(warmth) = &mut self.warmth {
            warmth.feel(celsius);
        }
    }

    /// How warm the motor is. `None` if it is not [`cooled`](Self::cooled).
    #[must_use]
    pub const fn warmth(&self) -> Option<&Warmth> {
        self.warmth.as_ref()
    }

    /// Which shares of push and lift the motor can afford now, from 0 to 1. Tell the person if the first one falls: the motor is warm.
    #[must_use]
    pub const fn shares(&self) -> [f32; 2] {
        self.shares
    }

    /// The same, but it checks the encoder with what both IMUs feel at the [joint](crate::joint), if they sit at these places.
    ///
    /// Then it notices within a moment if the encoder is off by 6° or more, and within some s if an IMU has slipped that far. Without this, it compares the
    /// encoder with each IMU on its own, and that only shows 19° or more. **Both IMUs have to sit on the device,** on the same stiff parts as the
    /// encoder, and not on the leg.
    #[must_use]
    pub const fn checking(mut self, places: Places) -> Self {
        self.check = Some(SharedJoint::new(self.ankle.hinge(), places));
        self
    }

    /// The same, but it takes the [tilt of the foot](crate::tilt) from the floor that the ball stands on. `imu` is where the IMU on the foot is, forward and up
    /// from the ankle, in m.
    ///
    /// The distance then has to be right to some mm while the foot is on the floor. Without this, it waits for moments in which the foot is calm, and is
    /// several times less exact.
    #[must_use]
    pub fn standing_on(mut self, imu: [f32; 2]) -> Self {
        let arm = [imu[0] - self.settings.ball, imu[1] + self.settings.height];
        self.foot = arm
            .iter()
            .all(ComplexField::is_finite)
            .then(|| (FootTilt::new(&self.ankle.hinge(), arm), arm));
        self
    }

    /// The angle of the ankle without the encoder, in rad. `None` without [`checking`](Self::checking), and before the first reading.
    #[must_use]
    pub fn checked(&self) -> Option<f32> {
        self.check?.angle()
    }

    /// The same, but it only lifts the toes as far as they hang without that. See [`need`](crate::need). Without this, it always lifts them.
    #[must_use]
    pub fn as_needed(mut self, need: Need) -> Self {
        self.need = Some(need);
        self.needed = need.start();
        self
    }

    /// Takes how much the other leg [needs](Self::needed) the lift, from its device. Tell it in every moment.
    ///
    /// Whoever has one weak leg depends on both devices. So with a warm motor, the push on the healthy leg may not fall faster than on the weak one, see
    /// [`Warmth::shares`].
    pub const fn hear_need(&mut self, share: f32) {
        self.other_needs = if share > 0.0 { share.min(1.0) } else { 0.0 };
    }

    /// Takes what an [insole](crate::calf) says about the calf. Tell it in every moment, and `None` if there is nothing new.
    ///
    /// As far as the insole is sure, the torque that the ankle has to hold is then what the calf does and what the motor did a moment ago, and not what the
    /// geometry says. So it also fits if the weight or the size of the person is set wrong, and if the floor pushes harder than the weight. If the insole gets
    /// unsure, the geometry takes over within a tenth of a second.
    ///
    /// **This is for tests, and not for a device yet.** In MyoAssist, a push that follows the calf made healthy people fall in 20 of 32 walks, and the geometry in 1 of 16.
    /// It is not the strength: a stronger push from the geometry made 2 of 16 fall. Without calling this, an insole only measures.
    ///
    /// **The more a leg [needs](Self::needed) the lift, the less this counts.** In simulation, people with drop foot fell more often if the weak leg got a share of what the insole
    /// says, because that pushes longer.
    pub fn feel_calf(&mut self, felt: Option<Felt>) {
        self.felt = felt.filter(|felt| felt.calf.is_finite() && (0.0..=1.0).contains(&felt.sure));
    }

    /// How much of the lift the person needs, from 0 to 1. Always 1 without [`as_needed`](Self::as_needed).
    #[must_use]
    pub const fn needed(&self) -> f32 {
        if self.need.is_some() {
            self.needed.share
        } else {
            1.0
        }
    }

    /// The same, but it lifts the toes higher for the next steps if they came too close to the floor. See [`clearance`](crate::clearance). It
    /// needs a [`lifting`](Self::lifting).
    #[must_use]
    pub const fn clearing(mut self, clearance: Clearance) -> Self {
        self.clearance = clearance;
        self
    }

    /// The same, but it lifts the toes higher before a step up that a small lidar sees, see [`ahead`](crate::ahead). It needs a
    /// [`lifting`](Self::lifting). Without pictures, nothing changes.
    #[must_use]
    pub const fn looking(mut self, look: Look) -> Self {
        self.ahead = Ahead::new(look);
        self
    }

    /// Takes one picture of the lidar: points forward and up from the ankle along the shank, in m. `old` is how many steps of this controller ago
    /// the light came back.
    pub fn see(&mut self, points: &[[f32; 2]], old: usize) {
        self.ahead.see(points, old);
    }

    /// Hears what step the lidar on the other leg [sees](Self::rise), in m. Tell it in every moment, like how firmly the foot holds.
    pub fn hear(&mut self, rise: f32) {
        self.ahead.hear(rise);
    }

    /// The highest step up that the lidar has seen lately, in m. The other device needs that, too, see [`hear`](Self::hear).
    #[must_use]
    pub const fn rise(&self) -> f32 {
        self.ahead.rise()
    }

    /// Takes this for the last reading of the distance, in m.
    pub(crate) const fn stands_at(&mut self, distance: f32) {
        self.last.1 = Some(distance);
    }

    /// How far the lidar leans back when the shank is upright, in rad.
    #[must_use]
    pub const fn lean(&self) -> f32 {
        self.ahead.lean()
    }

    /// How steep the ground seems, in rad. Toes up is positive.
    #[must_use]
    pub const fn ground(&self) -> f32 {
        self.state.ground
    }

    /// How fast foot and shank turn, in rad/s. `None` before the first reading.
    #[must_use]
    pub fn turning(&self) -> Option<[f32; 2]> {
        self.ankle.turning()
    }

    /// How much higher than neutral the toes should go because of a step ahead, in rad, with full trust.
    #[must_use]
    pub fn raise(&self) -> f32 {
        self.ahead.raise()
    }

    /// How much higher than neutral it holds the toes now, in rad, because they came too low.
    #[must_use]
    pub const fn raised(&self) -> f32 {
        self.raised
    }

    /// The same, but it also holds the toes up while the ball of the foot is in the air. See [`swing`](crate::swing).
    #[must_use]
    pub const fn lifting(mut self, lift: Lift) -> Self {
        self.lift = lift;
        self
    }

    /// Changes how it holds up the toes while somebody walks. Do that while the foot is on the floor. In the air, the torque would jump, as fast
    /// as the [limits](Limits) let it. Nothing else is forgotten.
    pub const fn set_lift(&mut self, lift: Lift) {
        self.lift = lift;
    }

    /// Adds a small torque in the next steps, in N·m, toes down positive, as far as the foot is in the air and the sensors are trusted. It is for
    /// [`feel`](crate::feel). A number that makes no sense counts as 0.
    pub const fn set_test(&mut self, torque: f32) {
        self.test = if torque.is_finite() { torque } else { 0.0 };
    }

    /// Learns where 0 is, from a person who stands upright and still, with straight knees, on level ground. `false` if there was no good
    /// reading of every sensor yet.
    ///
    /// Before this, it does not push. After it, it begins softly within a second or so.
    pub fn stand(&mut self) -> bool {
        self.last
            .0
            .is_some_and(|encoder| self.stand_square(encoder))
    }

    /// The same, but the person may stand with bent knees. `square` is what the encoder reads when the shank is at a right angle to the foot, in
    /// rad. The builder of the device can measure that once, if the encoder keeps its 0 without power. The feet have to be flat on level ground.
    ///
    /// Prefer this. People rarely stand straight on request. With [`stand`](Self::stand), an ankle that is bent by 19° at that moment moves every
    /// angle by 19°: the lift holds the toes too high, and the push stays too far back.
    pub fn stand_square(&mut self, square: f32) -> bool {
        let (Some(encoder), Some(distance)) = self.last else {
            return false;
        };
        if !self.ankle.stand_with(encoder - square) {
            return false;
        }
        if let Some(check) = &mut self.check {
            check.stand(encoder - square);
        }
        if let Some((foot, arm)) = &mut self.foot {
            *foot = FootTilt::new(&self.ankle.hinge(), *arm);
        }
        self.tilted = None;
        self.zero = Some((square, distance));
        self.shift = 0.0;
        self.raised = 0.0;
        if let Some(need) = self.need {
            self.needed = need.start();
        }
        self.ahead.stand(square - encoder);
        self.state = State::START;
        true
    }

    /// How far foot and shank are tilted, in rad. The shank is taken from the foot and the encoder, which are better than its own IMU, but not
    /// before somebody stood. `None` before the first reading.
    #[must_use]
    pub fn tilts(&self) -> Option<[f32; 2]> {
        let [foot, shank] = self.ankle.tilts()?;
        let foot = self.tilted.map_or(foot, |tilted| tilted.angle);
        let bend = self
            .last
            .0
            .zip(self.zero)
            .map(|(encoder, (zero, _))| encoder - zero);
        Some([foot, bend.map_or(shank, |bend| foot - bend)])
    }

    /// What the IMU on the foot feels, see [`JointAngle::foot_push`].
    #[must_use]
    pub fn foot_push(&self, foot: &Imu<f32>) -> Option<[f32; 2]> {
        match &self.tilted {
            Some(tilted) => Some(tilted.push),
            None => self.ankle.foot_push(foot),
        }
    }

    /// How surely the foot does not move, the ball does not, and the person stands on it, from 0 to 1, if foot and shank turn like this, in rad/s.
    #[must_use]
    pub fn calm(turning: [f32; 2]) -> [f32; 3] {
        let [lies, stays] = [fades(turning[0].abs(), LIES), fades(turning[1], SWINGS)];
        [lies * stays, stays, lies * (1.0 - fades(-turning[1], TIPS))]
    }

    /// How far the distance sensor has moved away from the floor since the person stood, as learned, in m.
    #[must_use]
    pub const fn shift(&self) -> f32 {
        self.shift
    }

    /// Uses one reading. `None` only if the time makes no sense, such as NaN. Then nothing is remembered.
    pub fn step(&mut self, senses: &Senses, time: Elapsed<f32>) -> Option<Answer> {
        if !time.is_valid() {
            return None;
        }
        let seconds = time.since_last;
        if seconds > LONGEST_GAP {
            self.state = State::START;
            self.ahead.forget();
        }
        self.missed = self.missed.map(|missed| missed + seconds);
        let [since, since_check, _] = self.missed.map(|since_last| Elapsed { since_last, ..time });
        let checked = self
            .check
            .as_mut()
            .and_then(|check| check.step(&senses.imus, since_check));
        if checked.is_some() {
            self.missed[1] = 0.0;
        }
        let encoder = Some(senses.encoder).filter(ComplexField::is_finite);
        let distance = senses
            .distance
            .filter(|distance| distance.is_finite() && *distance > 0.0);
        self.last = (encoder.or(self.last.0), distance.or(self.last.1));
        self.state.blind = if distance.is_some() {
            0.0
        } else {
            self.state.blind + seconds
        };
        let ankle = self
            .ankle
            .step(&senses.imus, since)
            .map(|ankle| self.stands_on(ankle, &senses.imus[0], distance));
        if ankle.is_some() {
            self.missed[0] = 0.0;
        }
        let known = ankle
            .zip(encoder)
            .zip(self.zero.zip(self.last.1))
            .filter(|_| self.state.blind < LOST);
        let Some(((ankle, encoder), ((zero, floor), distance))) = known else {
            // The one thing that is not smooth. Without readings, there is nothing to go by.
            self.state.doubt = MOST_DOUBT;
            self.state.motor = None;
            self.state.torque = self.guard.step(&None, time)?;
            self.spend(seconds);
            return Some(Answer {
                torque: self.state.torque,
                needs: None,
                hold: None,
                trust: 0.0,
            });
        };
        let bend = encoder - zero;
        self.find_floor(&ankle, distance - floor, seconds);
        let felt = self.ankle.shank_felt(&senses.imus[1]);
        let near = fades(distance - floor - self.shift, NEAR) * fades(self.state.blind, BLIND);
        let trust = fades(
            self.doubt(&ankle, (felt, checked), bend, near, senses.other, seconds),
            DOUBTS,
        );

        let Settings {
            kg,
            height,
            share,
            snug,
            ..
        } = self.settings;
        let push = self
            .foot_push(&senses.imus[0])
            .filter(|push| push.iter().all(ComplexField::is_finite));
        let state = &mut self.state;
        let tilt = ankle.angle + ankle.shank_tilt;
        // The encoder knows the ankle better than two IMUs, and the foot is calm more often than the shank.
        let lean = bend - tilt;
        self.ahead.step(-lean, seconds);
        let contact = near * fades(ankle.turning[1], SWINGS);
        // Somebody may pause with the heel up. That is no new ground, so it counts less the further the heel is up.
        let doubtful = (state.ground - tilt).max(0.0) / TIPTOE;
        state.ground += (tilt - state.ground)
            * new(seconds, GROUND)
            * near
            * fades(ankle.turning[0].abs(), LIES)
            / (1.0 + doubtful * doubtful);
        // Beyond this there is no trust, and from far beyond, it would take very long to come back.
        state.ground = state.ground.clamp(-1.1 * STEEP, 1.1 * STEEP);
        let up = state.ground - tilt;

        let leaves = up.max(0.0) / LEAVES;
        let hold = contact / (1.0 + leaves * leaves);
        // If the other device is silent, half of the weight is a safe guess while the trust goes.
        let other = senses
            .other
            .filter(ComplexField::is_finite)
            .map_or(1.0, |other| other.clamp(0.0, 1.0));
        let goal = contact * hold / (hold + other + LEAST);
        state.load += (goal - state.load) * new(seconds, SHIFTS);

        let (sin, cos) = ComplexField::sin_cos(tilt);
        let lever = push_point(&self.settings, lean, up) * cos + height * sin;
        let needs = kg * GRAVITY as f32 * state.load * lever;

        state.leaned += (lean - state.leaned) * new(seconds, REMEMBERS);
        state.moved =
            (state.moved * (1.0 - new(seconds, REMEMBERS))).max((lean - state.leaned).abs());
        let help = 1.0 - fades(state.moved, MOVES);
        let push = push.unwrap_or_default();
        for (pushed, push) in state.pushed.iter_mut().zip(push) {
            *pushed += (push - *pushed) * new(seconds, JOLTS);
        }
        // While the sensor is blind, the foot may stand, and a lift would work against the push-off.
        let sees = fades(state.blind, BLIND);
        state.air += (sees - contact - state.air) * new(seconds, SHIFTS);
        let swings = trust * (1.0 - fades(ankle.turning[1], SWINGS)) * sees;
        let gap = distance - floor - self.shift;
        self.raised = self.clearance.raised(
            self.raised,
            [self.lift.neutral, bend, gap, self.settings.ball],
            swings,
            seconds,
        );
        let lift = Lift {
            neutral: self.lift.neutral + self.raised.max(trust * self.ahead.raise()),
            ..self.lift
        };
        if let Some(need) = self.need {
            self.needed = need.step(self.needed, bend, swings * state.air, seconds);
        }
        let needed = if self.need.is_some() {
            self.needed.share
        } else {
            1.0
        };
        let lift = needed * state.air * lift.torque(tilt, bend, ankle.rate, state.pushed);
        // Who needs the lift cannot do without the device. That goes for both legs.
        let depends = needed * self.lift.share.clamp(0.0, 1.0);
        // An insole feels the calf itself. What the motor lifts, it takes off the shin and not off the calf. In simulation, people with drop foot fell if the weak leg got
        // all that the insole says, because that pushes longer.
        let (calf, counts) = &mut state.calf;
        let sure = self.felt.map_or(0.0, |felt| {
            *calf += (felt.calf - *calf) * felt.sure;
            felt.sure * (1.0 - depends)
        });
        *counts += (sure - *counts) * new(seconds, TAKES_OVER);
        let needs = needs + *counts * (*calf + state.torque.max(0.0) - needs);
        let weak = self.weak.map_or(share, |weak| weak.min(share));
        let push = ((share + (weak - share) * depends) * needs).max(snug * state.load);
        if let Some(warmth) = &mut self.warmth {
            self.shares = warmth.shares(
                [push, lift].map(|torque| trust * help * torque),
                depends.max(self.other_needs),
                seconds,
            );
        }
        let [pushes, lifts] = self.shares;
        let wanted = trust * (help * (pushes * push - lifts * lift) + state.air * self.test);
        let torque = self.guard.step(&Some(wanted), time)?;
        state.torque = torque;
        self.spend(seconds);
        Some(Answer {
            torque,
            needs: Some(needs),
            hold: Some(hold),
            trust,
        })
    }

    /// Notes what the motor has to do now.
    fn spend(&mut self, seconds: f32) {
        if let Some(warmth) = &mut self.warmth {
            warmth.spend(self.state.torque, seconds);
        }
    }

    /// Takes the tilt of the foot from the floor that its ball stands on, if it [may](Self::standing_on).
    ///
    /// `ankle` waits for calm moments and needs no floor. It is where this starts, and it notices if this is far off: a wrong tilt makes a wrong map of the
    /// floor, and that can keep the tilt wrong.
    fn stands_on(&mut self, ankle: Ankle, foot: &Imu<f32>, distance: Option<f32>) -> Ankle {
        let stands = distance
            .zip(self.zero)
            .map_or(0.0, |(distance, (_, floor))| {
                fades(distance - floor - self.shift, NEAR)
            });
        let Some((filter, _)) = &mut self.foot else {
            return ankle;
        };
        let calm = ankle.angle + ankle.shank_tilt;
        let [ankle_missed, _, missed] = self.missed;
        self.state.astray = 0.0;
        // After a long gap, `ankle` has just started anew, too, and knows nothing better.
        if filter.angle().is_none() || (missed > BRIDGES && ankle_missed <= LONGEST_GAP) {
            filter.start(calm);
            self.missed[2] = 0.0;
        }
        self.tilted = filter.step(foot, stands, Elapsed::seconds(self.missed[2]));
        if let Some(tilted) = &self.tilted {
            self.missed[2] = 0.0;
            self.state.astray = wrap(tilted.angle - calm).abs();
        }
        self.tilted.map_or(ankle, |tilted| Ankle {
            angle: tilted.angle - ankle.shank_tilt,
            ..ankle
        })
    }

    /// Learns where the floor is for the distance sensor, in case it has moved on the shoe. `gap` is what it reads more than while standing, in m.
    ///
    /// If the foot lies still while the shank tips forward over it, the foot is on the floor. The IMUs know that on their own.
    fn find_floor(&mut self, ankle: &Ankle, gap: f32, seconds: f32) {
        let stands = stands(ankle);
        let error = gap - self.shift;
        let fresh = if self.state.blind > 0.0 { 0.0 } else { 1.0 };
        self.shift += error * fresh * stands * fades(error.abs(), STRAYS) * new(seconds, MOUNTS);
    }

    /// The worst contradiction lately. Each kind is compared to how large it may be, so 1 is too much, and it fades within some s.
    fn doubt(
        &mut self,
        ankle: &Ankle,
        (felt, checked): (Option<f32>, Option<f32>),
        bend: f32,
        near: f32,
        other: Option<f32>,
        seconds: f32,
    ) -> f32 {
        let state = &mut self.state;
        let turned = state
            .motor
            .map_or(0.0, |last| bend - last - ankle.rate * seconds);
        state.motor = Some(bend);
        let share = new(seconds, LATELY);
        state.drift = (state.drift + turned) * (1.0 - share);
        // In the swing, the accelerometer on the shank feels more of the leg than of gravity.
        if let Some(felt) = felt {
            // The angle of the ankle without the encoder. It may go around once.
            let (sin, cos) = ComplexField::sin_cos(bend + felt - ankle.angle - ankle.shank_tilt);
            let apart = RealField::atan2(sin, cos);
            state.apart += (apart - state.apart) * stands(ankle) * new(seconds, COMPARES);
        }
        let odd = near * (1.0 - fades(ankle.turning[1], SWINGS));
        state.stuck += (odd - state.stuck) * share;
        state.lost += (stands(ankle) * (1.0 - near) - state.lost) * new(seconds, WATCHES);
        let most = BEND.0 + BEND.1 * state.torque.abs();
        let encoder = match checked {
            Some(angle) => (wrap(bend - angle) / SLIPPED).abs(),
            None if self.check.is_some() => 0.0,
            None => (state.drift / most).abs().max((state.apart / APART).abs()),
        };
        let now = encoder
            .max((state.ground / STEEP).abs())
            .max(state.astray / ASTRAY)
            .max(state.stuck / STUCK)
            .max(state.lost / LOST_FLOOR)
            .max(self.shift.abs() / FAR);
        // Nobody can tell whether the encoder is right without both accelerometers.
        let unchecked = self.check.is_some() && checked.is_none();
        let silent = if other.is_some_and(f32::is_finite) && !unchecked {
            0.0
        } else {
            seconds / SILENT
        };
        let kept = state.doubt * (1.0 - new(seconds, FORGIVES)) + silent;
        state.doubt = kept.max(now).min(MOST_DOUBT);
        state.doubt
    }
}
