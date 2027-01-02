//! What an exoskeleton feels and does.
//!
//! The controllers here are those of [`outrigger`], one device for each leg, as `python/bench/exos.py` puts them on.
//!
//! | Controller | What it needs | How it decides |
//! | --- | --- | --- |
//! | [`Off`] | Nothing | Never pushes |
//! | [`Reactive`] | Insole, IMUs, encoder | A share of what the ankle has to hold now |
//! | [`Rolling`] | IMUs, encoder | The same, worked out from which part of the foot stands on the floor |
//! | [`Smooth`] | IMUs, encoder, distance sensor | The same in one formula, without states |
//! | **[`Seeing`]** | IMUs, encoder, lidar | **The controller of the ankle device.** The same, and it holds up toes that hang |
//! | [`Proportional`] | Insole | By how hard the toes push. That is PJMC of `OpenExo` |
//! | [`Assisted::timed`] | IMUs | By how much of the step is over |
//! | [`Assisted::shaping`] | IMUs | By where the leg is |
//! | [`Assisted::amplified`] | Insole, IMUs | By that, and by how the floor pushes |
//!
//! All of them have to know how the sensors sit. A walk without help shows that, see [`Fit`].
//!
//! If a reading makes no sense, such as NaN, the motor lets go, as fast as its [limits](LIMITS) allow. If the time makes no sense, the torque
//! is 0 at once.

use std::borrow::Borrow;

use outrigger::{
    ankle::{FindHinge, Hinge},
    assist::{Assist, Law, Profile},
    calf::{Calf, Felt},
    footing::{Contact, Sole},
    insole::{Amplified, FLOOR_TERMS, FitInsole, Insole},
    limits::Limits,
    moment::Correction,
    reactive, rolling, seeing,
    shaping::{Shaping, TERMS},
    smooth,
};
use trimline::{
    imu::Imu,
    nalgebra::Vector3,
    skeg::{Controller, Elapsed},
};

use outrigger_ankle::{CELLS, ROWS};

use crate::{
    PerSide, Side,
    sensors::{ANKLE, LIFT, OnBar, PLACES, SOLE, Sensors, ankle_height, upright},
    walker::TURN,
    world::{Blueprint, Error, World},
};

/// What the sensors of one leg read, and what its controller may know.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Readings {
    /// Of the IMU on the foot: three rates in rad/s, then three pushes in m/s², along the axes of the sensor.
    pub foot: [f64; 6],
    /// The same of the IMU on the shank.
    pub shank: [f64; 6],
    /// Of the force sensors in the insole, from heel to toes, in N.
    pub insole: [f64; 8],
    /// The angle that the encoder of the motor reads, in rad. Toes up is positive.
    pub encoder: f64,
    /// Of a distance sensor beside the ball of the foot, in m, if it saw something.
    pub distance: Option<f64>,
    /// s since the last readings.
    pub seconds: f64,
}

/// A controller for the exoskeletons on both legs.
pub trait Exo {
    /// What the motor of this leg should do now, in N·m. Positive pushes the toes down. It is called for the right leg first, at every step
    /// of the physics.
    fn torque(&mut self, side: Side, readings: &Readings) -> f64;

    /// A picture of the lidar on this leg has arrived: points forward and up from the axis along the bar, in m. `old` is how many steps of the physics ago
    /// the light came back. It comes right after the torque of that step.
    fn see(&mut self, _side: Side, _points: &[[f32; 2]], _old: usize) {}

    /// What the sensor between actuator and bar and the IMU on the cuff of this leg read. It comes right before the torque of the same step.
    fn touch(&mut self, _side: Side, _on_bar: &OnBar) {}

    /// What the cells of the insole between foot and plate read on this leg, in N, row by row from the heel on. It comes right before the torque of the same step.
    fn press(&mut self, _side: Side, _cells: &[f64; CELLS]) {}

    /// What the thermistor in the motor of this leg reads, in °C. It comes once per second, right after the torque. Without a [motor](outrigger::motor), it
    /// never comes.
    fn warm(&mut self, _side: Side, _celsius: f64) {}

    /// Whether it needs the readings at all. If not, they are 0, and the simulation is much faster.
    fn feels(&self) -> bool {
        true
    }
}

/// Motors that do nothing.
#[derive(Clone, Copy, Debug, Default)]
pub struct Off;

impl Exo for Off {
    fn torque(&mut self, _: Side, _: &Readings) -> f64 {
        0.0
    }

    fn feels(&self) -> bool {
        false
    }
}

/// What the `CubeMars` AK80-8 can do: 25 N·m at most, and 10 N·m forever. The 20 s to warm up are a guess, and so is the rate of 1500 N·m/s.
/// How fast it may be on a person is not known yet.
pub const LIMITS: Limits = Limits {
    strongest: 25.0,
    average: 10.0,
    seconds: 20.0,
    rate: 1500.0,
};
/// The same with 500 N·m/s, for the controllers in [`Assisted`].
pub const SLOWER: Limits = Limits {
    rate: 500.0,
    ..LIMITS
};
/// How heavy the simulated person is without the devices, in kg.
pub const KG: f64 = 78.0;
/// How long a leg is from the hip to the floor, in m. The person is about 1.75 m tall, and a leg is about 0.53 of that.
const LEG: f64 = 0.53 * 1.75;
/// [`Reactive`] and [`Rolling`] push at least this much while the foot carries, in N·m. That is twice the friction of the motor.
const SNUG: f32 = 1.5;

/// So many numbers of a file in `python`. If one is missing, it is NaN, and then nothing pushes.
fn numbers<const N: usize>(file: &str, skipped: usize) -> [f32; N] {
    let mut all = file.split_whitespace().skip(skipped);
    std::array::from_fn(|_| {
        all.next()
            .and_then(|number| number.parse::<f64>().ok())
            .map_or(f32::NAN, |number| number as f32)
    })
}

/// What was learned on the made-up people of `python/course`, and not on this one.
fn correction() -> Correction {
    Correction(numbers(
        include_str!("../../python/course/correction.txt"),
        0,
    ))
}

fn shaped(file: &str, share: f64) -> Shaping {
    Shaping {
        stance: numbers(file, 0),
        swing: numbers(file, TERMS),
        scale: (share * KG) as f32,
    }
}

fn imus(readings: &Readings) -> [Imu<f32>; 2] {
    [readings.foot, readings.shank].map(|six| {
        let [a, b, c, x, y, z] = six.map(|number| number as f32);
        Imu {
            gyro: Vector3::new(a, b, c),
            accel: Vector3::new(x, y, z),
        }
    })
}

fn cells(readings: &Readings) -> [f32; 8] {
    readings.insole.map(|cell| cell as f32)
}

/// Where the force sensors are, for `outrigger`.
fn places() -> [f32; 8] {
    PLACES.map(|place| place as f32)
}

fn time(seconds: f64) -> Elapsed<f32> {
    Elapsed::seconds(seconds as f32)
}

/// How the sensors sit on a person, and how much they read.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    /// How the IMUs sit.
    pub hinge: PerSide<Hinge>,
    /// What to multiply the insole with to get N for each kg of the person.
    pub scale: PerSide<f32>,
    /// How hard the last three force sensors are pushed at most in an average step, in N.
    pub toes: PerSide<f64>,
}

/// The first steps are not like the others. So long they do not count for the toes, in s.
const FIRST_STEPS: f64 = 2.0;
/// Into so many parts the walk is split, to find the hardest push of the toes in each one.
const PARTS: usize = 8;

impl Fit {
    /// Finds it out from what the sensors read during a walk on level ground, without help from the motors.
    ///
    /// 20 s are good. It is an error if there are less than 5 s, or if this was no walking. Each part of an eighth has to have a step of both
    /// legs in it, or [`toes`](Self::toes) is too small.
    pub fn from_readings<T: Borrow<PerSide<Readings>>>(
        walk: impl IntoIterator<Item = T>,
    ) -> Result<Self, Error> {
        let mut hinges = PerSide::<FindHinge>::default();
        let mut scales = PerSide::<FitInsole>::default();
        let mut toes = PerSide::<Vec<f64>>::default();
        let mut passed = 0.0;
        for both in walk {
            let both = both.borrow();
            for side in Side::BOTH {
                let readings = &both[side];
                hinges[side].add(&imus(readings));
                scales[side].add(&cells(readings), readings.seconds as f32);
                // Half a step makes up for rounding.
                if passed > FIRST_STEPS - readings.seconds / 2.0 {
                    toes[side].push(readings.insole[5..].iter().sum());
                }
            }
            if both.right.seconds.is_finite() {
                passed += both.right.seconds;
            }
        }
        let walked =
            |what: &str| Error::Input(format!("this walk was not good enough to find out {what}"));
        Ok(Self {
            hinge: PerSide::try_new(|side| {
                hinges[side]
                    .hinge()
                    .ok_or_else(|| walked("how the IMUs sit"))
            })?,
            scale: PerSide::try_new(|side| {
                scales[side]
                    .scale()
                    .ok_or_else(|| walked("how much the insoles read"))
            })?,
            toes: PerSide::try_new(|side| {
                hardest(&toes[side])
                    .filter(|push| push.is_finite() && *push > 0.0)
                    .ok_or_else(|| walked("how hard the toes push"))
            })?,
        })
    }
}

/// The average of the largest numbers of each part.
fn hardest(all: &[f64]) -> Option<f64> {
    if all.len() < PARTS {
        return None;
    }
    // The first parts get one more if it does not come out even.
    let (few, more) = (all.len() / PARTS, all.len() % PARTS);
    let mut rest = all;
    let mut sum = 0.0;
    for part in 0..PARTS {
        let (now, later) = rest.split_at(few + usize::from(part < more));
        // `max` takes the number if the other one is NaN.
        sum += now.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        rest = later;
    }
    Some(sum / PARTS as f64)
}

/// What a controller has to know about the person who wears it.
#[derive(Clone, Debug, PartialEq)]
pub struct Wearer {
    /// How heavy the person is with both devices, in kg.
    pub kg: f64,
    /// How far the ankle is above the sole, in m.
    pub ankle: f64,
    /// How long a leg is from the hip to the floor, in m.
    pub leg: f64,
    /// Where the IMU on the foot is, in m from the origin of the heel bone, along its axes.
    pub imu: PerSide<[f64; 3]>,
    /// What the sensors read while the person stands upright and still. This is where the angles are 0.
    pub standing: PerSide<Readings>,
    /// The foot with its shoe and the device: how heavy it is in kg, how far its middle is in front of the ankle and above it in m, and how hard it is
    /// to turn around the ankle in kg·m².
    pub foot: [f64; 4],
    /// What the lidar sees of a level floor then. Empty without a lidar.
    pub view: Vec<[f32; 2]>,
}

/// How heavy the right foot is with its shoe and the device, in kg, how far its middle is in front of the ankle and above it, in m, and how hard it is to turn
/// around the ankle, in kg·m².
fn foot(blueprint: &Blueprint) -> Result<[f64; 4], Error> {
    let world = upright(blueprint);
    let ankle = world.joint("ankle_angle_r")?;
    let (at, axis) = (world.anchor(ankle), world.axis(ankle));
    let (data, first) = (world.mujoco(), world.body("talus_r")?.0);
    let model = data.model();
    let dot = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
    let [mut kg, mut ahead, mut above, mut turns] = [0.0; 4];
    for body in 1..model.body_mass().len() {
        let mut over = body;
        while over != 0 && over != first {
            over = model.body_parentid()[over] as usize;
        }
        if over != first {
            continue;
        }
        let (mass, inertia) = (model.body_mass()[body], model.body_inertia()[body]);
        let (place, axes) = (data.xipos()[body], data.ximat()[body]);
        let arm: [f64; 3] = std::array::from_fn(|i| place[i] - at[i]);
        let along = dot(arm, axis);
        let across: [f64; 3] = std::array::from_fn(|i| arm[i] - axis[i] * along);
        let around: [f64; 3] =
            std::array::from_fn(|i| dot([axes[i], axes[3 + i], axes[6 + i]], axis).powi(2));
        kg += mass;
        ahead += mass * arm[0];
        above += mass * arm[2];
        turns += mass * dot(across, across) + dot(inertia, around);
    }
    Ok([kg, ahead / kg, above / kg, turns])
}

impl Wearer {
    /// The person of this blueprint with these sensors.
    pub fn new(blueprint: &Blueprint, sensors: &Sensors) -> Result<Self, Error> {
        Ok(Self {
            kg: World::new(blueprint).mass(),
            ankle: ankle_height(blueprint)?,
            leg: LEG,
            imu: PerSide::new(|side| sensors.imus[side][0].place),
            standing: sensors.standing(blueprint)?,
            foot: foot(blueprint)?,
            view: sensors.sees_standing(),
        })
    }
}

/// The person stands for so many readings, and after so many of them, the devices learn where 0 is. At 2 ms, that is 2 s and 1.6 s.
const STANDS: (usize, usize) = (1000, 800);
/// The simulation begins in the middle of a step. That jump looks like a gap of so many s in the readings.
const JUMP: f64 = 0.2;

/// How long ago the last reading was, for a device that has stood before.
fn since(first: &mut PerSide<bool>, side: Side, seconds: f64) -> f64 {
    if seconds.is_finite() && seconds > 0.0 && std::mem::take(&mut first[side]) {
        JUMP
    } else {
        seconds
    }
}

/// Takes a share of what the ankle has to hold in each moment. See [`outrigger::reactive`].
///
/// Both devices tell each other how hard the floor pushes.
#[derive(Clone, Copy, Debug)]
pub struct Reactive {
    devices: PerSide<reactive::Reactive<8>>,
    last: PerSide<Option<reactive::Answer>>,
    first: PerSide<bool>,
}

impl Reactive {
    /// Takes this `share` of the torque, from 0 to 0.5, such as 0.15. The person stands still for 2 s first.
    #[must_use]
    pub fn new(fit: &Fit, wearer: &Wearer, share: f64) -> Self {
        Self::with(fit, wearer, share, correction())
    }

    /// The same by physics alone, without what was learned from recordings.
    #[must_use]
    pub fn physics(fit: &Fit, wearer: &Wearer, share: f64) -> Self {
        Self::with(fit, wearer, share, Correction::default())
    }

    fn with(fit: &Fit, wearer: &Wearer, share: f64, correction: Correction) -> Self {
        let settings = reactive::Settings {
            kg: wearer.kg as f32,
            height: wearer.ankle as f32,
            share: share as f32,
            snug: SNUG,
            wiggle: 0.0,
            correction,
        };
        let mut both = Self {
            devices: PerSide::new(|side| {
                reactive::Reactive::new(
                    fit.hinge[side],
                    places(),
                    fit.scale[side],
                    settings,
                    LIMITS,
                )
            }),
            last: PerSide::default(),
            first: PerSide::default(),
        };
        for i in 1..=STANDS.0 {
            for side in Side::BOTH {
                both.torque(side, &wearer.standing[side]);
                if i == STANDS.1 {
                    both.devices[side].stand();
                }
            }
        }
        both.first = PerSide::new(|_| true);
        both
    }

    /// What came out last on this leg, and why. `None` before the first reading.
    pub fn last(&self, side: Side) -> Option<&reactive::Answer> {
        self.last[side].as_ref()
    }
}

impl Exo for Reactive {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        let other = self.last[side.other()]
            .and_then(|answer| answer.load)
            .map_or(0.0, |load| load.force);
        let senses = reactive::Senses {
            imus: imus(readings),
            insole: cells(readings),
            encoder: readings.encoder as f32,
            other: Some(other),
        };
        let seconds = since(&mut self.first, side, readings.seconds);
        self.last[side] = self.devices[side].step(&senses, time(seconds));
        self.last[side].map_or(0.0, |answer| f64::from(answer.torque))
    }
}

/// Like [`Reactive`], but without a force sensor. See [`outrigger::rolling`].
///
/// Both devices tell each other what touches the floor.
#[derive(Clone, Copy, Debug)]
pub struct Rolling {
    devices: PerSide<rolling::Rolling>,
    last: PerSide<Option<rolling::Answer>>,
    first: PerSide<bool>,
    sees: bool,
}

impl Rolling {
    /// Takes this `share` of the torque, from 0 to 0.5, such as 0.15. The person stands still for 2 s first.
    #[must_use]
    pub fn new(fit: &Fit, wearer: &Wearer, share: f64) -> Self {
        Self::with(fit, wearer, share, false)
    }

    /// The same with the distance sensors.
    #[must_use]
    pub fn seeing(fit: &Fit, wearer: &Wearer, share: f64) -> Self {
        Self::with(fit, wearer, share, true)
    }

    fn with(fit: &Fit, wearer: &Wearer, share: f64, sees: bool) -> Self {
        let [heel, ball, tip, height] = SOLE;
        let settings = |[ahead, above, _]: [f64; 3]| rolling::Settings {
            kg: wearer.kg as f32,
            leg: wearer.leg as f32,
            // It has to learn where the ball is, from a wrong start.
            sole: Sole {
                heel: heel as f32,
                ball: (0.8 * ball) as f32,
                tip: (tip - 0.2 * ball) as f32,
                height: height as f32,
                imu: [(ahead - ANKLE) as f32, (above - LIFT) as f32],
                eye: ball as f32,
            },
            share: share as f32,
            snug: SNUG,
        };
        let mut both = Self {
            devices: PerSide::new(|side| {
                rolling::Rolling::new(fit.hinge[side], settings(wearer.imu[side]), LIMITS)
            }),
            // Before the first word of the other device, its foot stands.
            last: PerSide::default(),
            first: PerSide::default(),
            sees,
        };
        for i in 1..=STANDS.0 {
            for side in Side::BOTH {
                let other = if i == 1 {
                    Some(Contact::Flat)
                } else {
                    both.other(side)
                };
                both.step(side, &wearer.standing[side], other, 0.002);
                if i == STANDS.1 {
                    both.devices[side].stand();
                }
            }
        }
        both.first = PerSide::new(|_| true);
        both
    }

    /// What came out last on this leg, and why. `None` before the first reading.
    pub fn last(&self, side: Side) -> Option<&rolling::Answer> {
        self.last[side].as_ref()
    }

    fn other(&self, side: Side) -> Option<Contact> {
        self.last[side.other()]?.contact
    }

    fn step(
        &mut self,
        side: Side,
        readings: &Readings,
        other: Option<Contact>,
        seconds: f64,
    ) -> f64 {
        let senses = rolling::Senses {
            imus: imus(readings),
            encoder: readings.encoder as f32,
            distance: readings
                .distance
                .filter(|_| self.sees)
                .map(|far| far as f32),
            other,
        };
        self.last[side] = self.devices[side].step(&senses, time(seconds));
        self.last[side].map_or(0.0, |answer| f64::from(answer.torque))
    }
}

impl Exo for Rolling {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        let seconds = since(&mut self.first, side, readings.seconds);
        self.step(side, readings, self.other(side), seconds)
    }
}

/// The controller that needs the distance sensors, and has no states. See [`outrigger::smooth`].
///
/// Both devices tell each other how much their foot is on the floor.
#[derive(Clone, Copy, Debug)]
pub struct Smooth {
    devices: PerSide<smooth::Smooth>,
    last: PerSide<Option<smooth::Answer>>,
    first: PerSide<bool>,
}

impl Smooth {
    /// Takes this `share` of the torque, from 0 to 0.5, such as 0.15. The person stands still for 2 s first.
    #[must_use]
    pub fn new(fit: &Fit, wearer: &Wearer, share: f64) -> Self {
        let [heel, ball, _, height] = SOLE;
        let settings = smooth::Settings {
            kg: wearer.kg as f32,
            leg: wearer.leg as f32,
            heel: heel as f32,
            ball: ball as f32,
            height: height as f32,
            share: share as f32,
            snug: SNUG,
        };
        let mut both = Self {
            devices: PerSide::new(|side| smooth::Smooth::new(fit.hinge[side], settings, LIMITS)),
            last: PerSide::default(),
            first: PerSide::default(),
        };
        for i in 1..=STANDS.0 {
            for side in Side::BOTH {
                // Before the first word of the other device, its foot stands.
                let other = if i == 1 { Some(1.0) } else { both.other(side) };
                both.step(side, &wearer.standing[side], other, 0.002);
                if i == STANDS.1 {
                    both.devices[side].stand();
                }
            }
        }
        both.first = PerSide::new(|_| true);
        both
    }

    /// What came out last on this leg, and why. `None` before the first reading.
    pub fn last(&self, side: Side) -> Option<&smooth::Answer> {
        self.last[side].as_ref()
    }

    fn other(&self, side: Side) -> Option<f32> {
        self.last[side.other()]?.hold
    }

    fn step(&mut self, side: Side, readings: &Readings, other: Option<f32>, seconds: f64) -> f64 {
        let senses = smooth::Senses {
            imus: imus(readings),
            encoder: readings.encoder as f32,
            distance: readings.distance.map(|far| far as f32),
            other,
        };
        self.last[side] = self.devices[side].step(&senses, time(seconds));
        self.last[side].map_or(0.0, |answer| f64::from(answer.torque))
    }
}

impl Exo for Smooth {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        let seconds = since(&mut self.first, side, readings.seconds);
        self.step(side, readings, self.other(side), seconds)
    }
}

/// The controller of the ankle device, `outrigger_ankle::controller`: pushes the toes down while the foot carries, and holds them up if they hang while
/// the leg swings. It needs [`Sensors::sit_on_device`].
#[derive(Debug)]
pub struct Seeing {
    devices: PerSide<seeing::Seeing>,
    last: PerSide<Option<smooth::Answer>>,
    /// The insoles, and what they say. They only count once there are [cells](Exo::press).
    calves: PerSide<Calf<ROWS>>,
    felt: PerSide<Option<Felt>>,
    first: PerSide<bool>,
}

impl Seeing {
    /// Takes this `share` of the push, from 0 to 0.5, such as 0.15. The person stands still for 2 s first. `drop_foot` says on which legs the person is
    /// known to have it.
    ///
    /// It is an error if the device cannot stand, such as without a lidar.
    pub fn new(wearer: &Wearer, share: f64, drop_foot: PerSide<bool>) -> Result<Self, Error> {
        let [heel, ball, _, height] = SOLE;
        let [kg, ahead, above, turns] = wearer.foot.map(|number| number as f32);
        // Whoever turns the foot turns the rotor, too.
        let turns = turns + outrigger_ankle::MOTOR.inertia() as f32;
        let worn = |side: Side| outrigger_ankle::Wearer {
            kg: wearer.kg as f32,
            leg: wearer.leg as f32,
            sole: [heel, ball, height].map(|far| far as f32),
            foot: kg,
            middle: [ahead, above],
            turns,
            drop_foot: drop_foot[side],
        };
        let mut both = Self {
            devices: PerSide::new(|side| {
                let leg = match side {
                    Side::Right => outrigger_ankle::Side::Right,
                    Side::Left => outrigger_ankle::Side::Left,
                };
                outrigger_ankle::controller(leg, &worn(side), share as f32)
            }),
            last: PerSide::default(),
            calves: PerSide::new(|_| {
                Calf::new(outrigger_ankle::rows(heel as f32), wearer.kg as f32)
            }),
            felt: PerSide::default(),
            first: PerSide::default(),
        };
        for i in 1..=STANDS.0 {
            for side in Side::BOTH {
                // Before the first word of the other device, its foot stands.
                let other = if i == 1 { Some(1.0) } else { both.other(side) };
                both.step(side, &wearer.standing[side], other, 0.002);
                if i % 15 == 0 {
                    both.see(side, &wearer.view, 0);
                }
                if i == STANDS.1 {
                    let square = wearer.standing[side].encoder as f32;
                    if !both.devices[side].stand_square(square) {
                        return Err(Error::Input(
                            "the ankle device needs a lidar, see `Sensors::sit_on_device`".into(),
                        ));
                    }
                }
            }
        }
        both.first = PerSide::new(|_| true);
        Ok(both)
    }

    /// Tells it where the rows of cells are, in m in front of the ankle, if the insole is not that of the device.
    #[must_use]
    pub fn on_rows(mut self, rows: [f64; ROWS], kg: f64) -> Self {
        self.calves = PerSide::new(|_| Calf::new(rows.map(|row| row as f32), kg as f32));
        self
    }

    /// What came out last on this leg, and why. `None` before the first reading.
    pub fn last(&self, side: Side) -> Option<&smooth::Answer> {
        self.last[side].as_ref()
    }

    /// What the insole on this leg said last. `None` without one.
    pub fn felt(&self, side: Side) -> Option<&Felt> {
        self.felt[side].as_ref()
    }

    /// The device on this leg, to look at.
    pub fn device(&self, side: Side) -> &seeing::Seeing {
        &self.devices[side]
    }

    fn other(&self, side: Side) -> Option<f32> {
        self.last[side.other()]?.hold
    }

    fn step(&mut self, side: Side, readings: &Readings, other: Option<f32>, seconds: f64) -> f64 {
        let other_device = self.devices[side.other()].smooth();
        let (rise, needed) = (other_device.rise(), other_device.needed());
        let device = &mut self.devices[side];
        device.smooth_mut().hear(rise);
        device.smooth_mut().hear_need(needed);
        let encoder = readings.encoder as f32;
        self.last[side] = device.step(&imus(readings), encoder, other, time(seconds));
        self.last[side].map_or(0.0, |answer| f64::from(answer.torque))
    }
}

impl Exo for Seeing {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        let seconds = since(&mut self.first, side, readings.seconds);
        self.step(side, readings, self.other(side), seconds)
    }

    fn see(&mut self, side: Side, points: &[[f32; 2]], old: usize) {
        self.devices[side].see(points, old);
    }

    fn warm(&mut self, side: Side, celsius: f64) {
        self.devices[side].smooth_mut().feel_warmth(celsius as f32);
    }

    fn press(&mut self, side: Side, cells: &[f64; CELLS]) {
        let other = self.felt[side.other()].and_then(|felt| felt.force);
        let calf = &mut self.calves[side];
        calf.hear(other);
        let rows = outrigger_ankle::row_sums(&cells.map(|cell| cell as f32));
        self.felt[side] = calf.step(&rows, time(TURN));
        self.devices[side].smooth_mut().feel_calf(self.felt[side]);
    }
}

/// What is slower than this comes through in [`Proportional`], in Hz.
const CUTOFF: f64 = 40.0;
/// Below this share of the usual push of the toes, it does nothing.
const THRESHOLD: f64 = 0.15;
/// It never pushes more than so many times its amount.
const MOST: f64 = 1.2;

/// Proportional joint moment control (PJMC), as in `OpenExo`: what the toes push, compared with level walking, times a torque.
///
/// It has the filter and the limits of the motor of [`Reactive`], and the original has its own. It does not look after how hot the motor gets.
#[derive(Clone, Copy, Debug)]
pub struct Proportional {
    /// In N·m.
    amount: f64,
    usual: PerSide<f64>,
    /// The push as a share of the usual one, and the last torque in N·m.
    push: PerSide<f64>,
    torque: PerSide<f64>,
}

impl Proportional {
    /// Pushes with so many N·m for each kg of the person when the toes push as usual, such as 0.15.
    #[must_use]
    pub fn new(fit: &Fit, amount: f64) -> Self {
        let amount = amount * KG;
        Self {
            amount: if amount.is_finite() {
                amount.max(0.0)
            } else {
                0.0
            },
            usual: fit.toes,
            push: PerSide::default(),
            torque: PerSide::default(),
        }
    }
}

impl Exo for Proportional {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        let seconds = readings.seconds;
        if !(seconds.is_finite() && seconds > 0.0) {
            return 0.0;
        }
        let push = readings.insole[5..].iter().sum::<f64>() / self.usual[side];
        let wanted = if push.is_finite() {
            let last = &mut self.push[side];
            *last += (push - *last) * seconds / (seconds + 1.0 / (std::f64::consts::TAU * CUTOFF));
            let over = (*last - THRESHOLD) / (1.0 - THRESHOLD);
            (self.amount * over.clamp(0.0, MOST)).min(f64::from(LIMITS.strongest))
        } else {
            0.0
        };
        let most = f64::from(LIMITS.rate) * seconds;
        let torque = &mut self.torque[side];
        *torque += (wanted - *torque).clamp(-most, most);
        *torque
    }
}

/// The controllers that follow the phases of a step, or where the leg is. See [`outrigger::assist`].
///
/// They need no person who stands first, and push from the second step on.
#[derive(Clone, Copy, Debug)]
pub struct Assisted<L> {
    devices: PerSide<Assist<L>>,
    insoles: PerSide<Insole<8>>,
}

impl<L: Law + Copy> Assisted<L> {
    /// Any law of [`outrigger::assist`].
    #[must_use]
    pub fn new(fit: &Fit, law: L) -> Self {
        Self {
            devices: PerSide::new(|side| Assist::new(fit.hinge[side], law, SLOWER)),
            insoles: PerSide::new(|side| Insole::new(places(), fit.scale[side])),
        }
    }
}

impl Assisted<Profile> {
    /// Pushes at a fixed time of each step, with so many N·m at the peak.
    #[must_use]
    pub fn timed(fit: &Fit, torque: f64) -> Self {
        let law = Profile {
            torque: torque as f32,
            start: 0.5,
            peak: 0.85,
            end: 0.95,
        };
        Self::new(fit, law)
    }
}

impl Assisted<Shaping> {
    /// Energy shaping: adds this `share` of the torque that healthy ankles have where the leg is, such as 0.15. It can also lift the toes.
    #[must_use]
    pub fn shaping(fit: &Fit, share: f64) -> Self {
        let file = include_str!("../../python/bench/shaping.txt");
        Self::new(fit, shaped(file, share))
    }
}

impl Assisted<Amplified> {
    /// The same with an insole.
    #[must_use]
    pub fn amplified(fit: &Fit, share: f64) -> Self {
        let file = include_str!("../../python/bench/insole.txt");
        let law = Amplified {
            shaping: shaped(file, share),
            force: numbers(file, 2 * TERMS),
            moment: numbers(file, 2 * TERMS + FLOOR_TERMS),
        };
        Self::new(fit, law)
    }
}

impl<L: Law> Exo for Assisted<L> {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        let time = time(readings.seconds);
        let load = self.insoles[side].step(&cells(readings), time);
        self.devices[side]
            .step_on(&imus(readings), load.as_ref(), time)
            .map_or(0.0, |command| f64::from(command.torque))
    }
}
