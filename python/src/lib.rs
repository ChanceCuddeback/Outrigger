//! The controllers of `outrigger`, for simulators in Python.
//!
//! An IMU reading is a list of six numbers: how fast it turns around x, y and z in rad/s, and what pushes along them in m/s².

use outrigger::{
    ahead::Look,
    ankle::{Ankle, FindHinge, Hinge},
    assist::{Assist, Follow, Law, Profile, Rest},
    calf,
    clearance::Clearance,
    doubt::Doubts,
    feel,
    fit::{FitCheck, Sweep},
    floor::Foot,
    footing::{Contact, Sole},
    insole::{Amplified, FLOOR_TERMS, FitInsole, Insole, Load},
    joint::Places,
    limits::Limits,
    moment::{Correction, features, floor_moment},
    motor::{self, Build},
    need::Need,
    prefer,
    reactive::{Answer, Senses, Settings},
    rolling,
    seeing::Seeing,
    shaping::{Shaping, TERMS},
    smooth,
    steps::{Gait, Phase},
    swing::Lift,
    warmth::Warmth,
};
use pyo3::{exceptions::PyValueError, prelude::*};
use trimline::{
    imu::Imu,
    nalgebra::Vector3,
    skeg::{Controller, Elapsed},
};

fn imu([a, b, c, x, y, z]: [f32; 6]) -> Imu<f32> {
    Imu {
        gyro: Vector3::new(a, b, c),
        accel: Vector3::new(x, y, z),
    }
}

/// Any of the laws, chosen while it runs.
enum Any {
    Rest,
    Profile(Profile),
    Follow(Follow),
    Shaping(Shaping),
    Amplified(Amplified),
}

impl Law for Any {
    fn torque(&self, gait: &Gait, ankle: &Ankle) -> f32 {
        match self {
            Self::Rest => Rest.torque(gait, ankle),
            Self::Profile(law) => law.torque(gait, ankle),
            Self::Follow(law) => law.torque(gait, ankle),
            Self::Shaping(law) => law.torque(gait, ankle),
            Self::Amplified(law) => law.torque(gait, ankle),
        }
    }

    fn torque_on(&self, gait: &Gait, ankle: &Ankle, load: Option<&Load>) -> f32 {
        match self {
            Self::Amplified(law) => law.torque_on(gait, ankle, load),
            _ => self.torque(gait, ankle),
        }
    }
}

/// How many force sensors an insole has here.
const CELLS: usize = 8;

/// Finds out how the IMUs sit and how much the insole reads, while somebody walks.
#[pyclass]
#[derive(Default)]
struct Fitting(FindHinge, FitInsole);

#[pymethods]
impl Fitting {
    #[new]
    fn new() -> Self {
        Self::default()
    }

    /// Watches one reading of foot and shank.
    fn add(&mut self, foot: [f32; 6], shank: [f32; 6]) {
        self.0.add(&[imu(foot), imu(shank)]);
    }

    /// Watches one reading of the insole, so many s after the last one.
    fn add_insole(&mut self, readings: [f32; CELLS], seconds: f32) {
        self.1.add(&readings, seconds);
    }

    /// What to multiply the readings of the insole with to get N/kg. `None` if it has not seen enough.
    fn scale(&self) -> Option<f32> {
        self.1.scale()
    }

    /// Four directions, each as three numbers: the hinge as foot and shank see it, and up as they do. `None` if this was no walking.
    fn hinge(&self) -> Option<[[f32; 3]; 4]> {
        let Hinge {
            on_foot,
            on_shank,
            foot_up,
            shank_up,
        } = self.0.hinge()?;
        Some([on_foot, on_shank, foot_up, shank_up].map(Into::into))
    }
}

/// An exoskeleton for one ankle, from the readings to the torque.
#[pyclass]
struct Exo {
    assist: Assist<Any>,
    insole: Option<Insole<CELLS>>,
    /// What came out last.
    #[pyo3(get)]
    phase: &'static str,
    /// In s, or `None` without a step.
    #[pyo3(get)]
    since_strike: Option<f32>,
    /// From 0 to 1, or `None` in the air.
    #[pyo3(get)]
    stance: Option<f32>,
    /// Of the ankle, in rad.
    #[pyo3(get)]
    angle: Option<f32>,
    /// In rad.
    #[pyo3(get)]
    shank_tilt: Option<f32>,
}

#[pymethods]
impl Exo {
    /// `hinge` comes from `Fitting`. `law` is `rest`, `profile` with torque, start, peak and end, or `follow` with stiffness and tilt,
    /// or `shaping` with a scale in kg, 19 numbers for the stance and 19 for the swing. `amplified` has
    /// 11 more for the force of the floor and 11 for its moment, and needs an insole: the places of its sensors in m in front of the ankle,
    /// and its scale.
    /// `limits` are the strongest torque, the average one, seconds to warm up, and the fastest change in N·m/s.
    #[new]
    #[pyo3(signature = (hinge, law, numbers, limits, insole=None))]
    fn new(
        hinge: [[f32; 3]; 4],
        law: &str,
        numbers: Vec<f32>,
        limits: [f32; 4],
        insole: Option<([f32; CELLS], f32)>,
    ) -> PyResult<Self> {
        let law = match (law, numbers.as_slice()) {
            ("rest", []) => Any::Rest,
            ("profile", &[torque, start, peak, end]) => Any::Profile(Profile {
                torque,
                start,
                peak,
                end,
            }),
            ("follow", &[stiffness, from]) => Any::Follow(Follow { stiffness, from }),
            ("shaping", [scale, numbers @ ..]) if numbers.len() == 2 * TERMS => {
                Any::Shaping(Shaping {
                    stance: core::array::from_fn(|i| numbers[i]),
                    swing: core::array::from_fn(|i| numbers[TERMS + i]),
                    scale: *scale,
                })
            }
            ("amplified", [scale, numbers @ ..])
                if numbers.len() == 2 * (TERMS + FLOOR_TERMS) && insole.is_some() =>
            {
                Any::Amplified(Amplified {
                    shaping: Shaping {
                        stance: core::array::from_fn(|i| numbers[i]),
                        swing: core::array::from_fn(|i| numbers[TERMS + i]),
                        scale: *scale,
                    },
                    force: core::array::from_fn(|i| numbers[2 * TERMS + i]),
                    moment: core::array::from_fn(|i| numbers[2 * TERMS + FLOOR_TERMS + i]),
                })
            }
            _ => {
                return Err(PyValueError::new_err(format!(
                    "no law {law} with {} numbers",
                    numbers.len()
                )));
            }
        };
        let [on_foot, on_shank, foot_up, shank_up] = hinge.map(Vector3::from);
        let [strongest, average, seconds, rate] = limits;
        let hinge = Hinge {
            on_foot,
            on_shank,
            foot_up,
            shank_up,
        };
        let limits = Limits {
            strongest,
            average,
            seconds,
            rate,
        };
        Ok(Self {
            assist: Assist::new(hinge, law, limits),
            insole: insole.map(|(places, scale)| Insole::new(places, scale)),
            phase: "unknown",
            since_strike: None,
            stance: None,
            angle: None,
            shank_tilt: None,
        })
    }

    /// Uses a reading of foot and shank, so many s after the last one. Gives the torque that pushes the toes down, in N·m.
    #[pyo3(signature = (foot, shank, seconds, insole=None))]
    fn step(
        &mut self,
        foot: [f32; 6],
        shank: [f32; 6],
        seconds: f32,
        insole: Option<[f32; CELLS]>,
    ) -> PyResult<f32> {
        let imus = [imu(foot), imu(shank)];
        let time = Elapsed::seconds(seconds);
        let load = self
            .insole
            .as_mut()
            .zip(insole)
            .and_then(|(insole, readings)| insole.step(&readings, time));
        let command = self.assist.step_on(&imus, load.as_ref(), time);
        let command =
            command.ok_or_else(|| PyValueError::new_err(format!("{seconds} s is no time")))?;
        self.phase = match command.gait.map(|gait| gait.phase) {
            None | Some(Phase::Unknown) => "unknown",
            Some(Phase::Swing) => "swing",
            Some(Phase::HeelStrike) => "heel strike",
            Some(Phase::Flat) => "flat",
            Some(Phase::HeelOff) => "heel off",
        };
        self.since_strike = command.gait.and_then(|gait| gait.since_strike);
        self.stance = command.gait.and_then(|gait| gait.stance);
        self.angle = command.ankle.map(|ankle| ankle.angle);
        self.shank_tilt = command.ankle.map(|ankle| ankle.shank_tilt);
        Ok(command.torque)
    }
}

/// The names of all doubts.
fn names(doubts: Doubts) -> Vec<&'static str> {
    [
        (doubts.nonsense, "nonsense"),
        (doubts.flying, "flying"),
        (doubts.bent, "bent"),
        (doubts.weight, "weight"),
        (doubts.steep, "steep"),
        (doubts.waiting, "waiting"),
    ]
    .into_iter()
    .filter_map(|(doubt, name)| doubt.then_some(name))
    .collect()
}

/// The controller that only reacts to what the floor does now, for one ankle.
#[pyclass]
struct Reactive {
    device: outrigger::reactive::Reactive<CELLS>,
    last: Option<Answer>,
}

#[pymethods]
impl Reactive {
    /// `hinge` and `scale` come from `Fitting`, and `places` are those of the force sensors, in m in front of the ankle. `settings` are the
    /// weight in kg, the height of the ankle above the insole in m, the share, and the least torque and the wiggle in N·m.
    /// `correction` has 8 numbers. `limits` are as in `Exo`.
    #[new]
    fn new(
        hinge: [[f32; 3]; 4],
        places: [f32; CELLS],
        scale: f32,
        settings: [f32; 5],
        correction: [f32; 8],
        limits: [f32; 4],
    ) -> Self {
        let [on_foot, on_shank, foot_up, shank_up] = hinge.map(Vector3::from);
        let [strongest, average, seconds, rate] = limits;
        let [kg, height, share, snug, wiggle] = settings;
        Self {
            device: outrigger::reactive::Reactive::new(
                Hinge {
                    on_foot,
                    on_shank,
                    foot_up,
                    shank_up,
                },
                places,
                scale,
                Settings {
                    kg,
                    height,
                    share,
                    snug,
                    wiggle,
                    correction: Correction(correction),
                },
                Limits {
                    strongest,
                    average,
                    seconds,
                    rate,
                },
            ),
            last: None,
        }
    }

    /// Learns where 0 is, while the person stands upright.
    fn stand(&mut self) -> bool {
        self.device.stand()
    }

    /// Uses one reading. `other` is the force on the other foot in N/kg. Gives the torque that pushes the toes down, in N·m.
    #[pyo3(signature = (foot, shank, insole, encoder, seconds, other=None))]
    fn step(
        &mut self,
        foot: [f32; 6],
        shank: [f32; 6],
        insole: [f32; CELLS],
        encoder: f32,
        seconds: f32,
        other: Option<f32>,
    ) -> PyResult<f32> {
        let senses = Senses {
            imus: [imu(foot), imu(shank)],
            insole,
            encoder,
            other,
        };
        self.last = self.device.step(&senses, Elapsed::seconds(seconds));
        self.last
            .map(|answer| answer.torque)
            .ok_or_else(|| PyValueError::new_err(format!("{seconds} s is no time")))
    }

    /// What calf and motor hold together, in N·m.
    #[getter]
    fn needs(&self) -> Option<f32> {
        self.last?.needs
    }

    /// In N/kg.
    #[getter]
    fn force(&self) -> Option<f32> {
        Some(self.last?.load?.force)
    }

    /// The force in N/kg, its center in m, and the tilts of foot and shank in rad: what `corrections` needs.
    #[getter]
    fn seen(&self) -> Option<[f32; 4]> {
        let (load, ankle) = (self.last?.load?, self.last?.ankle?);
        Some([
            load.force,
            load.center,
            ankle.angle + ankle.shank_tilt,
            ankle.shank_tilt,
        ])
    }

    /// Whether it is sure.
    #[getter]
    fn sure(&self) -> bool {
        self.last.is_some_and(|answer| answer.doubts.sure())
    }

    /// What it doubts now.
    #[getter]
    fn doubts(&self) -> Vec<&'static str> {
        self.last
            .map_or_else(Vec::new, |answer| names(answer.doubts))
    }

    /// How much the insole reads for each N·m of the motor, and how uncertain that is.
    #[getter]
    fn insole_gain(&self) -> Option<(f32, f32)> {
        self.device.insole_gain()
    }
}

/// The controller that needs no force sensor, for one ankle.
#[pyclass]
struct Rolling {
    device: rolling::Rolling,
    last: Option<rolling::Answer>,
}

fn name(contact: Contact) -> &'static str {
    match contact {
        Contact::Air => "air",
        Contact::Heel => "heel",
        Contact::Flat => "flat",
        Contact::Ball => "ball",
    }
}

/// With a distance sensor on the foot, or with the map of a lidar.
enum Device {
    Smooth(Box<smooth::Smooth>),
    Seeing(Box<Seeing>),
}

impl Device {
    fn smooth(&self) -> &smooth::Smooth {
        match self {
            Self::Smooth(device) => device,
            Self::Seeing(device) => device.smooth(),
        }
    }

    fn smooth_mut(&mut self) -> &mut smooth::Smooth {
        match self {
            Self::Smooth(device) => device,
            Self::Seeing(device) => device.smooth_mut(),
        }
    }
}

/// The controller without states, see `outrigger::smooth`.
#[pyclass]
struct Smooth {
    device: Device,
    last: Option<smooth::Answer>,
}

/// The share, the weight in kg, how far its middle is in front of the ankle and above it in m, how hard it is to turn in kg·m², the neutral angle
/// in rad, the time in s, and the most torque in N·m.
fn lift_from([share, kg, ahead, above, turns, neutral, returns, most]: [f32; 8]) -> Lift {
    Lift {
        share,
        kg,
        middle: [ahead, above],
        turns,
        neutral,
        returns,
        most,
    }
}

#[pymethods]
impl Smooth {
    /// `settings` are the weight in kg, the length of the leg in m, the share, and the least torque in N·m. `foot` has in m: heel and ball in
    /// front of the ankle, and the height of the ankle. The distance sensor sits beside the ball. `limits` are as in `Exo`.
    /// `lift` holds up the toes: the share, the weight of the foot in kg, how far its middle is in front of the ankle and above it in m, how
    /// hard it is to turn in kg·m², the neutral angle in rad, the time in s, and the most torque in N·m. See `outrigger::swing`.
    #[new]
    ///
    /// `clearance` lifts the toes higher for the next steps if they came too close to the floor: the least gap in m, the highest angle of the ankle
    /// in rad, and how long it keeps that in s. `need` lifts them only if they hang while the leg swings: the angles in rad from which on it takes all
    /// of the lift, and none, and how much there is at the start, from 0 to 1.
    ///
    /// `look` lifts them before a step up that a small lidar sees: how much in rad, from which height on it counts and from which in full, in m, how
    /// long it keeps that in s, and where it begins to look, in m in front of the ankle. Give the pictures to `see`.
    ///
    /// With `sight`, the gap comes from the pictures as well, and `distance` is not used: where the IMU on the foot is, forward and up from the ankle, and
    /// where the floor begins in front of the ankle, in m. See `outrigger::seeing`.
    ///
    /// `places` checks the encoder with both IMUs: where that of the foot and that of the shank are from the axis, along their own axes, in m. See
    /// `outrigger::joint`.
    #[pyo3(signature = (hinge, settings, foot, limits, lift=None, clearance=None, need=None, look=None, sight=None, places=None))]
    #[allow(clippy::too_many_arguments, reason = "Python names them")]
    fn new(
        hinge: [[f32; 3]; 4],
        settings: [f32; 4],
        foot: [f32; 3],
        limits: [f32; 4],
        lift: Option<[f32; 8]>,
        clearance: Option<[f32; 3]>,
        need: Option<[f32; 3]>,
        look: Option<[f32; 5]>,
        sight: Option<[f32; 3]>,
        places: Option<[[f32; 3]; 2]>,
    ) -> Self {
        let [on_foot, on_shank, foot_up, shank_up] = hinge.map(Vector3::from);
        let [strongest, average, seconds, rate] = limits;
        let [kg, leg, share, snug] = settings;
        let [heel, ball, height] = foot;
        let lift = lift.map_or(Lift::NONE, lift_from);
        let device = smooth::Smooth::new(
            Hinge {
                on_foot,
                on_shank,
                foot_up,
                shank_up,
            },
            smooth::Settings {
                kg,
                leg,
                heel,
                ball,
                height,
                share,
                snug,
            },
            Limits {
                strongest,
                average,
                seconds,
                rate,
            },
        )
        .lifting(lift)
        .clearing(
            clearance.map_or(Clearance::NONE, |[least, highest, keeps]| Clearance {
                least,
                highest,
                keeps,
            }),
        )
        .looking(
            look.map_or(Look::NONE, |[raise, from_height, full, keeps, from]| Look {
                raise,
                counts: [from_height, full],
                keeps,
                from,
            }),
        );
        let device = match places {
            Some([foot, shank]) => device.checking(Places {
                foot: foot.into(),
                shank: shank.into(),
            }),
            None => device,
        };
        let device = match need {
            Some([hangs, fine, starts]) => device.as_needed(Need {
                hangs,
                fine,
                starts,
            }),
            None => device,
        };
        Self {
            device: match sight {
                Some([forward, up, from]) => Device::Seeing(Box::new(Seeing::new(
                    device,
                    Foot {
                        imu: [forward, up],
                        ball: [ball, -height],
                        from,
                    },
                ))),
                None => Device::Smooth(Box::new(device)),
            },
            last: None,
        }
    }

    /// How far foot and shank are tilted, in rad. `None` before the first reading.
    #[getter]
    fn tilts(&self) -> Option<[f32; 2]> {
        self.device.smooth().tilts()
    }

    /// The angle of the ankle by both IMUs and without the encoder, in rad. `None` without `places`.
    #[getter]
    fn checked(&self) -> Option<f32> {
        self.device.smooth().checked()
    }

    /// How much of the lift the person needs, from 0 to 1.
    #[getter]
    fn needed(&self) -> f32 {
        self.device.smooth().needed()
    }

    /// One picture of the lidar: points forward and up from the ankle along the shank, in m, and how many steps ago the light came back.
    fn see(&mut self, points: Vec<[f32; 2]>, old: usize) {
        match &mut self.device {
            Device::Smooth(device) => device.see(&points, old),
            Device::Seeing(device) => device.see(&points, old),
        }
    }

    /// From now on it pushes less before the motor of the ankle device gets too warm, see `outrigger::warmth`.
    fn cool(&mut self) {
        let smooth = self.device.smooth_mut();
        *smooth = smooth.cooled(Warmth::new(outrigger_ankle::COOLING));
    }

    /// From now on, somebody who needs all of the lift only gets this share of the push, and it is in between for the others.
    fn spare(&mut self, share: f32) {
        let smooth = self.device.smooth_mut();
        *smooth = smooth.sparing(share);
    }

    /// Hears how much the other leg needs the lift, which is its `needed`.
    fn hear_need(&mut self, share: f32) {
        self.device.smooth_mut().hear_need(share);
    }

    /// What an insole says: the torque of the calf in N·m, and how sure it is, from 0 to 1. `None` if it says nothing.
    fn feel_calf(&mut self, felt: Option<(f32, f32)>) {
        let felt = felt.map(|(calf, sure)| calf::Felt {
            calf,
            force: None,
            sure,
        });
        self.device.smooth_mut().feel_calf(felt);
    }

    /// A reading of the thermistor in the motor, in °C. Only counts after `cool`.
    fn warm(&mut self, celsius: f32) {
        self.device.smooth_mut().feel_warmth(celsius);
    }

    /// Winding, housing and air, in °C. `None` without `cool`.
    #[getter]
    fn temperatures(&self) -> Option<[f32; 3]> {
        let now = self.device.smooth().warmth()?.knows();
        Some([now.winding, now.housing, now.air])
    }

    /// Which shares of push and lift the motor can afford now, from 0 to 1.
    #[getter]
    fn shares(&self) -> [f32; 2] {
        self.device.smooth().shares()
    }

    /// Hears what step the lidar on the other leg sees, in m, which is its `rise`.
    fn hear(&mut self, rise: f32) {
        self.device.smooth_mut().hear(rise);
    }

    /// The highest step up that the lidar has seen lately, in m.
    #[getter]
    fn rise(&self) -> f32 {
        self.device.smooth().rise()
    }

    /// How much higher than neutral it holds the toes now, in rad.
    #[getter]
    fn raised(&self) -> f32 {
        self.device.smooth().raised()
    }

    /// The same, but the person may stand with bent knees. `square` is what the encoder reads with a right angle between shank and foot, in rad.
    fn stand_square(&mut self, square: f32) -> bool {
        match &mut self.device {
            Device::Smooth(device) => device.stand_square(square),
            Device::Seeing(device) => device.stand_square(square),
        }
    }

    /// Changes how it holds up the toes. Do that while the foot is on the floor.
    fn set_lift(&mut self, lift: [f32; 8]) {
        self.device.smooth_mut().set_lift(lift_from(lift));
    }

    /// A small torque for the next steps, in N·m, only for a foot in the air. See `Feel`.
    fn set_test(&mut self, torque: f32) {
        self.device.smooth_mut().set_test(torque);
    }

    /// Learns where 0 is, while the person stands upright.
    fn stand(&mut self) -> bool {
        self.device.smooth_mut().stand()
    }

    /// Uses one reading. `other` is `hold` of the other foot, and `distance` what the distance sensor reads, in m. Gives the torque that pushes
    /// the toes down, in N·m.
    #[pyo3(signature = (foot, shank, encoder, seconds, other=None, distance=None))]
    fn step(
        &mut self,
        foot: [f32; 6],
        shank: [f32; 6],
        encoder: f32,
        seconds: f32,
        other: Option<f32>,
        distance: Option<f32>,
    ) -> PyResult<f32> {
        let (imus, time) = ([imu(foot), imu(shank)], Elapsed::seconds(seconds));
        self.last = match &mut self.device {
            Device::Smooth(device) => device.step(
                &smooth::Senses {
                    imus,
                    encoder,
                    distance,
                    other,
                },
                time,
            ),
            Device::Seeing(device) => device.step(&imus, encoder, other, time),
        };
        self.last
            .map(|answer| answer.torque)
            .ok_or_else(|| PyValueError::new_err(format!("{seconds} s is no time")))
    }

    /// How much this foot is on the floor to stay, from 0 to 1. `None` without good readings.
    #[getter]
    fn hold(&self) -> Option<f32> {
        self.last?.hold
    }

    /// What calf and motor hold together, in N·m.
    #[getter]
    fn needs(&self) -> Option<f32> {
        self.last?.needs
    }

    /// How far the distance sensor has moved away from the floor since the person stood, as learned, in m.
    #[getter]
    fn shift(&self) -> f32 {
        self.device.smooth().shift()
    }

    /// How far the ball is above the floor in the map of the lidar, in m. `None` without `sight`, or if no
    /// picture has shown the floor yet.
    #[getter]
    fn gap(&self) -> Option<f32> {
        match &self.device {
            Device::Smooth(_) => None,
            Device::Seeing(device) => device.floor().gap(),
        }
    }

    /// How steep the ground seems, in rad.
    #[getter]
    fn ground(&self) -> f32 {
        self.device.smooth().ground()
    }

    /// Where the ankle is in the map of the lidar, forward and up, in m. `None` without `sight`.
    #[getter]
    fn place(&self) -> Option<[f32; 2]> {
        match &self.device {
            Device::Smooth(_) => None,
            Device::Seeing(device) => Some(device.floor().ankle()),
        }
    }

    /// How far it trusts its sensors, from 0 to 1.
    #[getter]
    fn trust(&self) -> f32 {
        self.last.map_or(0.0, |answer| answer.trust)
    }
}

/// Finds out how hard a foot is to turn, see `outrigger::feel`.
#[pyclass]
struct Feel(feel::Feel);

#[pymethods]
impl Feel {
    /// The size of the test torque in N·m, how hard the foot is to turn by a table, the least and the most of that in kg·m², and where the chance
    /// begins.
    #[new]
    fn new(size: f32, table: f32, least: f32, most: f32, seed: u32) -> Self {
        Self(feel::Feel::new(feel::Settings {
            size,
            table,
            least,
            most,
            seed,
        }))
    }

    /// Uses one reading: how fast the foot turns in rad/s, what the motor gives in N·m, `hold` and `trust` of the controller, and the time in s.
    /// Gives the torque for `Smooth.set_test`.
    #[pyo3(signature = (rate, motor, hold, trust, seconds))]
    fn step(
        &mut self,
        rate: f32,
        motor: Option<f32>,
        hold: Option<f32>,
        trust: f32,
        seconds: f32,
    ) -> PyResult<f32> {
        let reading = feel::Reading {
            rate,
            motor,
            hold,
            trust,
        };
        self.0
            .step(&reading, Elapsed::seconds(seconds))
            .ok_or_else(|| PyValueError::new_err(format!("{seconds} s is no time")))
    }

    /// The number to use, in kg·m².
    #[getter]
    fn turns(&self) -> f32 {
        self.0.turns()
    }

    /// The value and one standard deviation of it, in kg·m², from how many swings, and whether it believes that.
    #[getter]
    fn found(&self) -> (f32, f32, u16, bool) {
        let found = self.0.found();
        (found.turns, found.unsure, found.swings, found.believed)
    }
}

#[pymethods]
impl Rolling {
    /// `settings` are the weight in kg, the length of the leg in m, the share, and the least torque in N·m. `sole` has in m: heel, ball and tip
    /// in front of the ankle, the height of the ankle, where the IMU is in front of the ankle and above it, and how far the distance sensor is in front.
    /// `limits` are as in `Exo`.
    #[new]
    fn new(hinge: [[f32; 3]; 4], settings: [f32; 4], sole: [f32; 7], limits: [f32; 4]) -> Self {
        let [on_foot, on_shank, foot_up, shank_up] = hinge.map(Vector3::from);
        let [strongest, average, seconds, rate] = limits;
        let [kg, leg, share, snug] = settings;
        let [heel, ball, tip, height, ahead, above, eye] = sole;
        let sole = Sole {
            heel,
            ball,
            tip,
            height,
            imu: [ahead, above],
            eye,
        };
        Self {
            device: rolling::Rolling::new(
                Hinge {
                    on_foot,
                    on_shank,
                    foot_up,
                    shank_up,
                },
                rolling::Settings {
                    kg,
                    leg,
                    sole,
                    share,
                    snug,
                },
                Limits {
                    strongest,
                    average,
                    seconds,
                    rate,
                },
            ),
            last: None,
        }
    }

    /// Learns where 0 is, while the person stands upright.
    fn stand(&mut self) -> bool {
        self.device.stand()
    }

    /// Uses one reading. `other` is `contact` of the other foot, and `distance` what the distance sensor reads, in m. Gives the torque that pushes the toes down, in N·m.
    #[pyo3(signature = (foot, shank, encoder, seconds, other=None, distance=None))]
    fn step(
        &mut self,
        foot: [f32; 6],
        shank: [f32; 6],
        encoder: f32,
        seconds: f32,
        other: Option<&str>,
        distance: Option<f32>,
    ) -> PyResult<f32> {
        let other = match other {
            None => None,
            Some("air") => Some(Contact::Air),
            Some("heel") => Some(Contact::Heel),
            Some("flat") => Some(Contact::Flat),
            Some("ball") => Some(Contact::Ball),
            Some(other) => return Err(PyValueError::new_err(format!("no contact {other}"))),
        };
        let senses = rolling::Senses {
            imus: [imu(foot), imu(shank)],
            encoder,
            other,
            distance,
        };
        self.last = self.device.step(&senses, Elapsed::seconds(seconds));
        self.last
            .map(|answer| answer.torque)
            .ok_or_else(|| PyValueError::new_err(format!("{seconds} s is no time")))
    }

    /// What touches the floor: `air`, `heel`, `flat` or `ball`. `None` without good readings.
    #[getter]
    fn contact(&self) -> Option<&'static str> {
        self.last?.contact.map(name)
    }

    /// What calf and motor hold together, in N·m.
    #[getter]
    fn needs(&self) -> Option<f32> {
        self.last?.needs
    }

    /// Whether it is sure.
    #[getter]
    fn sure(&self) -> bool {
        self.last.is_some_and(|answer| answer.doubts.sure())
    }

    /// What it doubts now.
    #[getter]
    fn doubts(&self) -> Vec<&'static str> {
        self.last
            .map_or_else(Vec::new, |answer| names(answer.doubts))
    }

    /// How long it takes to shift the weight, as learned, in s.
    #[getter]
    fn shifts(&self) -> f32 {
        self.device.shifts()
    }

    /// How far the ball is in front of the ankle, as learned, in m.
    #[getter]
    fn ball(&self) -> f32 {
        self.device.sole().ball
    }
}

/// The torque by physics alone, in N·m/kg, and what each number of a correction would add. `seen` comes from `Reactive.seen`.
#[pyfunction]
fn corrections(seen: [f32; 4], height: f32) -> (f32, [f32; 8]) {
    let [force, center, tilt, shank] = seen;
    let load = Load { force, center };
    (
        floor_moment(&load, tilt, height),
        features(&load, tilt, shank, height),
    )
}

/// Finds slack, stiffness and friction from a slow sweep of the motor.
#[pyclass]
struct Fit(Sweep, FitCheck);

#[pymethods]
impl Fit {
    /// Up to so many N·m, and so many s for one round.
    #[new]
    fn new(strongest: f32, seconds: f32) -> Self {
        let sweep = Sweep { strongest, seconds };
        Self(sweep, FitCheck::new(sweep))
    }

    /// What the motor has to do so many s after the start, in N·m.
    fn torque(&self, time: f32) -> f32 {
        self.0.torque(time)
    }

    /// Watches the torque, and the angle of the ankle by the encoder and by the IMUs, in rad.
    fn add(&mut self, torque: f32, encoder: f32, ankle: f32) {
        self.1.add(torque, encoder, ankle);
    }

    /// Slack in rad, stiffness in N·m/rad and friction in N·m.
    #[getter]
    fn found(&self) -> Option<(f32, f32, f32)> {
        self.1
            .fit()
            .map(|fit| (fit.slack, fit.stiffness, fit.friction))
    }
}

/// Looks at the steps of one leg, see `outrigger::prefer`.
#[pyclass]
struct Meter {
    meter: prefer::Meter,
}

#[pymethods]
impl Meter {
    /// `on_foot` is the first axis of the hinge, and `long` how far the ball is in front of the heel, in m.
    #[new]
    fn new(on_foot: [f32; 3], long: f32) -> Self {
        Self {
            meter: prefer::Meter::new(on_foot.into(), long),
        }
    }

    /// Uses one reading of the foot, and what the controller answered to it. When the foot has landed, it gives the stride: how close the toes
    /// came to the floor in m, how fast the ball landed in m/s, the warmth in (N·m)²·s, and the least trust.
    fn step(
        &mut self,
        foot: [f32; 6],
        distance: Option<f32>,
        hold: Option<f32>,
        trust: f32,
        torque: f32,
        seconds: f32,
    ) -> Option<[f32; 4]> {
        let imu = imu(foot);
        let reading = prefer::Reading {
            gyro: imu.gyro,
            accel: imu.accel,
            distance,
            hold,
            trust,
            torque,
        };
        self.meter
            .step(&reading, Elapsed::seconds(seconds))
            .map(|stride| [stride.toes, stride.slap, stride.warmth, stride.trust])
    }
}

/// Looks for the cheapest value of one setting while somebody walks, see `outrigger::prefer`.
#[pyclass]
struct Prefer {
    prefer: prefer::Prefer,
}

#[pymethods]
impl Prefer {
    /// `range` has the least, the most and the first value, how close the toes may come in m, and the least trust. `price` has what a slap costs
    /// for each m/s, the warmth for each (N·m)²·s, toes that are too close for each m, and how far they should stay away in m.
    #[new]
    fn new(range: [f32; 5], price: [f32; 4]) -> Self {
        let [from, to, start, toes, trust] = range;
        let [slap, warmth, close, clear] = price;
        Self {
            prefer: prefer::Prefer::new(
                prefer::Range {
                    from,
                    to,
                    start,
                    toes,
                    trust,
                },
                prefer::Price {
                    slap,
                    warmth,
                    close,
                    clear,
                },
            ),
        }
    }

    /// Uses one stride of a `Meter`, and gives the value for the next swing.
    fn step(&mut self, stride: [f32; 4]) -> f32 {
        let [toes, slap, warmth, trust] = stride;
        self.prefer.step(&prefer::Stride {
            toes,
            slap,
            warmth,
            trust,
        })
    }

    #[getter]
    fn value(&self) -> f32 {
        self.prefer.value()
    }

    /// "tries", "proves", "keeps" or "leaves".
    #[getter]
    fn phase(&self) -> &'static str {
        match self.prefer.phase() {
            prefer::Phase::Tries => "tries",
            prefer::Phase::Proves => "proves",
            prefer::Phase::Keeps => "keeps",
            prefer::Phase::Leaves => "leaves",
        }
    }

    /// How much cheaper each step was with the new value, and how many times that is larger than its error. `None` before that is proved.
    #[getter]
    fn sure(&self) -> Option<(f32, f32)> {
        self.prefer.sure()
    }
}

/// Where the sensors of the ankle device sit, see `outrigger_ankle`. For each one its place in m from the axis of the actuator: forward, outward and up. For the
/// lidar also how far its middle looks down in rad, what it sees along and across the way of walking in rad, and which part of that across is clear.
#[pyfunction]
fn device(py: Python<'_>) -> PyResult<Bound<'_, pyo3::types::PyDict>> {
    use outrigger_ankle::{BAR_IMU, CLEAR, HEIGHT, LIDAR, OUTSIDE, PLATE_IMU, VIEW};
    let all = pyo3::types::PyDict::new(py);
    all.set_item("outside", OUTSIDE)?;
    all.set_item("height", HEIGHT)?;
    all.set_item("plate_imu", PLATE_IMU.place)?;
    all.set_item("bar_imu", BAR_IMU.place)?;
    all.set_item("lidar", LIDAR.place)?;
    all.set_item("down", LIDAR.turn[1])?;
    all.set_item("view", VIEW)?;
    all.set_item("clear", CLEAR)?;
    all.set_item("begins", outrigger_ankle::foot(0.0).from)?;
    let (look, need) = (outrigger_ankle::LOOK, outrigger_ankle::NEED);
    let [from, to] = look.counts;
    all.set_item("look", [look.raise, from, to, look.keeps, look.from])?;
    all.set_item("need", [need.hangs, need.fine, need.starts])?;
    all.set_item("neutral", outrigger_ankle::NEUTRAL)?;
    let insole = outrigger_ankle::INSOLE;
    all.set_item("insole", (insole.size, insole.cell, insole.range))?;
    all.set_item("rows", outrigger_ankle::rows(0.0))?;
    Ok(all)
}

/// Where one zone of that lidar has hit something, see `outrigger_ankle::point`.
#[pyfunction]
fn point(along: f32, across: f32, far: f32) -> Option<[f32; 2]> {
    outrigger_ankle::point(along, across, far)
}

/// The insole of the ankle device, see `outrigger::calf`. Needs the weight in kg, and where the heel pushes, in m in front of the ankle.
#[pyclass]
struct Calf(calf::Calf<{ outrigger_ankle::ROWS }>);

#[pymethods]
impl Calf {
    /// `rows` says where the rows are, in m in front of the ankle, if not where the device has them.
    #[new]
    #[pyo3(signature = (kg, heel, rows=None))]
    fn new(kg: f32, heel: f32, rows: Option<[f32; outrigger_ankle::ROWS]>) -> Self {
        Self(calf::Calf::new(
            rows.unwrap_or_else(|| outrigger_ankle::rows(heel)),
            kg,
        ))
    }

    /// Starts with the `scales` of an earlier walk.
    fn knowing(&mut self, scales: [f32; outrigger_ankle::ROWS]) {
        self.0 = self.0.knowing(scales);
    }

    /// What each row is multiplied with to get a share of the weight. `None` before it knows.
    #[getter]
    fn scales(&self) -> Option<[f32; outrigger_ankle::ROWS]> {
        self.0.scales()
    }

    /// How much of the weight is on the other foot, from its own insole.
    fn hear(&mut self, force: Option<f32>) {
        self.0.hear(force);
    }

    /// Takes what the 12 cells read, row by row from the heel on. Gives the torque of the calf in N·m, the share of the weight on this foot, and how sure it is,
    /// from 0 to 1. `None` if a reading makes no sense.
    fn step(
        &mut self,
        cells: [f32; outrigger_ankle::CELLS],
        seconds: f32,
    ) -> Option<(f32, Option<f32>, f32)> {
        self.0
            .step(
                &outrigger_ankle::row_sums(&cells),
                Elapsed::seconds(seconds),
            )
            .map(|felt| (felt.calf, felt.force, felt.sure))
    }
}

/// The motor of the ankle device in a simulator, see `outrigger::motor`. The board asks for the current that would give the torque on a cold motor of the datasheet.
///
/// `air` is in °C. `strength` is how much torque the real one makes for the same current, compared to the datasheet, `sticks` its friction without a load, in N·m,
/// and `rubs` how much more of it there is for each N·m. `hot` are winding and housing at the start, in °C.
#[pyclass]
struct Motor {
    motor: motor::Motor,
    believed: Build,
    last: Option<motor::Pushed>,
}

#[pymethods]
impl Motor {
    #[new]
    #[pyo3(signature = (air=25.0, strength=1.0, sticks=None, rubs=None, hot=None))]
    fn new(
        air: f64,
        strength: f64,
        sticks: Option<f64>,
        rubs: Option<f64>,
        hot: Option<[f64; 2]>,
    ) -> Self {
        let believed = outrigger_ankle::MOTOR;
        let real = Build {
            constant: believed.constant * strength,
            sticks: sticks.unwrap_or(believed.sticks),
            rubs: rubs.unwrap_or(believed.rubs),
            ..believed
        };
        Self {
            motor: match hot {
                Some([winding, housing]) => motor::Motor::new(real, air).warmed(winding, housing),
                None => motor::Motor::new(real, air),
            },
            believed,
            last: None,
        }
    }

    /// Wants `torque` in N·m while the joint turns at `rate` in rad/s in the same direction, for some s. Gives the torque that the motor makes, and how hard its
    /// gears hold against any motion, in N·m.
    fn step(&mut self, torque: f64, rate: f64, seconds: f64) -> PyResult<(f64, f64)> {
        let pushed = self
            .believed
            .current_for(torque)
            .and_then(|current| self.motor.step(current, rate, Elapsed::seconds(seconds)))
            .ok_or_else(|| PyValueError::new_err("these numbers make no sense for a motor"))?;
        self.last = Some(pushed);
        Ok((pushed.torque, pushed.drag))
    }

    /// The inertia of the rotor as felt at the ankle, in kg·m².
    #[getter]
    fn inertia(&self) -> f64 {
        self.motor.build().inertia()
    }

    /// How warm the winding is, in °C.
    #[getter]
    fn winding(&self) -> f64 {
        self.motor.winding()
    }

    /// How warm the housing is, in °C.
    #[getter]
    fn housing(&self) -> f64 {
        self.motor.housing()
    }

    /// In A.
    #[getter]
    fn current(&self) -> f64 {
        self.last.map_or(0.0, |last| last.current)
    }

    /// How much heat the winding makes, in W.
    #[getter]
    fn loss(&self) -> f64 {
        self.last.map_or(0.0, |last| last.loss)
    }
}

#[pymodule]
fn outrigger_python(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<Fitting>()?;
    module.add_class::<Exo>()?;
    module.add_class::<Reactive>()?;
    module.add_class::<Rolling>()?;
    module.add_class::<Smooth>()?;
    module.add_class::<Calf>()?;
    module.add_class::<Meter>()?;
    module.add_class::<Prefer>()?;
    module.add_class::<Feel>()?;
    module.add_class::<Fit>()?;
    module.add_class::<Motor>()?;
    module.add_function(wrap_pyfunction!(device, module)?)?;
    module.add_function(wrap_pyfunction!(point, module)?)?;
    module.add_function(wrap_pyfunction!(corrections, module)?)
}
