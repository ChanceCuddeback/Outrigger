//! The controllers of `outrigger`, for simulators in Python.
//!
//! An IMU reading is a list of six numbers: how fast it turns around x, y and z in rad/s, and what pushes along them in m/s².

use outrigger::{
    ankle::{Ankle, FindHinge, Hinge},
    assist::{Assist, Follow, Law, Profile, Rest},
    insole::{Amplified, FLOOR_TERMS, FitInsole, Insole, Load},
    limits::Limits,
    shaping::{Shaping, TERMS},
    steps::{Gait, Phase},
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

#[pymodule]
fn outrigger_python(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<Fitting>()?;
    module.add_class::<Exo>()
}
