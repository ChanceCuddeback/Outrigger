//! One recorded trial of one person.

use std::path::{Path, PathBuf};

use trimline::{imu::Imu, nalgebra::Vector3};

/// What the IMUs and the lab measured at the same time.
///
/// The lab does not have everything for every moment. NaN stands for what is missing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Moment {
    /// Since the lab started to record, in s.
    pub time: f64,
    /// The IMU on the foot.
    pub foot: Imu<f32>,
    /// The IMU on the shank.
    pub shank: Imu<f32>,
    /// Angle of the ankle in rad, from cameras. Toes up is positive.
    pub ankle: f32,
    /// Torque of the ankle as the dataset has it.
    pub ankle_torque: f32,
    /// The time since the last heel strike as a share of the stride, from 0 to 1.
    pub stride: f32,
    /// How fast the person walks, in m/s.
    pub speed: f32,
    /// What the force sensors of an insole read, from heel to toes, in any unit. `None` without an insole.
    pub insole: Option<[f32; CELLS]>,
}

/// How many force sensors an insole has here. As many as that of Robert Gregg's lab.
pub const CELLS: usize = 8;

/// A recording of a few seconds to several minutes.
#[derive(Clone, Debug)]
pub struct Trial {
    /// Such as `AB06/treadmill/treadmill_01_01`.
    pub name: String,
    /// In order.
    pub moments: Vec<Moment>,
    /// When the foot with the IMU touched the floor, according to the lab, in s.
    pub heel_strikes: Vec<f64>,
    /// When it left the floor, in s.
    pub toe_offs: Vec<f64>,
    /// When it touched a force plate, in s. Only for steps on one, and empty on the treadmill.
    pub contacts: Vec<f64>,
    /// What the person does from when on, in s, in the words of the lab, such as `walk` or `stairdescent`. Empty if it does not say.
    pub doing: Vec<(f64, String)>,
    /// How far in front of the ankle each force sensor of the insole is, in m. `None` without an insole.
    pub insole_places: Option<[f32; CELLS]>,
}

/// A touch of a plate and a heel strike within this, in s, are the same step. The other foot lands about half a second later.
const SAME_STEP: f64 = 0.3;

/// Why a file is not a trial.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum TrialError {
    /// The file cannot be read.
    #[error("{}: {source}", file.display())]
    File {
        /// Which one.
        file: PathBuf,
        /// What the system says.
        source: std::io::Error,
    },
    /// A column is not there.
    #[error("{name} has no column {column}")]
    Missing {
        /// The trial.
        name: String,
        /// What it needs.
        column: &'static str,
    },
    /// Something in a line makes no sense.
    #[error("{name}, line {line}: {problem}")]
    Line {
        /// The trial.
        name: String,
        /// Counted from 1, with the header.
        line: usize,
        /// What is wrong.
        problem: String,
    },
}

const COLUMNS: [&str; 18] = [
    "time",
    "foot_gyro_x",
    "foot_gyro_y",
    "foot_gyro_z",
    "foot_accel_x",
    "foot_accel_y",
    "foot_accel_z",
    "shank_gyro_x",
    "shank_gyro_y",
    "shank_gyro_z",
    "shank_accel_x",
    "shank_accel_y",
    "shank_accel_z",
    "ankle",
    "ankle_torque",
    "speed",
    "stride",
    "since_toe_off",
];

impl Trial {
    /// Reads a file of `tools/prepare.py`. Its name is that of the last three parts of the path.
    pub fn read(path: &Path) -> Result<Self, TrialError> {
        let text = std::fs::read_to_string(path).map_err(|source| TrialError::File {
            file: path.to_owned(),
            source,
        })?;
        let stem = path.with_extension("");
        let mut parts: Vec<_> = stem
            .iter()
            .rev()
            .take(3)
            .map(|part| part.to_string_lossy())
            .collect();
        parts.reverse();
        Self::parse(&parts.join("/"), &text)
    }

    /// Reads the content of such a file. `name` is for messages and tables.
    pub fn parse(name: &str, text: &str) -> Result<Self, TrialError> {
        let mut lines = text.lines();
        let header: Vec<_> = lines
            .next()
            .unwrap_or("")
            .split(',')
            .map(str::trim)
            .collect();
        let mut places = [0; COLUMNS.len()];
        for (place, column) in places.iter_mut().zip(COLUMNS) {
            *place = header
                .iter()
                .position(|name| *name == column)
                .ok_or_else(|| TrialError::Missing {
                    name: name.to_owned(),
                    column,
                })?;
        }

        // Such as `insole_-40mm`, or none of them.
        let mut cells: Vec<(usize, f32)> = header
            .iter()
            .enumerate()
            .filter_map(|(i, name)| {
                Some((
                    i,
                    name.strip_prefix("insole_")?
                        .strip_suffix("mm")?
                        .parse::<f32>()
                        .ok()?
                        / 1000.0,
                ))
            })
            .collect();
        cells.sort_by(|a, b| a.1.total_cmp(&b.1));
        let cells: Option<[(usize, f32); CELLS]> = cells.try_into().ok();

        let contact = header.iter().position(|name| *name == "contact");
        let words = header.iter().position(|name| *name == "doing");

        let mut trial = Self {
            name: name.to_owned(),
            moments: Vec::new(),
            heel_strikes: Vec::new(),
            toe_offs: Vec::new(),
            contacts: Vec::new(),
            doing: Vec::new(),
            insole_places: cells.map(|cells| cells.map(|(_, place)| place)),
        };
        let mut last = [f64::NAN; COLUMNS.len()];
        for (i, line) in lines.enumerate() {
            let bad = |problem| TrialError::Line {
                name: name.to_owned(),
                line: i + 2,
                problem,
            };
            let row: Vec<_> = line.split(',').map(str::trim).collect();
            let mut now = [0.0; COLUMNS.len()];
            for ((value, place), column) in now.iter_mut().zip(places).zip(COLUMNS) {
                let cell = row
                    .get(place)
                    .ok_or_else(|| bad(format!("nothing in {column}")))?;
                *value = cell
                    .parse()
                    .map_err(|_| bad(format!("`{cell}` in {column} is not a number")))?;
            }
            let forward = trial.moments.is_empty() || now[0] > last[0];
            if !(now[0].is_finite() && forward) {
                return Err(bad("the time does not go forward".to_owned()));
            }

            let part = |first| {
                let axes = |first: usize| Vector3::from_fn(|i, _| now[first + i] as f32);
                Imu {
                    gyro: axes(first),
                    accel: axes(first + 3),
                }
            };
            trial.moments.push(Moment {
                time: now[0],
                foot: part(1),
                shank: part(7),
                ankle: now[13] as f32,
                ankle_torque: now[14] as f32,
                stride: now[16] as f32,
                speed: now[15] as f32,
                insole: cells.map(|cells| {
                    cells.map(|(at, _)| {
                        row.get(at)
                            .and_then(|cell| cell.parse().ok())
                            .unwrap_or(f32::NAN)
                    })
                }),
            });
            if contact.and_then(|at| row.get(at)) == Some(&"1") {
                trial.contacts.push(now[0]);
            }
            if let Some(word) = words.and_then(|at| row.get(at))
                && trial.doing.last().is_none_or(|(_, last)| last != word)
            {
                trial.doing.push((now[0], (*word).to_owned()));
            }
            // Both phases go from 0 to 1 and start anew at the event. With NaN, nothing is smaller.
            let anew = |phase: usize| now[phase] < last[phase] - 0.5;
            if anew(16) {
                trial.heel_strikes.push(now[0]);
            }
            if anew(17) {
                trial.toe_offs.push(now[0]);
            }
            last = now;
        }
        Ok(trial)
    }

    /// When the foot landed, in s, and the steps for which nobody knows.
    ///
    /// That is when it touched a force plate. Where there is none, it is the heel strike of the lab, which is within about 15 ms of that. But down
    /// stairs, the toes land first, and the lab means the heel, about 0.16 s later. So there, a step without a plate is not known.
    #[must_use]
    pub fn landings(&self) -> (Vec<f64>, Vec<f64>) {
        let (mut known, mut unclear) = (Vec::new(), Vec::new());
        for strike in &self.heel_strikes {
            let plate = self
                .contacts
                .iter()
                .min_by(|a, b| (*a - strike).abs().total_cmp(&(*b - strike).abs()))
                .filter(|contact| (*contact - strike).abs() < SAME_STEP);
            if let Some(contact) = plate {
                known.push(*contact);
            } else if self.doing_at(*strike).contains("stairdescent") {
                unclear.push(*strike);
            } else {
                known.push(*strike);
            }
        }
        (known, unclear)
    }

    /// What the person does at this time, in s. Empty if the lab does not say.
    #[must_use]
    pub fn doing_at(&self, time: f64) -> &str {
        let next = self.doing.partition_point(|(from, _)| *from <= time);
        next.checked_sub(1)
            .map_or("", |index| self.doing[index].1.as_str())
    }
}
