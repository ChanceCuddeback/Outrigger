//! Finds the numbers of the energy shaping, see [`outrigger::shaping`].
//!
//! The torque is a sum of terms, each times a number. So the difference to what a healthy ankle does is a bowl with one lowest point,
//! also with a price for each term and for each leak. (A convex quadratic program.) Skeg finds that point.

use outrigger::{
    ankle::{Hinge, JointAngle},
    shaping::{TERMS, leaks, terms},
    steps::{Phase, Steps},
};
use skeg_lab_optimal::qp::Qp;
use trimline::{
    nalgebra::{DMatrix, DVector},
    skeg::{Controller, Elapsed},
};

use crate::trial::Trial;

/// The average leg at one moment of the step. Angles as in [`terms`].
#[derive(Clone, Copy, Debug)]
pub struct Moment {
    /// Of the ankle, in rad. Toes down is positive.
    pub ankle: f32,
    /// Of the shank, in rad. Leaning forward is positive.
    pub shank: f32,
    /// How fast the shank leans forward, in rad/s.
    pub turning: f32,
    /// Whether the foot is on the floor, as far as the device can tell.
    pub on_floor: bool,
    /// What the muscles do at the ankle, in N·m for each kg of the person. Toes down is positive.
    pub torque: f32,
}

/// An average step in one task, such as walking uphill.
#[derive(Clone, Debug)]
pub struct Task {
    /// Such as `up`.
    pub name: String,
    /// At times that are spread evenly over the step.
    pub moments: Vec<Moment>,
}

/// What counts in the search.
#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// The price of each number. A high one gives few terms, which often fit new people better.
    pub few: f64,
    /// The price of energy that leaks in through the shank. A high one leaves only springs at the ankle.
    pub leak: f64,
    /// The fastest that the ankle turns, in rad/s. Terms with speed leak more if it is faster.
    pub fastest: f64,
    /// How much more an error counts in the air. The torques there are small, but the toes must not hang down.
    pub air: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            few: 3e-4,
            leak: 1e-2,
            fastest: 8.0,
            air: 2.0,
        }
    }
}

/// The numbers for each term, in N·m for each kg of the person.
#[derive(Clone, Copy, Debug)]
pub struct Found {
    /// While the foot is on the floor.
    pub stance: [f32; TERMS],
    /// While it is in the air.
    pub swing: [f32; TERMS],
}

/// How well a torque fits.
#[derive(Clone, Copy, Debug)]
pub struct Score {
    /// The error in N·m/kg. (RMS)
    pub error: f64,
    /// How much of the ups and downs it explains. 1 is all of it, and 0 is not better than a constant.
    pub r2: f64,
}

/// At so many times of a step, the average is taken.
const TIMES: usize = 50;

/// The average step in a trial, as the device sees it. `None` if there are no whole steps, or if the lab has no torques.
#[must_use]
pub fn average(name: &str, trial: &Trial, hinge: Hinge) -> Option<Task> {
    let (mut angle, mut steps, mut last) = (JointAngle::new(hinge), Steps::new(), None);
    // Angle, shank, turning, on the floor, torque, and how many there are.
    let mut sums = [[0.0_f64; 6]; TIMES];
    let start = trial.moments.first()?.time;
    for moment in &trial.moments {
        let time = Elapsed::seconds(last.map_or(0.0, |last| moment.time - last) as f32);
        let Some(ankle) = angle.step(&[moment.foot, moment.shank], time) else {
            continue;
        };
        last = Some(moment.time);
        let phase = steps.step(&ankle.turning, time)?.phase;
        // Until the angles have settled, they are not what they will be.
        if moment.time < start + 5.0
            || !moment.stride.is_finite()
            || !moment.ankle_torque.is_finite()
        {
            continue;
        }
        let on_floor = matches!(phase, Phase::HeelStrike | Phase::Flat | Phase::HeelOff);
        let row = [
            -ankle.angle,
            -ankle.shank_tilt,
            -ankle.turning[1],
            f32::from(on_floor),
            -moment.ankle_torque,
            1.0,
        ];
        let time = ((moment.stride * TIMES as f32) as usize).min(TIMES - 1);
        for (sum, value) in sums[time].iter_mut().zip(row) {
            *sum += f64::from(value);
        }
    }
    let moments = sums
        .iter()
        .map(|sum| {
            let [ankle, shank, turning, on_floor, torque, count] = *sum;
            let mean = |sum: f64| (sum / count) as f32;
            (count > 0.0).then(|| Moment {
                ankle: mean(ankle),
                shank: mean(shank),
                turning: mean(turning),
                on_floor: mean(on_floor) > 0.5,
                torque: mean(torque),
            })
        })
        .collect::<Option<_>>()?;
    Some(Task {
        name: name.to_owned(),
        moments,
    })
}

/// Where the terms of a moment stand among all numbers. Those of the stance come first.
const fn place(moment: &Moment) -> usize {
    if moment.on_floor { 0 } else { TERMS }
}

/// Finds the numbers that fit all tasks best.
///
/// `None` without tasks, if something is not a number, or if the solver gives up. It does if a leak costs over 1000
/// times more than a number.
#[must_use]
pub fn fit(tasks: &[Task], settings: &Settings) -> Option<Found> {
    let moments: Vec<_> = tasks
        .iter()
        .flat_map(|task| {
            task.moments
                .iter()
                .map(|m| (m, 1.0 / task.moments.len() as f64))
        })
        .collect();
    let sane = |m: &Moment| {
        [m.ankle, m.shank, m.turning, m.torque]
            .iter()
            .all(|x| x.is_finite())
    };
    if moments.is_empty() || !moments.iter().all(|(moment, _)| sane(moment)) {
        return None;
    }
    // Unknown are the numbers, the size of each number, and for each moment the size of two leaks.
    let (numbers, count) = (2 * TERMS, moments.len());
    let (sizes, leaking, moving) = (numbers, 2 * numbers, 2 * numbers + count);
    let all = 2 * numbers + 2 * count;
    let (mut p, mut q) = (DMatrix::<f64>::zeros(all, all), DVector::<f64>::zeros(all));
    // Something is at least as large as its size if it is not larger than that, and neither is its opposite.
    let rows = 2 * numbers + 4 * count;
    let mut g = DMatrix::<f64>::zeros(rows, all);

    for i in 0..numbers {
        // Terms that are alike, such as an angle and its sine, need a little help to be told apart.
        p[(i, i)] += 1e-8;
        q[sizes + i] = settings.few;
        for (row, sign) in [(2 * i, 1.0), (2 * i + 1, -1.0)] {
            g[(row, i)] = sign;
            g[(row, sizes + i)] = -1.0;
        }
    }
    for (j, (moment, share)) in moments.iter().enumerate() {
        let at = place(moment);
        let terms = terms(moment.ankle, moment.shank, moment.turning).map(f64::from);
        let leaks = leaks(moment.ankle, moment.shank).map(f64::from);
        // The last three terms without the speed of the shank.
        let still = outrigger::shaping::terms(moment.ankle, moment.shank, 1.0).map(f64::from);
        let weight = share * if moment.on_floor { 1.0 } else { settings.air };
        for a in 0..TERMS {
            for b in 0..TERMS {
                p[(at + a, at + b)] += 2.0 * weight * terms[a] * terms[b];
            }
            q[at + a] -= 2.0 * weight * terms[a] * f64::from(moment.torque);
            let first = 2 * numbers + 4 * j;
            for (row, sign) in [(first, 1.0), (first + 1, -1.0)] {
                g[(row, at + a)] = sign * leaks[a];
                g[(row + 2, at + a)] = if a >= TERMS - 3 {
                    sign * settings.fastest * still[a]
                } else {
                    0.0
                };
            }
        }
        let first = 2 * numbers + 4 * j;
        for row in [first, first + 1] {
            g[(row, leaking + j)] = -1.0;
            g[(row + 2, moving + j)] = -1.0;
        }
        q[leaking + j] = settings.leak * share;
        q[moving + j] = settings.leak * share;
    }
    let answer = Qp::new(p, q)
        .at_most(g, DVector::zeros(rows))
        .solve()
        .ok()?;
    let read = |at: usize| core::array::from_fn(|i| answer.x[at + i] as f32);
    Some(Found {
        stance: read(0),
        swing: read(TERMS),
    })
}

impl Found {
    fn numbers(&self, moment: &Moment) -> &[f32; TERMS] {
        if moment.on_floor {
            &self.stance
        } else {
            &self.swing
        }
    }

    /// The torque that pushes the toes down, in N·m/kg.
    #[must_use]
    pub fn torque(&self, moment: &Moment) -> f64 {
        let terms = terms(moment.ankle, moment.shank, moment.turning);
        self.numbers(moment)
            .iter()
            .zip(terms)
            .map(|(a, b)| f64::from(a * b))
            .sum()
    }

    /// How well it fits a task.
    #[must_use]
    pub fn score(&self, task: &Task) -> Score {
        let count = task.moments.len() as f64;
        let mean = task
            .moments
            .iter()
            .map(|m| f64::from(m.torque))
            .sum::<f64>()
            / count;
        let (error, spread) = task.moments.iter().fold((0.0, 0.0), |(error, spread), m| {
            let own = f64::from(m.torque);
            (
                error + (self.torque(m) - own).powi(2),
                spread + (own - mean).powi(2),
            )
        });
        Score {
            error: (error / count).sqrt(),
            r2: 1.0 - error / spread,
        }
    }

    /// How much energy leaks in for each rad that the shank turns, in J/kg. The average of its size over a step.
    #[must_use]
    pub fn leak(&self, task: &Task) -> f64 {
        let one = |m: &Moment| {
            let leaks = leaks(m.ankle, m.shank);
            self.numbers(m)
                .iter()
                .zip(leaks)
                .map(|(a, b)| f64::from(a * b))
                .sum::<f64>()
                .abs()
        };
        task.moments.iter().map(one).sum::<f64>() / task.moments.len() as f64
    }
}
