//! Finds the numbers of the energy shaping, see [`outrigger::shaping`].
//!
//! The torque is a sum of terms, each times a number. So the difference to what a healthy ankle does is a bowl with one lowest point,
//! also with a price for each term and for each leak. (A convex quadratic program.) Skeg finds that point.

use outrigger::{
    ankle::{Hinge, JointAngle},
    insole::{FLOOR_TERMS, FitInsole, Insole, Load, floor_terms},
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
    /// How the floor pushes, if there was an insole.
    pub load: Option<Load>,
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
    /// The price of torque that comes from the push of the floor, because it can feed itself. It only counts with an insole.
    pub floor: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            few: 3e-4,
            leak: 1e-2,
            fastest: 8.0,
            air: 2.0,
            floor: 1e-2,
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
    /// What goes with the force of the floor, see [`Amplified::force`](outrigger::insole::Amplified::force). 0 without an insole.
    pub force: [f32; FLOOR_TERMS],
    /// The same for its moment.
    pub moment: [f32; FLOOR_TERMS],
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
const TIMES: usize = 25;

/// The average step in a trial, as the device sees it. `None` if there are no whole steps, or if the lab has no torques.
///
/// `scale` is that of the insole, see [`weigh`]. Without it, the task has no loads, and the IMUs say when the foot is on the floor.
#[must_use]
pub fn average(name: &str, trial: &Trial, hinge: Hinge, scale: Option<f32>) -> Option<Task> {
    let (mut angle, mut steps, mut last) = (JointAngle::new(hinge), Steps::new(), None);
    let mut insole = scale
        .zip(trial.insole_places)
        .map(|(scale, places)| Insole::new(places, scale));
    // Angle, shank, turning, on the floor, torque, force, moment, and how many there are.
    let mut sums = [[0.0_f64; 8]; TIMES];
    let start = trial.moments.first()?.time;
    for moment in &trial.moments {
        let time = Elapsed::seconds(last.map_or(0.0, |last| moment.time - last) as f32);
        let Some(ankle) = angle.step(&[moment.foot, moment.shank], time) else {
            continue;
        };
        last = Some(moment.time);
        let phase = steps.step(&ankle.turning, time)?.phase;
        let load = match &mut insole {
            None => None,
            Some(insole) => {
                // A reading that makes no sense is left out.
                let Some(load) = moment
                    .insole
                    .and_then(|readings| insole.step(&readings, time))
                else {
                    continue;
                };
                Some(load)
            }
        };
        // Until the angles have settled, they are not what they will be.
        if moment.time < start + 5.0
            || !moment.stride.is_finite()
            || !moment.ankle_torque.is_finite()
        {
            continue;
        }
        let on_floor = load.map_or(
            matches!(phase, Phase::HeelStrike | Phase::Flat | Phase::HeelOff),
            |load| load.force > 0.0,
        );
        let (force, moment_) =
            load.map_or((0.0, 0.0), |load| (load.force, load.force * load.center));
        let row = [
            -ankle.angle,
            -ankle.shank_tilt,
            -ankle.turning[1],
            f32::from(on_floor),
            -moment.ankle_torque,
            force,
            moment_,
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
            let [
                ankle,
                shank,
                turning,
                on_floor,
                torque,
                force,
                moment,
                count,
            ] = *sum;
            let mean = |sum: f64| (sum / count) as f32;
            let load = Load {
                force: mean(force),
                center: if force > 0.0 {
                    (moment / force) as f32
                } else {
                    0.0
                },
            };
            (count > 0.0).then(|| Moment {
                ankle: mean(ankle),
                shank: mean(shank),
                turning: mean(turning),
                on_floor: mean(on_floor) > 0.5,
                torque: mean(torque),
                load: insole.is_some().then_some(load),
            })
        })
        .collect::<Option<_>>()?;
    Some(Task {
        name: name.to_owned(),
        moments,
    })
}

/// The scale of the insole in these trials, from the first one with an insole in which somebody walks.
#[must_use]
pub fn weigh<'a>(trials: impl IntoIterator<Item = &'a Trial>) -> Option<f32> {
    trials.into_iter().find_map(|trial| {
        let mut fit = FitInsole::new();
        for pair in trial.moments.windows(2) {
            // Whole steps only. Before the first and after the last one, the lab does not know where in the step it is.
            if let (Some(readings), true) = (&pair[1].insole, pair[1].stride.is_finite()) {
                fit.add(readings, (pair[1].time - pair[0].time) as f32);
            }
        }
        fit.scale()
    })
}

/// How hard the floor pushes at most, in N/kg, and how far in front of the ankle, in m. For the worst that can happen.
const HARDEST: (f64, f64) = (12.0, 0.2);

/// What each number is multiplied with at a moment, in this order: stance, swing, force, moment.
fn row(moment: &Moment) -> Vec<f64> {
    let terms = terms(moment.ankle, moment.shank, moment.turning);
    let floor = floor_terms(moment.ankle, moment.shank);
    let mut row = vec![0.0; 2 * TERMS];
    let at = if moment.on_floor { 0 } else { TERMS };
    for (place, term) in row[at..].iter_mut().zip(terms) {
        *place = f64::from(term);
    }
    if let Some(load) = moment.load {
        row.extend(floor.map(|term| f64::from(term * load.force)));
        row.extend(floor.map(|term| f64::from(term * load.force * load.center)));
    }
    row
}

/// What costs something besides errors at a moment: rows as in [`row`], and the price of the size of each.
fn priced(moment: &Moment, settings: &Settings) -> Vec<(Vec<f64>, f64)> {
    let length = row(moment).len();
    let at = if moment.on_floor { 0 } else { TERMS };
    let place = |at: usize, values: &[f64]| {
        let mut row = vec![0.0; length];
        row[at..at + values.len()].copy_from_slice(values);
        row
    };
    let leaks = leaks(moment.ankle, moment.shank).map(f64::from);
    // The last three terms, with the speed of the ankle instead of that of the shank.
    let mut moving =
        terms(moment.ankle, moment.shank, 1.0).map(|term| f64::from(term) * settings.fastest);
    moving[..TERMS - 3].fill(0.0);
    let mut rows = vec![
        (place(at, &leaks), settings.leak),
        (place(at, &moving), settings.leak),
    ];
    if moment.load.is_some() {
        let floor = floor_terms(moment.ankle, moment.shank).map(f64::from);
        let (force, center) = HARDEST;
        rows.push((
            place(2 * TERMS, &floor.map(|term| term * force)),
            settings.floor,
        ));
        rows.push((
            place(
                2 * TERMS + FLOOR_TERMS,
                &floor.map(|term| term * force * center),
            ),
            settings.floor,
        ));
    }
    rows
}

/// Finds the numbers that fit all tasks best.
///
/// `None` without tasks, if something is not a number, if only some moments have a load, or if the solver gives up. It does if a leak
/// costs over 1000 times more than a number.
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
    let numbers = row(moments.first()?.0).len();
    let sane = |m: &Moment| {
        row(m).len() == numbers && row(m).iter().all(|x| x.is_finite()) && m.torque.is_finite()
    };
    if !moments.iter().all(|(moment, _)| sane(moment)) {
        return None;
    }
    // Everything whose size has a price: each number, and what is priced at each moment.
    let mut sizes: Vec<(Vec<f64>, f64)> = (0..numbers)
        .map(|i| {
            let mut row = vec![0.0; numbers];
            row[i] = 1.0;
            (row, settings.few)
        })
        .collect();
    for (moment, share) in &moments {
        sizes.extend(
            priced(moment, settings)
                .into_iter()
                .map(|(row, price)| (row, price * share)),
        );
    }

    // Unknown are the numbers, and then these sizes.
    let all = numbers + sizes.len();
    let (mut p, mut q) = (DMatrix::<f64>::zeros(all, all), DVector::<f64>::zeros(all));
    for i in 0..numbers {
        // Terms that are alike, such as an angle and its sine, need a little help to be told apart.
        p[(i, i)] += 1e-8;
    }
    for (moment, share) in &moments {
        let row = row(moment);
        let weight = 2.0 * share * if moment.on_floor { 1.0 } else { settings.air };
        for a in 0..numbers {
            for b in 0..numbers {
                p[(a, b)] += weight * row[a] * row[b];
            }
            q[a] -= weight * row[a] * f64::from(moment.torque);
        }
    }
    // Something is at least as large as its size if it is not larger than that, and neither is its opposite.
    let mut g = DMatrix::<f64>::zeros(2 * sizes.len(), all);
    for (i, (row, price)) in sizes.iter().enumerate() {
        q[numbers + i] = *price;
        for (line, sign) in [(2 * i, 1.0), (2 * i + 1, -1.0)] {
            for (j, value) in row.iter().enumerate() {
                g[(line, j)] = sign * value;
            }
            g[(line, numbers + i)] = -1.0;
        }
    }
    let answer = Qp::new(p, q)
        .at_most(g, DVector::zeros(2 * sizes.len()))
        .solve()
        .ok()?;
    let read = |at: usize| {
        if at < numbers {
            answer.x[at] as f32
        } else {
            0.0
        }
    };
    Some(Found {
        stance: core::array::from_fn(read),
        swing: core::array::from_fn(|i| read(TERMS + i)),
        force: core::array::from_fn(|i| read(2 * TERMS + i)),
        moment: core::array::from_fn(|i| read(2 * TERMS + FLOOR_TERMS + i)),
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
        let numbers = [&self.stance[..], &self.swing, &self.force, &self.moment].concat();
        row(moment)
            .iter()
            .zip(numbers)
            .map(|(term, number)| term * f64::from(number))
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
