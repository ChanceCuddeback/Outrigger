//! How good [`outrigger`] is on whole trials.

use outrigger::{
    ankle::{FindHinge, Hinge, JointAngle},
    steps::Steps,
};
use trimline::skeg::{Controller, Elapsed};

use crate::{
    score::{Event, Timing, compare, run_feeling},
    trial::Trial,
};

/// An event fits if it is at most this far from that of the lab, in s.
pub const WITHIN: f64 = 0.1;
/// The angle needs some steps to settle. Until then, errors do not count. In s.
const SETTLE: f64 = 10.0;
/// So much walking is enough to find the hinge, in s.
const LEARN: f64 = 20.0;

/// How fast somebody walks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Speed {
    /// Below 0.8 m/s.
    Slow,
    /// From 0.8 to 1.3 m/s.
    Medium,
    /// Above 1.3 m/s.
    Fast,
}

impl Speed {
    /// All of them.
    pub const ALL: [Self; 3] = [Self::Slow, Self::Medium, Self::Fast];

    fn of(speed: f32) -> Option<Self> {
        match speed {
            s if s > 1.3 => Some(Self::Fast),
            s if s >= 0.8 => Some(Self::Medium),
            s if s < 0.8 => Some(Self::Slow),
            _ => None,
        }
    }
}

/// What came out for one trial, or for several.
#[derive(Clone, Copy, Debug, Default)]
pub struct Row {
    strikes: Timing,
    by_speed: [Timing; 3],
    /// The sum of the squared errors of the ankle's angle in rad², and how many there are.
    ankle: (f64, usize),
}

impl Row {
    /// How well heel strikes were found, at one speed or at all.
    #[must_use]
    pub const fn strikes(&self, speed: Option<Speed>) -> Timing {
        match speed {
            Some(speed) => self.by_speed[speed as usize],
            None => self.strikes,
        }
    }

    /// How far the angle of the ankle is off, as RMS in rad. NaN if the lab has no angles.
    ///
    /// In each trial, the average error is taken away first. The lab and the IMUs do not agree on where 0 is.
    #[must_use]
    pub fn ankle_error(&self) -> f64 {
        (self.ankle.0 / self.ankle.1 as f64).sqrt()
    }

    /// Adds another trial.
    pub fn add(&mut self, other: &Self) {
        self.strikes.add(&other.strikes);
        for (mine, its) in self.by_speed.iter_mut().zip(&other.by_speed) {
            mine.add(its);
        }
        self.ankle = (self.ankle.0 + other.ankle.0, self.ankle.1 + other.ankle.1);
    }
}

/// Finds out how the IMUs of a person sit, from the first 20 s of walking in these trials.
///
/// `None` if nobody walks in any of them.
#[must_use]
pub fn learn<'a>(trials: impl IntoIterator<Item = &'a Trial>) -> Option<Hinge> {
    trials.into_iter().find_map(|trial| {
        let mut find = FindHinge::new();
        // If the lab does not know the speed, take what there is.
        let walking = trial
            .moments
            .iter()
            .filter(|moment| moment.speed.is_nan() || moment.speed > 0.3);
        let start = walking.clone().next()?.time;
        for moment in walking.take_while(|moment| moment.time < start + LEARN) {
            find.add(&[moment.foot, moment.shank]);
        }
        find.hinge()
    })
}

/// Runs the ankle's angle and the steps on a trial, one reading after the other, and compares both with the lab.
#[must_use]
pub fn judge(trial: &Trial, hinge: Hinge) -> Row {
    let mut ankle = JointAngle::new(hinge);
    let mut last = None;
    let mut turning = Vec::with_capacity(trial.moments.len());
    let mut errors = Vec::new();
    let start = trial.moments.first().map_or(0.0, |moment| moment.time);
    for moment in &trial.moments {
        let since_last = last.map_or(0.0, |last| moment.time - last);
        let Some(now) = ankle.step(
            &[moment.foot, moment.shank],
            Elapsed::seconds(since_last as f32),
        ) else {
            continue;
        };
        last = Some(moment.time);
        turning.push((moment.time, now.turning, moment.foot.accel));
        if moment.ankle.is_finite() && moment.time > start + SETTLE {
            errors.push(f64::from(now.angle - moment.ankle));
        }
    }
    let mean = errors.iter().sum::<f64>() / errors.len().max(1) as f64;
    let squares = errors.iter().map(|error| (error - mean).powi(2)).sum();

    // What the lab saw at a time. It does not watch all the time, so what is found in between is not wrong.
    let nearest = |at: f64| {
        let after = trial.moments.partition_point(|moment| moment.time < at);
        trial.moments.get(after).or_else(|| trial.moments.last())
    };
    let found: Vec<Event> = run_feeling(&mut Steps::new(), turning)
        .strikes
        .into_iter()
        .filter(|event| nearest(event.at).is_some_and(|moment| moment.stride.is_finite()))
        .collect();
    let at_speed = |speed| {
        let fits = |at: f64| nearest(at).and_then(|moment| Speed::of(moment.speed)) == Some(speed);
        let lab: Vec<_> = trial
            .heel_strikes
            .iter()
            .copied()
            .filter(|at| fits(*at))
            .collect();
        let found: Vec<_> = found
            .iter()
            .copied()
            .filter(|event| fits(event.at))
            .collect();
        compare(&lab, &found, WITHIN)
    };
    Row {
        strikes: compare(&trial.heel_strikes, &found, WITHIN),
        by_speed: Speed::ALL.map(at_speed),
        ankle: (squares, errors.len()),
    }
}
