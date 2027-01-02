//! The same as [`judge`](crate::judge), but sorted by what the person does, such as walking, standing or going down stairs.

use std::collections::BTreeMap;

use outrigger::{
    ankle::{Hinge, JointAngle},
    need::Need,
    steps::Steps,
};
use trimline::skeg::{Controller, Elapsed};

use crate::{
    judge::WITHIN,
    score::{pairs, run_feeling},
    trial::Trial,
};

/// The leg swings forward if the shank turns faster than this, in rad/s, and surely from the second one on. As in [`outrigger::smooth`].
const SWINGS: [f32; 2] = [2.0, 4.0];

/// So close to a step without a known landing, in s, nobody can say if a landing is made up.
const UNCLEAR: f64 = 0.35;

/// What came out while the person did one thing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Outcome {
    /// For how long, in s.
    pub seconds: f64,
    /// How many landings the lab saw, see [`Trial::landings`].
    pub lab: usize,
    /// How many of them were found within [`WITHIN`].
    pub found: usize,
    /// How many were found that are not there. Also counts while somebody stands and the lab sees no steps at all.
    pub made_up: usize,
    /// How much of the lift the person got at most, from 0 to 1, as [`Need`] has it. Healthy people should get nothing.
    pub lift: f32,
    /// The angle of the ankle while the leg swings, in rad, summed up over the time in which it does, in s.
    swing: [f64; 2],
}

impl Outcome {
    /// The angle of the ankle while the leg swings forward, on average, in rad. NaN if it never does.
    #[must_use]
    pub fn swing_angle(&self) -> f64 {
        self.swing[0] / self.swing[1]
    }

    /// Adds what came out of another trial.
    pub fn add(&mut self, other: &Self) {
        self.seconds += other.seconds;
        self.lab += other.lab;
        self.found += other.found;
        self.made_up += other.made_up;
        self.lift = self.lift.max(other.lift);
        for (mine, its) in self.swing.iter_mut().zip(other.swing) {
            *mine += its;
        }
    }
}

/// Runs the steps and the need for a lift on a trial, sorted by what the lab says the person does.
///
/// The steps only see the IMUs. The need sees the ankle's angle from the cameras, because on the device that comes from the encoder. There is no
/// distance sensor in the recordings, so unlike on the device, the leg swings if the shank turns forward fast, and nothing else.
#[must_use]
pub fn by_doing(trial: &Trial, hinge: Hinge, need: &Need) -> BTreeMap<String, Outcome> {
    let mut results: BTreeMap<String, Outcome> = BTreeMap::new();
    let mut ankle = JointAngle::new(hinge);
    let mut needed = need.start();
    let mut turning = Vec::with_capacity(trial.moments.len());
    let mut last = None;
    for moment in &trial.moments {
        let seconds = last.map_or(0.0, |last| moment.time - last);
        let Some(now) = ankle.step(
            &[moment.foot, moment.shank],
            Elapsed::seconds(seconds as f32),
        ) else {
            continue;
        };
        last = Some(moment.time);
        turning.push((moment.time, now.turning, moment.foot.accel));

        let [from, to] = SWINGS;
        let x = ((now.turning[1] - from) / (to - from)).clamp(0.0, 1.0);
        let swings = x * x * (3.0 - 2.0 * x);
        needed = need.step(needed, moment.ankle, swings, seconds as f32);
        let result = results
            .entry(trial.doing_at(moment.time).to_owned())
            .or_default();
        result.seconds += seconds;
        result.lift = result.lift.max(needed.share);
        if moment.ankle.is_finite() {
            let time = f64::from(swings) * seconds;
            result.swing[0] += f64::from(moment.ankle) * time;
            result.swing[1] += time;
        }
    }

    let found = run_feeling(&mut Steps::new(), turning).strikes;
    let (landings, unclear) = trial.landings();
    let pairs = pairs(&landings, &found, WITHIN);
    let mut count = |time, add: fn(&mut Outcome)| {
        add(results.entry(trial.doing_at(time).to_owned()).or_default());
    };
    for landing in &landings {
        count(*landing, |outcome| outcome.lab += 1);
    }
    for (lab, _) in &pairs {
        count(landings[*lab], |outcome| outcome.found += 1);
    }
    for (place, event) in found.iter().enumerate() {
        let unclear = unclear.iter().any(|at| (at - event.at).abs() < UNCLEAR);
        if !unclear && pairs.iter().all(|(_, used)| *used != place) {
            count(event.at, |outcome| outcome.made_up += 1);
        }
    }
    results
}
