//! How well what was found fits what the lab measured.

use outrigger::steps::{Phase, Steps};
use trimline::{
    nalgebra::Vector3,
    skeg::{Controller, Elapsed},
};

/// Something that happened, such as a heel strike.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Event {
    /// When it was, as far as [`Steps`] can tell, in s.
    pub at: f64,
    /// When [`Steps`] said so, in s. A device cannot react earlier.
    pub noticed: f64,
}

/// All events of a trial.
#[derive(Clone, Debug, Default)]
pub struct Found {
    /// When the heel touched the floor.
    pub strikes: Vec<Event>,
    /// When the toes left it.
    pub toe_offs: Vec<Event>,
}

/// Lets `steps` watch readings: the time in s, and how fast foot and shank turn in rad/s. It does not [feel](Steps::feel) landings.
pub fn run(steps: &mut Steps, readings: impl IntoIterator<Item = (f64, [f32; 2])>) -> Found {
    watch(
        steps,
        readings
            .into_iter()
            .map(|(time, rates)| (time, rates, None)),
    )
}

/// The same, and it feels landings. The last part of a reading is what the accelerometer of the foot reads, in m/s².
pub fn run_feeling(
    steps: &mut Steps,
    readings: impl IntoIterator<Item = (f64, [f32; 2], Vector3<f32>)>,
) -> Found {
    watch(
        steps,
        readings
            .into_iter()
            .map(|(time, rates, accel)| (time, rates, Some(accel))),
    )
}

fn watch(
    steps: &mut Steps,
    readings: impl Iterator<Item = (f64, [f32; 2], Option<Vector3<f32>>)>,
) -> Found {
    let mut found = Found::default();
    let (mut last, mut phase) = (None, Phase::Unknown);
    for (time, rates, accel) in readings {
        // Counted from the last reading that made sense, so that a gap is seen as one.
        let since_last = last.map_or(0.0, |last| time - last);
        let since_last = Elapsed::seconds(since_last as f32);
        if let Some(accel) = accel {
            steps.feel(&accel, since_last);
        }
        let Some(gait) = steps.step(&rates, since_last) else {
            continue;
        };
        last = Some(time);
        if gait.phase == phase {
            continue;
        }
        if gait.phase == Phase::HeelStrike {
            let ago = f64::from(gait.since_strike.unwrap_or(0.0));
            found.strikes.push(Event {
                at: time - ago,
                noticed: time,
            });
        } else if gait.phase == Phase::Swing && phase == Phase::HeelOff {
            found.toe_offs.push(Event {
                at: time,
                noticed: time,
            });
        }
        phase = gait.phase;
    }
    found
}

/// How well events fit. Times are in s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Timing {
    /// How many the lab saw.
    pub lab: usize,
    /// How many of these were found.
    pub found: usize,
    /// How many were found that the lab did not see.
    pub made_up: usize,
    /// How far the found ones are off on average, no matter in which direction.
    pub mean_error: f64,
    /// The same with the direction. Positive if they are too late.
    pub bias: f64,
    /// How long after the lab's event it is noticed, on average.
    pub late: f64,
}

/// Which event of the lab belongs to which one that was found, as their places in both lists. Each is used only once, and the closest ones first.
#[must_use]
pub fn pairs(lab: &[f64], found: &[Event], within: f64) -> Vec<(usize, usize)> {
    let mut near = Vec::new();
    for (i, at) in lab.iter().enumerate() {
        for (j, event) in found.iter().enumerate() {
            if (event.at - at).abs() <= within {
                near.push(((event.at - at).abs(), i, j));
            }
        }
    }
    near.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut lab_used, mut found_used) = (vec![false; lab.len()], vec![false; found.len()]);
    near.into_iter()
        .filter_map(|(_, i, j)| {
            let free = !lab_used[i] && !found_used[j];
            if free {
                (lab_used[i], found_used[j]) = (true, true);
            }
            free.then_some((i, j))
        })
        .collect()
}

/// Compares with the lab. An event fits if it is not further away than `within`, in s.
///
/// Both have to be in order. What is found before the first event of the lab, or after its last one, does not count.
#[must_use]
pub fn compare(lab: &[f64], found: &[Event], within: f64) -> Timing {
    let mut found_used = vec![false; found.len()];
    let mut timing = Timing {
        lab: lab.len(),
        ..Timing::default()
    };
    for (i, j) in pairs(lab, found, within) {
        found_used[j] = true;
        let error = found[j].at - lab[i];
        timing.found += 1;
        timing.mean_error += error.abs();
        timing.bias += error;
        timing.late += found[j].noticed - lab[i];
    }
    let count = timing.found.max(1) as f64;
    for sum in [&mut timing.mean_error, &mut timing.bias, &mut timing.late] {
        *sum /= count;
    }
    if let (Some(first), Some(last)) = (lab.first(), lab.last()) {
        let watched = |event: &Event| event.at >= first - within && event.at <= last + within;
        timing.made_up = found
            .iter()
            .zip(&found_used)
            .filter(|(event, used)| !**used && watched(event))
            .count();
    }
    timing
}

impl Timing {
    /// Counts the events of another trial as well.
    pub fn add(&mut self, other: &Self) {
        let (a, b) = (self.found as f64, other.found as f64);
        let mean = |mine: f64, its: f64| (mine * a + its * b) / (a + b).max(1.0);
        self.mean_error = mean(self.mean_error, other.mean_error);
        self.bias = mean(self.bias, other.bias);
        self.late = mean(self.late, other.late);
        self.lab += other.lab;
        self.found += other.found;
        self.made_up += other.made_up;
    }
}
