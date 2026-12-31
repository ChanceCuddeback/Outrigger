//! The search for the numbers of the energy shaping.

use outrigger::{
    insole::Load,
    shaping::{SPRINGS, TERMS, terms},
};
use recordings::{
    made_up::Dice,
    shape::{Moment, Settings, Task, fit},
};

/// A task in which the ankle's torque really is a sum of the terms. `slope` leans the shank.
fn task(name: &str, slope: f32, stance: &[f32; TERMS], swing: &[f32; TERMS]) -> Task {
    let moments = (0..50)
        .map(|i| {
            let phase = i as f32 / 50.0;
            let turn = phase * std::f32::consts::TAU;
            let (ankle, shank) = (0.25 * (turn * 2.0).sin(), 0.5 * turn.cos() + slope);
            let turning = -3.0 * turn.sin();
            let on_floor = phase < 0.6;
            let numbers = if on_floor { stance } else { swing };
            let torque = numbers
                .iter()
                .zip(terms(ankle, shank, turning))
                .map(|(a, b)| a * b)
                .sum();
            Moment {
                ankle,
                shank,
                turning,
                on_floor,
                torque,
                load: None,
            }
        })
        .collect();
    Task {
        name: name.into(),
        moments,
    }
}

fn known() -> [[f32; TERMS]; 2] {
    let (mut stance, mut swing) = ([0.0; TERMS], [0.0; TERMS]);
    (stance[0], stance[SPRINGS], stance[SPRINGS + 1]) = (-2.0, 0.4, 1.5);
    swing[SPRINGS] = -0.05;
    [stance, swing]
}

const LOOSE: Settings = Settings {
    few: 1e-6,
    leak: 0.0,
    fastest: 5.0,
    air: 1.0,
    floor: 0.0,
};

#[test]
fn finds_a_torque_that_fits_exactly() {
    let [stance, swing] = known();
    let tasks = [
        task("level", 0.0, &stance, &swing),
        task("up", 0.1, &stance, &swing),
    ];
    let found = fit(&tasks, &LOOSE).unwrap();
    for task in &tasks {
        let score = found.score(task);
        assert!(score.error < 0.01 && score.r2 > 0.999, "{score:?}");
    }
    // And for a slope that it has never seen.
    let score = found.score(&task("down", -0.1, &stance, &swing));
    assert!(score.error < 0.02, "{score:?}");
}

#[test]
fn fewer_terms_if_each_one_costs() {
    let [stance, swing] = known();
    let mut dice = Dice(4);
    let mut tasks = [
        task("level", 0.0, &stance, &swing),
        task("up", 0.1, &stance, &swing),
    ];
    for moment in tasks.iter_mut().flat_map(|task| &mut task.moments) {
        moment.torque += 0.02 * dice.noise() as f32;
    }
    let used = |few| {
        let found = fit(&tasks, &Settings { few, ..LOOSE }).unwrap();
        found
            .stance
            .iter()
            .chain(&found.swing)
            .filter(|number| number.abs() > 1e-3)
            .count()
    };
    let (many, some) = (used(1e-7), used(1e-3));
    assert!(some < many && some < 14, "{many} and {some}");
}

#[test]
fn a_price_on_leaks_makes_them_smaller() {
    let [stance, swing] = known();
    let tasks = [task("level", 0.0, &stance, &swing)];
    let settings = Settings { few: 1e-3, ..LOOSE };
    let free = fit(&tasks, &settings).unwrap();
    let mut last = (free.leak(&tasks[0]), free.score(&tasks[0]).error);
    assert!(last.0 > 0.01, "{last:?}");
    for leak in [0.01, 0.1, 3.0] {
        let found = fit(&tasks, &Settings { leak, ..settings })
            .unwrap_or_else(|| panic!("nothing for {leak}"));
        let now = (found.leak(&tasks[0]), found.score(&tasks[0]).error);
        assert!(
            now.0 <= last.0 + 1e-6 && now.1 >= last.1 - 2e-3,
            "{last:?} then {now:?}"
        );
        last = now;
    }
    // In the end, only what cannot leak is left.
    assert!(last.0 < 0.01, "{last:?}");
}

#[test]
fn nothing_to_learn_from_is_an_error() {
    assert!(fit(&[], &LOOSE).is_none());
    let [stance, swing] = known();
    let mut broken = task("level", 0.0, &stance, &swing);
    broken.moments[3].torque = f32::NAN;
    assert!(fit(&[broken], &LOOSE).is_none());
}

/// The same with an insole. The calf holds a part of what the floor does, and this part cannot be seen in the angles.
fn with_insole(name: &str, slope: f32, harder: f32) -> Task {
    let [stance, swing] = known();
    let mut task = task(name, slope, &stance, &swing);
    for (i, moment) in task.moments.iter_mut().enumerate() {
        let on = if moment.on_floor {
            (i as f32 / 30.0 * std::f32::consts::PI).sin().max(0.05)
        } else {
            0.0
        };
        let load = Load {
            force: 10.0 * harder * on,
            center: if moment.on_floor {
                0.005 * i as f32
            } else {
                0.0
            },
        };
        moment.torque = 0.7 * load.force * load.center;
        moment.load = Some(load);
    }
    task
}

#[test]
fn an_insole_shows_what_angles_cannot() {
    let tasks = [
        with_insole("level", 0.0, 1.0),
        with_insole("stairs", 0.0, 1.5),
    ];
    let without = tasks.clone().map(|mut task| {
        task.moments
            .iter_mut()
            .for_each(|moment| moment.load = None);
        task
    });
    let (blind, seeing) = (fit(&without, &LOOSE).unwrap(), fit(&tasks, &LOOSE).unwrap());
    // Both tasks have the same angles, but not the same torque.
    assert!(
        blind.score(&without[1]).error > 0.05,
        "{:?}",
        blind.score(&without[1])
    );
    assert!(
        seeing.score(&tasks[1]).error < 0.01,
        "{:?}",
        seeing.score(&tasks[1])
    );
    // With a price for each number, it finds the simple answer, 0.7 of the floor's moment. That holds on a new slope, too.
    let simple = fit(&tasks, &Settings { few: 1e-3, ..LOOSE }).unwrap();
    let new = with_insole("up", 0.1, 1.2);
    assert!(simple.score(&new).r2 > 0.9, "{:?}", simple.score(&new));
}

#[test]
fn a_price_on_the_floor_makes_it_count_for_less() {
    let tasks = [with_insole("level", 0.0, 1.0)];
    let part = |floor| {
        let found = fit(
            &tasks,
            &Settings {
                few: 1e-4,
                floor,
                ..LOOSE
            },
        )
        .unwrap();
        found
            .moment
            .iter()
            .chain(&found.force)
            .map(|number| number.abs())
            .sum::<f32>()
    };
    let (free, dear) = (part(0.0), part(0.05));
    assert!(dear < 0.8 * free, "{free} and {dear}");
}

#[test]
fn some_moments_without_a_load_are_an_error() {
    let mut task = with_insole("level", 0.0, 1.0);
    task.moments[7].load = None;
    assert!(fit(&[task], &LOOSE).is_none());
}
