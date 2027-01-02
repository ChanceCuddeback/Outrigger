//! On a real person, AB06 of the dataset of Georgia Tech. See `data/README.md`.

use outrigger::{ankle::JointAngle, steps::Steps};
use outrigger_ankle::NEED;
use recordings::{
    doing::by_doing,
    judge::{judge, learn},
    score::{Found, run, run_feeling},
    trial::Trial,
};
use trimline::skeg::{Controller, Elapsed};

fn ab06() -> Trial {
    Trial::read("tests/data/ab06.csv".as_ref()).unwrap()
}

#[test]
fn finds_the_steps_of_a_real_person() {
    let trial = ab06();
    // 30 s at 1.2 m/s. People take about 0.9 strides per second then.
    assert!((25..=33).contains(&trial.heel_strikes.len()));
    let row = judge(&trial, learn([&trial]).unwrap());
    let strikes = row.strikes(None);
    assert_eq!(
        (strikes.found, strikes.made_up),
        (trial.heel_strikes.len(), 0),
        "{strikes:?}"
    );
    assert!(strikes.mean_error < 0.03, "{strikes:?}");
    assert!(
        row.ankle_error() < 6.0_f64.to_radians(),
        "{}°",
        row.ankle_error().to_degrees()
    );
}

#[test]
fn feels_when_the_toes_land_down_stairs() {
    let stairs = Trial::read("tests/data/ab06_stairs.csv".as_ref()).unwrap();
    let (landings, _) = stairs.landings();
    let down: Vec<_> = landings
        .into_iter()
        .filter(|at| stairs.doing_at(*at).contains("stairdescent"))
        .collect();
    assert!(down.len() >= 2, "{down:?}");

    let mut ankle = JointAngle::new(learn([&ab06()]).unwrap());
    let mut last = stairs.moments[0].time;
    let readings: Vec<_> = stairs
        .moments
        .iter()
        .filter_map(|moment| {
            let time = Elapsed::seconds((moment.time - last) as f32);
            last = moment.time;
            let now = ankle.step(&[moment.foot, moment.shank], time)?;
            Some((moment.time, now.turning, moment.foot.accel))
        })
        .collect();
    let near = |found: &Found| {
        let hits = down.iter().filter(|at| {
            let mut strikes = found.strikes.iter();
            strikes.any(|strike| (strike.at - **at).abs() < 0.03)
        });
        hits.count()
    };
    let feeling = run_feeling(&mut Steps::new(), readings.iter().copied());
    assert_eq!(near(&feeling), down.len(), "{down:?} {feeling:?}");
    // The gyroscopes alone take the toes that come down in the air for a landing.
    let guessing = run(
        &mut Steps::new(),
        readings.iter().map(|(time, rates, _)| (*time, *rates)),
    );
    assert!(near(&guessing) < down.len(), "{down:?} {guessing:?}");
}

#[test]
fn a_healthy_person_gets_no_lift_and_hanging_toes_do() {
    let mut trial = ab06();
    let hinge = learn([&trial]).unwrap();
    assert_eq!(by_doing(&trial, hinge, &NEED)[""].lift, 0.0);
    // The same walk, but the toes hang by 20° all the time.
    for moment in &mut trial.moments {
        moment.ankle = -20.0_f32.to_radians();
    }
    let outcome = by_doing(&trial, hinge, &NEED)[""];
    assert!(outcome.lift > 0.9, "{}", outcome.lift);
    assert!((outcome.swing_angle().to_degrees() + 20.0).abs() < 0.01);
}

#[test]
fn steps_belong_to_what_the_person_does() {
    let mut trial = ab06();
    let hinge = learn([&trial]).unwrap();
    let middle = trial.heel_strikes[9].midpoint(trial.heel_strikes[10]);
    trial.doing = vec![(0.0, "walk".to_owned()), (middle, "stand".to_owned())];
    let all = trial.heel_strikes.len();
    let results = by_doing(&trial, hinge, &NEED);
    let (walk, stand) = (results["walk"], results["stand"]);
    assert_eq!((walk.lab, walk.found, walk.made_up), (10, 10, 0));
    assert_eq!(
        (stand.lab, stand.found, stand.made_up),
        (all - 10, all - 10, 0)
    );
    assert!((walk.seconds + stand.seconds - 30.0).abs() < 0.02);

    // If the lab sees no steps while somebody stands, each one is made up. That is where false steps matter most.
    trial.heel_strikes.truncate(10);
    let stand = by_doing(&trial, hinge, &NEED)["stand"];
    assert_eq!((stand.lab, stand.found, stand.made_up), (0, 0, all - 10));
}
