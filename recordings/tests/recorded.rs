//! On a real person, AB06 of the dataset of Georgia Tech. See `data/README.md`.

use outrigger_ankle::NEED;
use recordings::{
    doing::by_doing,
    judge::{judge, learn},
    trial::Trial,
};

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
