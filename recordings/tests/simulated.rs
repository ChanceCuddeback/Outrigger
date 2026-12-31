//! On a simulated person of MyoAssist. See `data/README.md`.

use recordings::{
    judge::{judge, learn},
    trial::Trial,
};

#[test]
fn finds_the_steps_of_a_simulated_person() {
    let trial = Trial::read("tests/data/simulated.csv".as_ref()).unwrap();
    assert!(trial.heel_strikes.len() > 20);
    let row = judge(&trial, learn([&trial]).unwrap());
    let strikes = row.strikes(None);
    assert_eq!(
        (strikes.found, strikes.made_up),
        (trial.heel_strikes.len(), 0),
        "{strikes:?}"
    );
    assert!(strikes.mean_error < 0.02, "{strikes:?}");
    assert!(
        row.ankle_error() < 3.0_f64.to_radians(),
        "{}°",
        row.ankle_error().to_degrees()
    );
}
