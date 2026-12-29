//! The made-up leg has to fit together, or tests with it mean nothing.

use recordings::made_up::{Dice, Walker};

const WALKER: Walker = Walker {
    stride: 1.1,
    size: 1.0,
};

#[test]
fn rates_are_the_slopes_of_the_angles() {
    let h = 1e-6;
    for i in 0..500 {
        let time = f64::from(i) * 0.0077 + 0.001;
        let [a, now, b] = [time - h, time, time + h].map(|t| WALKER.leg(t));
        assert!(
            ((b.foot - a.foot) / (2.0 * h) - now.foot_rate).abs() < 1e-3,
            "foot at {time}"
        );
        assert!(
            ((b.shank - a.shank) / (2.0 * h) - now.shank_rate).abs() < 1e-3,
            "shank at {time}"
        );
    }
}

#[test]
fn moves_about_as_far_as_people_do() {
    let legs: Vec<_> = (0..1100)
        .map(|i| WALKER.leg(f64::from(i) * 0.001))
        .collect();
    let range = |f: fn(&(f64, f64)) -> f64| {
        let all = legs
            .iter()
            .map(|leg| f(&(leg.foot - leg.shank, leg.shank_rate)));
        (
            all.clone().fold(f64::MAX, f64::min),
            all.fold(f64::MIN, f64::max),
        )
    };
    let (low, high) = range(|leg| leg.0);
    assert!(
        low > -0.7 && low < -0.2 && high > 0.1 && high < 0.5,
        "ankle from {low} to {high}"
    );
    let (_, fastest) = range(|leg| leg.1);
    assert!(fastest > 5.0 && fastest < 8.0, "shank {fastest} rad/s");
}

#[test]
fn a_foot_flat_on_the_floor_feels_gravity_only() {
    let [foot, _] = WALKER.imus(0.2 * 1.1);
    assert!(
        (foot.accel.z - 9.81).abs() < 0.01 && foot.accel.x.abs() < 0.05 && foot.gyro.norm() < 1e-9,
        "{foot:?}"
    );
}

#[test]
fn noise_has_a_spread_of_one() {
    let mut dice = Dice(1);
    let all: Vec<_> = (0..10_000).map(|_| dice.noise()).collect();
    let mean = all.iter().sum::<f64>() / 1e4;
    let spread = (all.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / 1e4).sqrt();
    assert!(
        mean.abs() < 0.03 && (spread - 1.0).abs() < 0.03,
        "{mean} {spread}"
    );
}
