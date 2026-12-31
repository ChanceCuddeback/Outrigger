//! Checking the insole with small pushes of the motor.

use outrigger::probe::{Probe, Wiggle};
use recordings::made_up::Dice;
use trimline::skeg::{Controller, Elapsed};

const TICK: Elapsed<f32> = Elapsed {
    since_last: 0.002,
    give_or_take: 0.0,
};

/// Walks for a while, with a motor that wiggles and an insole that reads `gain` times too much. Gives what the probe says.
fn gain(gain: f64, seconds: f64) -> (f32, f32) {
    let (mut wiggle, mut probe, mut dice) = (Wiggle::new(3.0), Probe::new(), Dice(3));
    let mut walk = 0.0;
    for i in 0..(seconds * 500.0) as u32 {
        let time = f64::from(i) * 0.002;
        let on_floor = time.rem_euclid(1.1) < 0.66;
        let motor = wiggle.step(&on_floor, TICK).unwrap();
        assert!(motor.abs() <= 3.0 && (on_floor || motor == 0.0));
        // The calf does its own thing, with ups and downs that have nothing to do with the motor.
        walk += 0.05 * (dice.noise() * 15.0 - walk);
        let phase = time.rem_euclid(1.1) / 0.66;
        let calf = if on_floor {
            120.0 * (std::f64::consts::PI * phase).sin().powi(3) + walk
        } else {
            0.0
        };
        let floor = if on_floor {
            gain * (calf + f64::from(motor))
        } else {
            0.0
        };
        probe.step(&[motor, floor as f32], TICK).unwrap();
    }
    (probe.gain().unwrap().0, probe.gain().unwrap().1)
}

#[test]
fn finds_how_far_the_insole_is_off() {
    for truth in [0.5, 1.0, 1.6] {
        let (found, spread) = gain(truth, 60.0);
        assert!(
            (f64::from(found) - truth).abs() < 0.15 * truth + 0.05,
            "{found} ± {spread} instead of {truth}"
        );
        assert!(spread < 0.2 * truth as f32 + 0.05, "{spread}");
    }
}

#[test]
fn does_not_claim_to_know_early() {
    assert!(Probe::new().gain().is_none());
    let (_, early) = gain(1.0, 6.0);
    let (_, late) = gain(1.0, 60.0);
    assert!(early > 1.5 * late, "{early} and {late}");
}

#[test]
fn a_motor_that_does_nothing_teaches_nothing() {
    let mut probe = Probe::new();
    for i in 0..5000 {
        probe.step(&[0.0, (i % 300) as f32], TICK);
    }
    assert!(probe.gain().is_none());
    assert_eq!(probe.step(&[f32::NAN, 0.0], TICK), None);
}
