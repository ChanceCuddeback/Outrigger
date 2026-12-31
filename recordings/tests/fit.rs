//! Slack, give and friction of the cuff, from a slow sweep of the motor.

use outrigger::fit::{Fit, FitCheck, Sweep};
use recordings::made_up::Dice;

const SWEEP: Sweep = Sweep {
    strongest: 6.0,
    seconds: 8.0,
};

/// A cuff by a formula. The ankle gives in, too, like a relaxed one.
fn check(slack: f64, stiffness: f64, friction: f64, noise: f64, sag: f64) -> Option<Fit> {
    let (mut check, mut dice) = (FitCheck::new(SWEEP), Dice(8));
    // How far the ankle leans over the frame, and what comes through the cuff.
    let (mut over, mut through) = (0.0_f64, 0.0_f64);
    for i in 0..(3.0 * 8.0 * 500.0) as u32 {
        let time = f64::from(i) * 0.002;
        let torque = f64::from(SWEEP.torque(time as f32));
        // Friction holds until the difference is larger than it.
        let pull = torque + sag;
        if pull - through > friction {
            through = pull - friction;
        } else if through - pull > friction {
            through = pull + friction;
        }
        if through.abs() > 1e-6 {
            over = through.signum() * slack / 2.0 + through / stiffness;
        }
        let ankle = -through / 20.0;
        let motor = ankle - over;
        check.add(
            torque as f32,
            (motor + noise * dice.noise()) as f32,
            (ankle + noise * dice.noise()) as f32,
        );
    }
    check.fit()
}

#[test]
fn the_sweep_goes_both_ways_slowly() {
    assert_eq!(SWEEP.torque(0.0), 0.0);
    assert!((SWEEP.torque(2.0) - 6.0).abs() < 1e-4 && (SWEEP.torque(6.0) + 6.0).abs() < 1e-4);
    assert!((SWEEP.torque(9.0) - 3.0).abs() < 1e-4);
}

#[test]
fn finds_slack_give_and_friction() {
    for (slack, stiffness, friction) in [
        (0.0, 300.0, 0.75),
        (0.05, 300.0, 0.75),
        (0.15, 120.0, 0.3),
        (0.02, 600.0, 1.5),
    ] {
        let fit = check(slack, stiffness, friction, 0.002, 0.0).unwrap();
        assert!(
            (f64::from(fit.slack) - slack).abs() < 0.004,
            "{fit:?} for {slack}"
        );
        assert!(
            (f64::from(fit.stiffness) / stiffness - 1.0).abs() < 0.2,
            "{fit:?} for {stiffness}"
        );
        assert!(
            (f64::from(fit.friction) - friction).abs() < 0.3,
            "{fit:?} for {friction}"
        );
    }
}

#[test]
fn a_leg_that_hangs_askew_does_not_matter() {
    // The weight of the frame pulls to one side.
    let fit = check(0.05, 300.0, 0.75, 0.002, 0.4).unwrap();
    assert!((fit.slack - 0.05).abs() < 0.005, "{fit:?}");
}

#[test]
fn says_nothing_if_there_is_nothing_to_say() {
    assert_eq!(FitCheck::new(SWEEP).fit(), None);
    // The cuff is open: the motor turns, and the ankle does not care. There is no end to the slack.
    let mut open = FitCheck::new(SWEEP);
    let mut angle = 0.0;
    for i in 0..12_000 {
        let torque = SWEEP.torque(i as f32 * 0.002);
        angle -= torque * 0.0005;
        open.add(torque, angle, 0.0);
    }
    assert!(
        open.fit().is_none_or(|fit| fit.slack > 0.3),
        "{:?}",
        open.fit()
    );
    let mut broken = FitCheck::new(SWEEP);
    broken.add(f32::NAN, 0.0, 0.0);
    assert_eq!(broken.fit(), None);
}
