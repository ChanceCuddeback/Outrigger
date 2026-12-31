//! What a motor may do, whatever a controller wants.

use outrigger::limits::{Guard, Limits};
use trimline::skeg::{Controller, Elapsed};

const LIMITS: Limits = Limits {
    strongest: 25.0,
    average: 10.0,
    seconds: 20.0,
    rate: 500.0,
};
const TICK: f32 = 0.002;

fn run(guard: &mut Guard, wanted: Option<f32>, seconds: f32) -> Vec<f32> {
    let count = (seconds / TICK).round() as usize;
    (0..count)
        .map(|_| guard.step(&wanted, Elapsed::seconds(TICK)).unwrap())
        .collect()
}

#[test]
fn goes_there_no_faster_than_allowed() {
    let mut guard = Guard::new(LIMITS);
    let up = run(&mut guard, Some(20.0), 0.1);
    assert!((up[0] - 1.0).abs() < 1e-4, "{}", up[0]);
    // 20 N·m at 500 N·m/s take 40 ms.
    assert!(up[18] < 19.5 && (up[20] - 20.0).abs() < 1e-3);
    let down = run(&mut guard, Some(-20.0), 0.1);
    assert!((down[0] - 19.0).abs() < 1e-3 && (down[49] + 20.0).abs() < 1e-3);
}

#[test]
fn never_exceeds_the_strongest() {
    for wanted in [1e9, -1e9] {
        let all = run(&mut Guard::new(LIMITS), Some(wanted), 1.0);
        assert!(all.iter().all(|torque| torque.abs() <= 25.0));
        assert!((all[100].abs() - 25.0).abs() < 1e-3);
    }
}

#[test]
fn a_motor_that_pushes_for_long_does_not_burn() {
    let mut guard = Guard::new(LIMITS);
    let all = run(&mut guard, Some(25.0), 300.0);
    // The heat of any 20 s is at most a bit more than that of the average.
    for window in all.chunks(10_000).skip(2) {
        let rms = (window.iter().map(|t| t * t).sum::<f32>() / window.len() as f32).sqrt();
        assert!(rms < 10.5, "{rms} N·m");
    }
    // It still pushes as hard as it can go on doing.
    assert!(*all.last().unwrap() > 9.0);
    // After a rest, all of it is back.
    run(&mut guard, Some(0.0), 100.0);
    assert!(run(&mut guard, Some(25.0), 0.5).last().unwrap() > &24.9);
}

#[test]
fn a_push_in_each_step_is_not_cut_as_long_as_its_heat_is_fine() {
    let mut guard = Guard::new(LIMITS);
    for _ in 0..200 {
        let push = run(&mut guard, Some(25.0), 0.1);
        assert!(push.last().unwrap() > &24.9);
        run(&mut guard, Some(0.0), 1.0);
    }
}

#[test]
fn lets_go_if_nobody_knows_what_to_do() {
    for wanted in [None, Some(f32::NAN)] {
        let mut guard = Guard::new(LIMITS);
        run(&mut guard, Some(25.0), 0.5);
        let after = run(&mut guard, wanted, 0.06);
        assert!(after[0] < 24.1 && after[29] == 0.0, "{after:?}");
    }
}

#[test]
fn lets_go_at_once_after_a_gap_and_takes_no_bad_time() {
    let mut guard = Guard::new(LIMITS);
    run(&mut guard, Some(25.0), 0.5);
    let before = guard.state();
    assert_eq!(guard.step(&Some(25.0), Elapsed::seconds(f32::NAN)), None);
    assert_eq!(guard.state(), before);
    assert_eq!(guard.step(&Some(25.0), Elapsed::seconds(0.2)), Some(0.0));
}

#[test]
fn limits_that_make_no_sense_mean_no_torque() {
    let nan = f32::NAN;
    for limits in [
        Limits {
            strongest: -1.0,
            ..LIMITS
        },
        Limits {
            strongest: nan,
            ..LIMITS
        },
        Limits {
            average: 0.0,
            ..LIMITS
        },
        Limits {
            average: nan,
            ..LIMITS
        },
        Limits {
            rate: -5.0,
            ..LIMITS
        },
        Limits {
            rate: nan,
            ..LIMITS
        },
    ] {
        let all = run(&mut Guard::new(limits), Some(20.0), 1.0);
        assert!(all.iter().all(|torque| *torque == 0.0), "{limits:?}");
    }
    // As fast as you like is fine, also if no time has passed.
    let mut guard = Guard::new(Limits {
        rate: f32::INFINITY,
        seconds: 0.0,
        ..LIMITS
    });
    for seconds in [0.0, 0.0, 0.002, 0.0] {
        let torque = guard.step(&Some(5.0), Elapsed::seconds(seconds)).unwrap();
        assert!((0.0..=5.0).contains(&torque), "{torque}");
    }
}
