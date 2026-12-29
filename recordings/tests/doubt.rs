//! When the device has to let go.

use outrigger::doubt::{Caution, Doubts, Evidence};
use trimline::skeg::{Controller, Elapsed};

const TICK: Elapsed<f32> = Elapsed {
    since_last: 0.002,
    give_or_take: 0.0,
};
const FINE: Evidence = Evidence {
    sensible: true,
    force: 9.81,
    foot_rate: 0.0,
    motor: 0.0,
    ankle: 0.0,
    ankle_rate: 0.0,
    torque: 0.0,
    both: None,
    steep: false,
};

fn run(caution: &mut Caution, evidence: Evidence, seconds: f32) -> Vec<Doubts> {
    (0..(seconds / 0.002) as usize)
        .map(|_| caution.step(&evidence, TICK).unwrap())
        .collect()
}

#[test]
fn begins_unsure_and_becomes_sure_after_a_second() {
    let mut caution = Caution::new();
    let all = run(&mut caution, FINE, 1.5);
    assert!(all[..480].iter().all(|doubts| !doubts.sure()));
    assert!(all[520..].iter().all(Doubts::sure));
}

/// How long it takes to notice something, in s. It has to be over for a second before it is sure again.
fn notices(evidence: Evidence) -> f32 {
    let mut caution = Caution::new();
    run(&mut caution, FINE, 2.0);
    let during = run(&mut caution, evidence, 3.0);
    let at = during
        .iter()
        .position(|doubts| !doubts.sure())
        .expect("not noticed");
    assert!(
        during[at..].iter().all(|doubts| !doubts.sure()),
        "changes its mind"
    );
    let after = run(&mut caution, FINE, 6.0);
    assert!(
        after[..450].iter().all(|doubts| !doubts.sure()),
        "is sure again too early"
    );
    assert!(after.last().unwrap().sure(), "never forgives");
    at as f32 * 0.002
}

#[test]
fn notices_what_cannot_be() {
    assert!(
        notices(Evidence {
            sensible: false,
            ..FINE
        }) < 0.003
    );
    // The toes come up fast, as in the air, but the insole says that somebody stands on it.
    assert!(
        notices(Evidence {
            foot_rate: 5.0,
            ..FINE
        }) < 0.05
    );
    // The motor's encoder and the IMUs do not agree about the ankle, by 12°.
    assert!(
        notices(Evidence {
            motor: 0.21,
            ..FINE
        }) < 0.1
    );
    assert!(
        notices(Evidence {
            motor: -0.21,
            ..FINE
        }) < 0.1
    );
    // Both insoles together carry half of the person, or twice as much.
    assert!(
        notices(Evidence {
            both: Some(4.9),
            ..FINE
        }) < 2.0
    );
    assert!(
        notices(Evidence {
            both: Some(19.0),
            ..FINE
        }) < 2.0
    );
}

#[test]
fn does_not_mind_what_people_do() {
    for evidence in [
        // Push-off: the toes go down fast under load.
        Evidence {
            foot_rate: -9.0,
            force: 7.0,
            ..FINE
        },
        // Swing, and stepping over something: anything goes, as long as nothing pushes.
        Evidence {
            foot_rate: 9.0,
            force: 0.0,
            ..FINE
        },
        // Standing still.
        Evidence {
            both: Some(9.8),
            ..FINE
        },
        // The cuff gives in while the motor pushes hard.
        Evidence {
            motor: 0.11,
            torque: 20.0,
            ..FINE
        },
    ] {
        let mut caution = Caution::new();
        run(&mut caution, FINE, 2.0);
        assert!(
            run(&mut caution, evidence, 3.0).iter().all(Doubts::sure),
            "{evidence:?}"
        );
    }
    // A short hard step is no reason. On average, people weigh what they weigh.
    let mut caution = Caution::new();
    run(&mut caution, FINE, 2.0);
    for i in 0..5000 {
        let both = if i % 275 < 40 { 19.0 } else { 8.24 };
        assert!(
            caution
                .step(
                    &Evidence {
                        both: Some(both),
                        ..FINE
                    },
                    TICK
                )
                .unwrap()
                .sure()
        );
    }
}

#[test]
fn a_gap_makes_it_unsure_and_bad_time_changes_nothing() {
    let mut caution = Caution::new();
    run(&mut caution, FINE, 2.0);
    let before = caution.state();
    assert_eq!(caution.step(&FINE, Elapsed::seconds(f32::NAN)), None);
    assert_eq!(caution.state(), before);
    assert!(!caution.step(&FINE, Elapsed::seconds(0.3)).unwrap().sure());
}

#[test]
fn trusts_less_what_goes_wrong_again_and_again() {
    // Wrong for 0.2 s in each step, as from an insole that is stuck.
    let mut caution = Caution::new();
    run(&mut caution, FINE, 2.0);
    let mut sure = Vec::new();
    for _ in 0..20 {
        let flying = Evidence {
            foot_rate: 5.0,
            ..FINE
        };
        sure.extend(run(&mut caution, flying, 0.2).iter().map(Doubts::sure));
        sure.extend(run(&mut caution, FINE, 1.05).iter().map(Doubts::sure));
    }
    let after = sure.iter().skip(700).filter(|sure| **sure).count();
    assert!(after == 0, "sure in {after} moments");
    // But it is no grudge for ever.
    assert!(run(&mut caution, FINE, 20.0).last().unwrap().sure());
    run(&mut caution, FINE, 20.0);
    run(
        &mut caution,
        Evidence {
            sensible: false,
            ..FINE
        },
        0.1,
    );
    assert!(run(&mut caution, FINE, 1.1).last().unwrap().sure());
}

/// Encoder and IMUs of an ankle that swings by 20° each way, once per second. The IMUs also add `error`.
fn swings(caution: &mut Caution, seconds: f32, error: impl Fn(f32) -> f32) -> Vec<Doubts> {
    (0..(seconds / 0.002) as usize)
        .map(|i| {
            let time = i as f32 * 0.002;
            let (sin, cos) = (core::f32::consts::TAU * time).sin_cos();
            let evidence = Evidence {
                motor: 0.35 * sin,
                ankle: 0.35 * sin + error(time),
                // A gyroscope that is a bit off.
                ankle_rate: 0.35 * core::f32::consts::TAU * cos + 0.01,
                ..FINE
            };
            caution.step(&evidence, TICK).unwrap()
        })
        .collect()
}

#[test]
fn minds_a_slip_and_not_a_slow_error_of_the_imus() {
    // While somebody walks, the angle by the IMUs is off by up to 9°, and sways a bit more.
    let sways = |time: f32| -0.16 - 0.06 * (core::f32::consts::TAU * time).cos();
    let mut caution = Caution::new();
    assert!(
        swings(&mut caution, 20.0, sways)[600..]
            .iter()
            .all(Doubts::sure)
    );
    // An IMU has slipped by 17°. It stays wrong for good, not only for the moment of the slip.
    let slipped = swings(&mut caution, 20.0, |time| sways(time) - 0.3);
    assert!(
        slipped[2000..].iter().all(|doubts| !doubts.sure()),
        "gets used to it"
    );
}
