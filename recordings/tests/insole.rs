//! An insole with force sensors, and the controller that uses it.

use outrigger::{
    ankle::{Ankle, Hinge},
    assist::{Assist, Law},
    insole::{Amplified, FLOOR_TERMS, FitInsole, Insole, Load, floor_terms},
    limits::Limits,
    shaping::{SPRINGS, Shaping, TERMS, terms},
    steps::{Gait, Phase},
};
use recordings::made_up::Walker;
use trimline::{
    imu::Imu,
    nalgebra::Vector3,
    skeg::{Controller, Elapsed},
};

const PLACES: [f32; 4] = [-0.04, 0.03, 0.10, 0.17];
const TICK: Elapsed<f32> = Elapsed {
    since_last: 0.002,
    give_or_take: 0.0,
};
const NOTHING: Shaping = Shaping {
    stance: [0.0; TERMS],
    swing: [0.0; TERMS],
    scale: 1.0,
};

/// What comes out if the readings stay the same for a while.
fn settled(readings: [f32; 4]) -> Load {
    let mut insole = Insole::new(PLACES, 0.01);
    (0..200)
        .map(|_| insole.step(&readings, TICK).unwrap())
        .last()
        .unwrap()
}

#[test]
fn finds_force_and_center() {
    // 400 on the heel, and 600 on the ball: 10 N/kg, at 0.044 m.
    let load = settled([400.0, 0.0, 600.0, 0.0]);
    assert!(
        (load.force - 10.0).abs() < 1e-3 && (load.center - 0.044).abs() < 1e-4,
        "{load:?}"
    );
}

#[test]
fn a_foot_in_the_air_is_exactly_zero() {
    // A shoe is never quite loose, and sensors have noise. 20 is 0.2 N/kg, which is 2 % of the weight.
    assert_eq!(
        settled([5.0, 5.0, 5.0, 5.0]),
        Load {
            force: 0.0,
            center: 0.0
        }
    );
    assert!(settled([10.0, 10.0, 10.0, 10.0]).force > 0.3);
}

#[test]
fn is_smooth_but_not_late() {
    let mut insole = Insole::new(PLACES, 0.01);
    insole.step(&[0.0; 4], TICK).unwrap();
    let rising: Vec<_> = (0..50)
        .map(|_| insole.step(&[0.0, 0.0, 1000.0, 0.0], TICK).unwrap().force)
        .collect();
    assert!(rising[0] < 3.0, "a jump comes through as {}", rising[0]);
    // 63 % after about 11 ms.
    assert!(rising[4] < 6.3 && rising[6] > 6.3, "{rising:?}");
}

#[test]
fn learns_the_scale_from_walking() {
    let mut fit = FitInsole::new();
    assert_eq!(fit.scale(), None);
    // On the floor for 0.6 of each second, with 750. Each leg carries half of the weight on average.
    for i in 0..10_000 {
        let on_floor = (i % 500) < 300;
        fit.add(
            &(if on_floor {
                [250.0, 0.0, 500.0, 0.0]
            } else {
                [0.0; 4]
            }),
            0.002,
        );
    }
    let scale = fit.scale().unwrap();
    assert!((scale * 750.0 * 0.6 - 0.5 * 9.81).abs() < 1e-2, "{scale}");
    // A sensor that broke while it learned must not spoil it.
    fit.add(&[f32::NAN, 0.0, 0.0, 0.0], 0.002);
    assert_eq!(fit.scale(), Some(scale));
}

#[test]
fn a_broken_sensor_gives_nothing() {
    let mut insole = Insole::new(PLACES, 0.01);
    insole.step(&[100.0; 4], TICK).unwrap();
    let before = insole.state();
    assert_eq!(insole.step(&[100.0, f32::NAN, 100.0, 100.0], TICK), None);
    assert_eq!(insole.step(&[100.0; 4], Elapsed::seconds(-1.0)), None);
    assert_eq!(insole.state(), before);
}

fn at(phase: Phase) -> (Gait, Ankle) {
    let ankle = Ankle {
        angle: 0.1,
        rate: 0.0,
        shank_tilt: -0.2,
        turning: [0.0, -1.0],
    };
    (
        Gait {
            phase,
            since_strike: Some(0.3),
            stance: None,
        },
        ankle,
    )
}

#[test]
fn the_terms_of_the_floor_are_those_of_shank_and_foot() {
    let all = terms(-0.1, 0.2, 3.0);
    assert_eq!(floor_terms(-0.1, 0.2), all[SPRINGS..SPRINGS + FLOOR_TERMS]);
}

#[test]
fn amplifies_what_the_floor_does() {
    let mut law = Amplified {
        shaping: NOTHING,
        force: [0.0; FLOOR_TERMS],
        moment: [0.0; FLOOR_TERMS],
    };
    law.shaping.scale = 15.0;
    // A fifth of force times lever.
    law.moment[0] = 0.2;
    let (gait, ankle) = at(Phase::Flat);
    let load = Load {
        force: 10.0,
        center: 0.12,
    };
    assert!((law.torque_on(&gait, &ankle, Some(&load)) - 15.0 * 0.2 * 1.2).abs() < 1e-5);
    law.moment[0] = 0.0;
    // Force times how far the shank leans.
    law.force[1] = 0.1;
    assert!((law.torque_on(&gait, &ankle, Some(&load)) - 15.0 * 0.1 * 10.0 * 0.2).abs() < 1e-5);
}

#[test]
fn the_insole_decides_whether_the_foot_is_on_the_floor() {
    let mut law = Amplified {
        shaping: NOTHING,
        force: [0.0; FLOOR_TERMS],
        moment: [0.0; FLOOR_TERMS],
    };
    law.shaping.stance[SPRINGS] = 2.0;
    law.shaping.swing[SPRINGS] = -1.0;
    let (gait, ankle) = at(Phase::Swing);
    let load = |force| Load { force, center: 0.0 };
    assert_eq!(law.torque_on(&gait, &ankle, Some(&load(5.0))), 2.0);
    let (gait, ankle) = at(Phase::Flat);
    assert_eq!(law.torque_on(&gait, &ankle, Some(&load(0.0))), -1.0);
    // Somebody who only stands gets no help yet.
    let standing = Gait {
        since_strike: None,
        ..gait
    };
    assert_eq!(law.torque_on(&standing, &ankle, Some(&load(5.0))), 0.0);
    // Without an insole it does nothing, because it was not trained for that.
    assert_eq!(law.torque_on(&gait, &ankle, None), 0.0);
    assert_eq!(law.torque(&gait, &ankle), 0.0);
}

#[test]
fn lets_go_when_the_insole_fails() {
    let walker = Walker {
        stride: 1.1,
        size: 1.0,
    };
    let hinge = Hinge {
        on_foot: Vector3::new(0.0, -1.0, 0.0),
        on_shank: Vector3::new(0.0, -1.0, 0.0),
        foot_up: Vector3::new(0.0, 0.0, 1.0),
        shank_up: Vector3::new(0.0, 0.0, 1.0),
    };
    let mut law = Amplified {
        shaping: NOTHING,
        force: [0.0; FLOOR_TERMS],
        moment: [0.0; FLOOR_TERMS],
    };
    law.moment[0] = 10.0;
    let limits = Limits {
        strongest: 25.0,
        average: 10.0,
        seconds: 20.0,
        rate: 500.0,
    };
    let mut assist = Assist::new(hinge, law, limits);
    let load = Load {
        force: 10.0,
        center: 0.1,
    };
    let mut last = 0.0;
    for i in 0..3000 {
        let imus = walker.imus(f64::from(i) * 0.002).map(|imu| Imu {
            gyro: imu.gyro.cast(),
            accel: imu.accel.cast(),
        });
        let load = (i < 2500).then_some(&load);
        let command = assist.step_on(&imus, load, TICK).unwrap();
        if i == 2499 {
            assert!((command.torque - 10.0).abs() < 0.1, "{command:?}");
        }
        if i >= 2500 {
            assert!(command.torque <= last && (i < 2530 || command.torque == 0.0));
        }
        last = command.torque;
    }
}

#[test]
fn can_be_quicker_if_there_is_little_noise() {
    let mut insole = Insole::new(PLACES, 0.01).cutoff(40.0);
    insole.step(&[0.0; 4], TICK).unwrap();
    let rising: Vec<_> = (0..5)
        .map(|_| insole.step(&[0.0, 0.0, 1000.0, 0.0], TICK).unwrap().force)
        .collect();
    // 63 % after about 4 ms, or two readings.
    assert!(rising[0] < 6.3 && rising[2] > 6.3, "{rising:?}");
}
