//! Helping the ankle, on the made-up leg.

use outrigger::{
    ankle::{Ankle, Hinge},
    assist::{Assist, Follow, Law, Profile},
    limits::Limits,
    steps::{Gait, Phase},
};
use recordings::made_up::{TOE_OFF, Walker};
use trimline::{
    imu::Imu,
    nalgebra::Vector3,
    skeg::{Controller, Elapsed},
};

const LIMITS: Limits = Limits {
    strongest: 25.0,
    average: 10.0,
    seconds: 20.0,
    rate: 500.0,
};
const PROFILE: Profile = Profile {
    torque: 15.0,
    start: 0.5,
    peak: 0.85,
    end: 1.0,
};
const FOLLOW: Follow = Follow {
    stiffness: 60.0,
    from: 0.05,
};
const WALKER: Walker = Walker {
    stride: 1.1,
    size: 1.0,
};
const HINGE: Hinge = Hinge {
    on_foot: Vector3::new(0.0, -1.0, 0.0),
    on_shank: Vector3::new(0.0, -1.0, 0.0),
    foot_up: Vector3::new(0.0, 0.0, 1.0),
    shank_up: Vector3::new(0.0, 0.0, 1.0),
};
const TICK: Elapsed<f32> = Elapsed {
    since_last: 0.002,
    give_or_take: 0.0,
};

fn imus(time: f64) -> [Imu<f32>; 2] {
    WALKER.imus(time).map(|imu| Imu {
        gyro: imu.gyro.cast(),
        accel: imu.accel.cast(),
    })
}

fn at(phase: Phase, stance: Option<f32>, shank_tilt: f32) -> (Gait, Ankle) {
    let ankle = Ankle {
        angle: 0.0,
        rate: 0.0,
        shank_tilt,
        turning: [0.0; 2],
    };
    (
        Gait {
            phase,
            since_strike: stance,
            stance,
        },
        ankle,
    )
}

#[test]
fn the_profile_has_its_three_marks() {
    let torque = |stance| {
        let (gait, ankle) = at(Phase::HeelOff, Some(stance), 0.0);
        PROFILE.torque(&gait, &ankle)
    };
    assert_eq!((torque(0.2), torque(0.5), torque(1.0)), (0.0, 0.0, 0.0));
    assert!((torque(0.85) - 15.0).abs() < 1e-4);
    assert!((torque(0.675) - 7.5).abs() < 1e-3 && (torque(0.925) - 7.5).abs() < 1e-3);
}

#[test]
fn follow_is_a_spring_that_starts_late() {
    let torque = |tilt| {
        let (gait, ankle) = at(Phase::Flat, Some(0.6), tilt);
        FOLLOW.torque(&gait, &ankle)
    };
    // The knee comes in front of the ankle, so the tilt is negative.
    assert_eq!((torque(0.2), torque(0.0), torque(-0.05)), (0.0, 0.0, 0.0));
    assert!((torque(-0.25) - 12.0).abs() < 1e-4);
}

#[test]
fn follow_lets_go_before_the_toes_leave_the_floor() {
    let torque = |stance| {
        let (gait, ankle) = at(Phase::HeelOff, Some(stance), -0.45);
        FOLLOW.torque(&gait, &ankle)
    };
    assert!((torque(0.8) - 24.0).abs() < 1e-4);
    assert!((torque(0.9) - 12.0).abs() < 1e-3);
    assert_eq!(torque(1.0), 0.0);
}

#[test]
fn nothing_pushes_unless_the_foot_is_flat_or_the_heel_is_up() {
    for phase in [Phase::Unknown, Phase::Swing, Phase::HeelStrike] {
        let (gait, ankle) = at(phase, Some(0.85), -0.4);
        assert_eq!(
            (PROFILE.torque(&gait, &ankle), FOLLOW.torque(&gait, &ankle)),
            (0.0, 0.0),
            "{phase:?}"
        );
    }
    let (gait, ankle) = at(Phase::Flat, None, -0.4);
    assert_eq!(
        (PROFILE.torque(&gait, &ankle), FOLLOW.torque(&gait, &ankle)),
        (0.0, 0.0)
    );
}

/// Torque and share of the stride for 30 s, without the first 5.
fn walk<L: Law>(law: L) -> Vec<(f64, f32)> {
    let mut assist = Assist::new(HINGE, law, LIMITS);
    let mut all = vec![];
    for i in 0..15_000 {
        let time = f64::from(i) * 0.002;
        let command = assist.step(&imus(time), TICK).unwrap();
        if time > 5.0 {
            all.push(((time / WALKER.stride).fract(), command.torque));
        }
    }
    all
}

#[test]
fn pushes_in_every_step_and_never_in_the_air() {
    for all in [walk(PROFILE), walk(FOLLOW)] {
        let strongest = |from: f64, to: f64| {
            all.iter()
                .filter(|(phase, _)| *phase > from && *phase < to)
                .map(|(_, torque)| *torque)
                .fold(0.0, f32::max)
        };
        assert!(strongest(0.4, TOE_OFF) > 8.0, "{}", strongest(0.4, TOE_OFF));
        assert_eq!(strongest(TOE_OFF + 0.06, 1.0), 0.0);
        assert_eq!(strongest(0.0, 0.1), 0.0);
    }
}

#[test]
fn does_not_push_while_somebody_stands() {
    let mut assist = Assist::new(HINGE, FOLLOW, LIMITS);
    // Leaning forward, by 10°.
    let up = Vector3::new(-0.17, 0.0, 0.98) * 9.81;
    let still = [
        Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::z() * 9.81,
        },
        Imu {
            gyro: Vector3::zeros(),
            accel: up,
        },
    ];
    for _ in 0..5000 {
        assert_eq!(assist.step(&still, TICK).unwrap().torque, 0.0);
    }
}

#[test]
fn lets_go_when_an_imu_fails_and_comes_back() {
    let mut assist = Assist::new(HINGE, PROFILE, LIMITS);
    let mut time = 0.0;
    // Until it pushes hard.
    while assist.step(&imus(time), TICK).unwrap().torque < 12.0 {
        time += 0.002;
        assert!(time < 10.0);
    }
    let mut last = 25.0;
    for i in 0..1500 {
        time += 0.002;
        let mut bad = imus(time);
        bad[i % 2].gyro.y = f32::NAN;
        let command = assist.step(&bad, TICK).unwrap();
        assert!(command.gait.is_none() && command.torque <= last);
        assert!(i < 50 || command.torque == 0.0);
        last = command.torque;
    }
    // It must not go on where it stopped. The first push comes in the second step after that at the earliest.
    let start = time;
    while assist.step(&imus(time), TICK).unwrap().torque == 0.0 {
        time += 0.002;
        assert!(time < start + 5.0);
    }
    assert!(time > start + 0.5 * WALKER.stride, "{}", time - start);
}

#[test]
fn saving_and_restoring_changes_nothing() {
    let (mut one, mut other) = (
        Assist::new(HINGE, PROFILE, LIMITS),
        Assist::new(HINGE, PROFILE, LIMITS),
    );
    for i in 0..4000 {
        if i % 333 == 0 {
            other = Assist::new(HINGE, PROFILE, LIMITS);
            other.restore(one.state());
        }
        let imus = imus(f64::from(i) * 0.002);
        assert_eq!(one.step(&imus, TICK), other.step(&imus, TICK));
    }
    assert_eq!(one.step(&imus(0.0), Elapsed::seconds(-1.0)), None);
}
