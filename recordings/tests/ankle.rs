//! The angle of the ankle from two IMUs.

use outrigger::ankle::{FindHinge, Hinge, JointAngle};
use recordings::made_up::{Dice, Walker, mounted};
use trimline::{
    Rotation,
    imu::Imu,
    nalgebra::Vector3,
    skeg::{Controller, Elapsed},
};

const WALKER: Walker = Walker {
    stride: 1.1,
    size: 1.0,
};
const HZ: f64 = 200.0;
const TICK: Elapsed<f32> = Elapsed {
    since_last: 0.005,
    give_or_take: 0.0,
};

fn single(imu: &Imu<f64>) -> Imu<f32> {
    Imu {
        gyro: imu.gyro.cast(),
        accel: imu.accel.cast(),
    }
}

/// Foot and shank of a walker, mounted in some way.
fn readings(
    walker: Walker,
    seconds: f64,
    how: [Rotation<f64>; 2],
    noise: f64,
) -> Vec<(f64, [Imu<f32>; 2])> {
    let mut dice = Dice(5);
    let mut shake = |scale: f64| Vector3::from_fn(|_, _| scale * noise * dice.noise());
    (0..(seconds * HZ) as u32)
        .map(|i| {
            let time = f64::from(i) / HZ;
            let mut imus = walker.imus(time);
            for (imu, how) in imus.iter_mut().zip(&how) {
                *imu = mounted(imu, how);
                imu.gyro += shake(0.01);
                imu.accel += shake(0.05);
            }
            (time, imus.map(|imu| single(&imu)))
        })
        .collect()
}

fn learn(readings: &[(f64, [Imu<f32>; 2])]) -> Option<Hinge> {
    let mut find = FindHinge::new();
    for (_, imus) in readings {
        find.add(imus);
    }
    find.hinge()
}

const STRAIGHT: Hinge = Hinge {
    on_foot: Vector3::new(0.0, -1.0, 0.0),
    on_shank: Vector3::new(0.0, -1.0, 0.0),
    foot_up: Vector3::new(0.0, 0.0, 1.0),
    shank_up: Vector3::new(0.0, 0.0, 1.0),
};

fn turned(a: f64, b: f64, c: f64) -> Rotation<f64> {
    Rotation::exp(&Vector3::new(a, b, c))
}

/// The average error in degrees once it has settled, and how far it moves around that at most. First the ankle, then the shank.
fn errors(hinge: Hinge, readings: &[(f64, [Imu<f32>; 2])], walker: Walker) -> [[f64; 2]; 2] {
    let mut ankle = JointAngle::new(hinge);
    let mut all = [vec![], vec![]];
    for (time, imus) in readings {
        let got = ankle.step(imus, TICK).unwrap();
        let leg = walker.leg(*time);
        assert!(
            (f64::from(got.rate) - (leg.foot_rate - leg.shank_rate)).abs() < 0.2,
            "{got:?}"
        );
        if *time > 15.0 {
            all[0].push((f64::from(got.angle) - (leg.foot - leg.shank)).to_degrees());
            all[1].push((f64::from(got.shank_tilt) - leg.shank).to_degrees());
        }
    }
    all.map(|all| {
        let mean = all.iter().sum::<f64>() / all.len() as f64;
        [
            mean,
            all.iter()
                .map(|error| (error - mean).abs())
                .fold(0.0, f64::max),
        ]
    })
}

#[test]
fn follows_the_ankle_with_perfect_sensors() {
    for (walker, most) in [
        (WALKER, 6.0),
        (
            Walker {
                stride: 1.9,
                size: 0.5,
            },
            1.0,
        ),
    ] {
        let readings = readings(walker, 60.0, [turned(0.0, 0.0, 0.0); 2], 0.0);
        for [mean, around] in errors(STRAIGHT, &readings, walker) {
            assert!(
                mean.abs() < most && around < 1.5,
                "{mean}° ± {around}° for {walker:?}"
            );
        }
    }
}

#[test]
fn finds_the_hinge_however_it_is_mounted() {
    for how in [
        [turned(0.0, 0.0, 0.0), turned(0.0, 0.0, 0.0)],
        [turned(0.3, -2.0, 1.0), turned(2.5, 0.4, -0.9)],
        [turned(0.0, 0.0, 3.1), turned(0.0, 3.1, 0.0)],
    ] {
        let hinge = learn(&readings(WALKER, 10.0, how, 1.0)).unwrap();
        for (found, how) in [(hinge.on_foot, &how[0]), (hinge.on_shank, &how[1])] {
            let truth = how.act(&-Vector3::y()).cast::<f32>();
            assert!((found - truth).norm() < 0.01, "{found} instead of {truth}");
        }
    }
}

#[test]
fn does_not_care_how_it_is_mounted() {
    let run = |how| {
        let all = readings(WALKER, 30.0, how, 0.0);
        let mut ankle = JointAngle::new(learn(&all[..2000]).unwrap());
        all.iter()
            .map(|(_, imus)| ankle.step(imus, TICK).unwrap())
            .collect::<Vec<_>>()
    };
    let one = run([turned(0.0, 0.0, 0.0); 2]);
    let other = run([turned(0.3, -2.0, 1.0), turned(2.5, 0.4, -0.9)]);
    for (a, b) in one.iter().zip(&other).skip(400) {
        assert!((a.angle - b.angle).abs().to_degrees() < 0.1, "{a:?} {b:?}");
        assert!(
            (a.shank_tilt - b.shank_tilt).abs().to_degrees() < 0.1,
            "{a:?} {b:?}"
        );
        assert!((a.turning[0] - b.turning[0]).abs() < 0.01, "{a:?} {b:?}");
    }
}

#[test]
fn standing_level_sets_zero() {
    let how = [turned(0.3, -2.0, 1.0), turned(2.5, 0.4, -0.9)];
    let hinge = learn(&readings(WALKER, 10.0, how, 1.0)).unwrap();
    let mut ankle = JointAngle::new(hinge);
    assert!(!ankle.stand());
    // Level and upright, and still.
    let still = how.map(|how| {
        let gravity = Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::z() * 9.81,
        };
        single(&mounted(&gravity, &how))
    });
    for _ in 0..400 {
        ankle.step(&still, TICK).unwrap();
    }
    assert!(ankle.stand());
    let now = ankle.step(&still, TICK).unwrap();
    assert!(
        now.angle.abs() < 1e-3 && now.shank_tilt.abs() < 1e-3,
        "{now:?}"
    );
    for [mean, around] in errors(ankle.hinge(), &readings(WALKER, 30.0, how, 0.0), WALKER) {
        assert!(mean.abs() < 6.0 && around < 1.5, "{mean}° ± {around}°");
    }
}

#[test]
fn an_offset_of_the_gyroscopes_hardly_matters() {
    // As large as datasheets allow: 1 °/s in all axes, in opposite directions.
    let mut all = readings(WALKER, 60.0, [turned(0.0, 0.0, 0.0); 2], 1.0);
    for (_, [foot, shank]) in &mut all {
        foot.gyro.add_scalar_mut(0.017);
        shank.gyro.add_scalar_mut(-0.017);
    }
    for [mean, around] in errors(STRAIGHT, &all, WALKER) {
        assert!(mean.abs() < 6.0 && around < 3.0, "{mean}° ± {around}°");
    }
}

#[test]
fn does_not_guess_a_hinge() {
    assert!(FindHinge::new().hinge().is_none());
    // Standing still.
    let still = Walker {
        stride: 1.0,
        size: 0.0,
    };
    assert!(learn(&readings(still, 10.0, [turned(0.0, 0.0, 0.0); 2], 1.0)).is_none());
    // Turning about all axes alike.
    let mut dice = Dice(9);
    let mut find = FindHinge::new();
    for _ in 0..2000 {
        let mut any = || Imu {
            gyro: Vector3::from_fn(|_, _| 3.0 * dice.noise() as f32),
            accel: Vector3::z() * 9.81,
        };
        find.add(&[any(), any()]);
    }
    assert!(find.hinge().is_none());
    // Too short: less than a step.
    assert!(learn(&readings(WALKER, 0.5, [turned(0.0, 0.0, 0.0); 2], 0.0)).is_none());
}

#[test]
fn bad_input_changes_nothing() {
    let all = readings(WALKER, 5.0, [turned(0.0, 0.0, 0.0); 2], 1.0);
    let mut ankle = JointAngle::new(STRAIGHT);
    for (_, imus) in &all {
        ankle.step(imus, TICK);
    }
    let mut other = ankle;
    let mut bad = all[0].1;
    bad[1].gyro.x = f32::NAN;
    assert_eq!(ankle.step(&bad, TICK), None);
    assert_eq!(ankle.step(&all[0].1, Elapsed::seconds(f32::NAN)), None);
    assert_eq!(ankle.step(&all[0].1, TICK), other.step(&all[0].1, TICK));

    let mut find = FindHinge::new();
    let mut same = FindHinge::new();
    for (_, imus) in &all {
        find.add(imus);
        same.add(imus);
        find.add(&bad);
    }
    assert_eq!(find.hinge(), same.hinge());
}

#[test]
fn saving_and_restoring_changes_nothing() {
    let all = readings(WALKER, 8.0, [turned(0.0, 0.0, 0.0); 2], 1.0);
    let (mut ankle, mut other) = (JointAngle::new(STRAIGHT), JointAngle::new(STRAIGHT));
    for (i, (_, imus)) in all.iter().enumerate() {
        if i % 91 == 0 {
            other = JointAngle::new(STRAIGHT);
            other.restore(ankle.state());
        }
        assert_eq!(ankle.step(imus, TICK), other.step(imus, TICK));
    }
}

#[test]
fn a_broken_accelerometer_does_not_stop_it() {
    let all = readings(WALKER, 20.0, [turned(0.0, 0.0, 0.0); 2], 0.0);
    let (mut whole, mut broken) = (JointAngle::new(STRAIGHT), JointAngle::new(STRAIGHT));
    for (time, imus) in &all {
        let mut bad = *imus;
        if *time > 15.0 && *time < 15.5 {
            bad[0].accel.x = f32::NAN;
        }
        let (a, b) = (
            whole.step(imus, TICK).unwrap(),
            broken.step(&bad, TICK).unwrap(),
        );
        assert!(
            (a.angle - b.angle).abs().to_degrees() < 2.0,
            "{a:?} {b:?} at {time}"
        );
    }
    // But without knowing where up is, it cannot start.
    let mut first = all[0].1;
    first[0].accel = Vector3::zeros();
    assert_eq!(JointAngle::new(STRAIGHT).step(&first, TICK), None);
}

#[test]
fn after_a_gap_it_does_not_go_on_as_if_nothing_had_happened() {
    let mut ankle = JointAngle::new(STRAIGHT);
    let tilted = |angle: f32| {
        let up = Vector3::new(angle.sin(), 0.0, angle.cos()) * 9.81;
        [
            Imu {
                gyro: Vector3::zeros(),
                accel: up,
            },
            Imu {
                gyro: Vector3::zeros(),
                accel: Vector3::z() * 9.81,
            },
        ]
    };
    for _ in 0..1000 {
        ankle.step(&tilted(0.0), TICK).unwrap();
    }
    // Nobody saw how the foot turned.
    let after = ankle.step(&tilted(0.5), Elapsed::seconds(0.8)).unwrap();
    assert!((after.angle - 0.5).abs() < 0.01, "{after:?}");
}
