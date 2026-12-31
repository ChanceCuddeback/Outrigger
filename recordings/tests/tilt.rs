//! The tilt of a foot that rolls over the floor, against a made-up one that is known exactly.

use outrigger::{
    ankle::{Hinge, JointAngle},
    tilt::{FootTilt, Tilted},
};
use recordings::made_up::{Dice, ROLLS, Roller, Toes, Touch};
use trimline::{
    imu::Imu,
    nalgebra::{UnitQuaternion, Vector3},
    skeg::{Controller, Elapsed},
};

const LEG: Roller = Roller {
    heel: -0.06,
    ball: 0.135,
    height: 0.083,
    imu: [0.06, -0.06],
    slope: 0.0,
    length: 1.2,
};
const RATE: f64 = 500.0;
const TICK: Elapsed<f32> = Elapsed {
    since_last: 0.002,
    give_or_take: 0.0,
};
/// From the ball of the foot to the IMU, in m.
const ARM: [f32; 2] = [0.06 - 0.135, -0.06 + 0.083];

/// What can be wrong.
#[derive(Clone, Copy)]
struct Errors {
    /// How the IMU is turned on the foot.
    crooked: Vector3<f64>,
    /// What the gyroscope reads too much, in rad/s.
    offset: f64,
    noise: f64,
    arm: [f32; 2],
}

const NONE: Errors = Errors {
    crooked: Vector3::new(0.0, 0.0, 0.0),
    offset: 0.0,
    noise: 1.0,
    arm: ARM,
};

/// Where in its stride the foot is. It lies flat for the first second.
fn at(time: f64) -> f64 {
    0.25 + (time - 1.0).max(0.0)
}

fn feels(leg: &Roller, errors: &Errors, time: f64, dice: &mut Dice) -> Imu<f32> {
    let imu = if time < 1.0 {
        let (sin, cos) = leg.slope.sin_cos();
        Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::new(sin, 0.0, cos) * 9.80665,
        }
    } else {
        leg.imus(at(time))[0]
    };
    let sees = UnitQuaternion::new(errors.crooked).inverse();
    Imu {
        gyro: (sees * (imu.gyro - Vector3::y() * errors.offset))
            .map(|x| (x + 0.002 * errors.noise * dice.noise()) as f32),
        accel: (sees * imu.accel).map(|x| (x + 0.03 * errors.noise * dice.noise()) as f32),
    }
}

fn hinge(errors: &Errors) -> Hinge {
    let sees = |v: Vector3<f64>| (UnitQuaternion::new(errors.crooked).inverse() * v).cast::<f32>();
    Hinge {
        on_foot: sees(-Vector3::y()),
        on_shank: -Vector3::y(),
        foot_up: sees(Vector3::z()),
        shank_up: Vector3::z(),
    }
}

/// How surely the ball stands, as a perfect sensor would say it.
fn stands(leg: &Roller, time: f64) -> f32 {
    match leg.foot(at(time)).2 {
        Touch::Flat | Touch::Ball => 1.0,
        Touch::Heel | Touch::Air => 0.0,
    }
}

/// The error at each moment from the first to the second time in s, in °. `says` changes how surely the ball seems to stand.
fn errors(
    leg: &Roller,
    errors: &Errors,
    [from, to]: [f64; 2],
    says: impl Fn(f32, f64) -> f32,
) -> Vec<f64> {
    let (mut tilt, mut dice) = (FootTilt::new(&hinge(errors), errors.arm), Dice(4));
    (0..(to * RATE) as usize)
        .filter_map(|i| {
            let time = i as f64 / RATE;
            let imu = feels(leg, errors, time, &mut dice);
            let now = tilt
                .step(&imu, says(stands(leg, time), time), TICK)
                .unwrap();
            let error = f64::from(now.angle) - leg.foot(at(time)).1;
            (time >= from).then_some(error.to_degrees())
        })
        .collect()
}

fn worst(errors: &[f64]) -> f64 {
    errors
        .iter()
        .fold(0.0, |worst, error| worst.max(error.abs()))
}

#[test]
fn knows_the_tilt_on_every_slope() {
    for slope in [0.0, 0.12, -0.12] {
        let leg = Roller { slope, ..LEG };
        let filter = worst(&errors(&leg, &NONE, [5.0, 40.0], |stands, _| stands));
        assert!(filter < 0.6, "{filter}° at {slope}");
        // Waiting for calm moments is worse, because a foot that rolls is never quite calm.
        let (mut alone, mut dice, mut off) = (JointAngle::new(hinge(&NONE)), Dice(4), vec![]);
        for i in 0..(40.0 * RATE) as usize {
            let time = i as f64 / RATE;
            let imu = feels(&leg, &NONE, time, &mut dice);
            alone.step(&[imu, imu], TICK).unwrap();
            if time > 5.0 {
                off.push(
                    (f64::from(alone.tilts().unwrap()[0]) - leg.foot(at(time)).1).to_degrees(),
                );
            }
        }
        assert!(worst(&off) > 1.5 * filter, "{}° and {filter}°", worst(&off));
    }
}

#[test]
fn does_not_mind_how_the_imu_sits() {
    let crooked = Errors {
        crooked: Vector3::new(0.5, -1.2, 0.4),
        ..NONE
    };
    let error = worst(&errors(&LEG, &crooked, [5.0, 20.0], |stands, _| stands));
    assert!(error < 0.6, "{error}°");
}

#[test]
fn finds_out_what_the_gyroscope_reads_too_much() {
    let off = Errors {
        offset: 0.03,
        ..NONE
    };
    let (mut tilt, mut dice) = (FootTilt::new(&hinge(&off), ARM), Dice(4));
    let mut now = None;
    for i in 0..(30.0 * RATE) as usize {
        let time = i as f64 / RATE;
        now = tilt.step(
            &feels(&LEG, &off, time, &mut dice),
            stands(&LEG, time),
            TICK,
        );
    }
    // The rate comes without the offset.
    let (before, after) = (LEG.foot(at(29.997)).1, LEG.foot(at(29.999)).1);
    let rate = (after - before) * RATE;
    let now: Tilted = now.unwrap();
    assert!(
        (f64::from(now.rate) - rate).abs() < 0.015,
        "{} and not {rate}",
        now.rate
    );
    let error = worst(&errors(&LEG, &off, [20.0, 40.0], |stands, _| stands));
    assert!(error < 0.8, "{error}°");
}

#[test]
fn wrong_contact_does_not_throw_it_off() {
    let off = Errors {
        offset: 0.01,
        arm: [ARM[0] - 0.02, ARM[1] + 0.01],
        ..NONE
    };
    // Dirt on the lidar: always on the floor. No floor at all. And 0.1 s of nonsense in each stride.
    let always = worst(&errors(&LEG, &off, [10.0, 60.0], |_, _| 1.0));
    assert!(always < 4.0, "always: {always}°");
    let never = worst(&errors(&LEG, &off, [10.0, 60.0], |_, _| 0.0));
    assert!(never < 6.0, "never: {never}°");
    let bursts = worst(&errors(&LEG, &off, [10.0, 60.0], |stands, time| {
        if time.rem_euclid(ROLLS[3]) < 0.1 {
            1.0 - stands
        } else {
            stands
        }
    }));
    assert!(bursts < 3.0, "bursts: {bursts}°");
}

#[test]
fn says_what_pushes_the_foot_without_gravity() {
    let (mut tilt, mut dice, mut most) = (FootTilt::new(&hinge(&NONE), ARM), Dice(4), 0.0_f64);
    let quiet = Errors { noise: 0.0, ..NONE };
    for i in 0..(12.0 * RATE) as usize {
        let time = i as f64 / RATE;
        let now = tilt
            .step(
                &feels(&LEG, &quiet, time, &mut dice),
                stands(&LEG, time),
                TICK,
            )
            .unwrap();
        if time < 5.0 {
            continue;
        }
        // Where the IMU is, a moment ago, now and in a moment.
        let place = |time: f64| {
            let ([x, z], tilt, _) = LEG.foot(at(time));
            let (sin, cos) = tilt.sin_cos();
            [x + 0.06 * cos + 0.06 * sin, z + 0.06 * sin - 0.06 * cos]
        };
        let h = 1e-4;
        let [before, here, after] = [-h, 0.0, h].map(|more| place(time + more));
        for k in 0..2 {
            let truth = (before[k] + after[k] - 2.0 * here[k]) / (h * h);
            most = most.max((f64::from(now.push[k]) - truth).abs());
        }
    }
    assert!(most < 0.25, "{most} m/s²");
}

#[test]
fn bad_readings_give_nothing_and_change_nothing() {
    let (mut tilt, mut dice) = (FootTilt::new(&hinge(&NONE), ARM), Dice(4));
    for i in 0..1000 {
        tilt.step(
            &feels(&LEG, &NONE, f64::from(i) / RATE, &mut dice),
            1.0,
            TICK,
        );
    }
    let (good, before) = (feels(&LEG, &NONE, 2.0, &mut dice), tilt);
    for bad in [f32::NAN, f32::INFINITY] {
        let (mut gyro, mut accel) = (good, good);
        gyro.gyro.y = bad;
        accel.accel.x = bad;
        for (imu, stands, time) in [
            (gyro, 1.0, TICK),
            (accel, 1.0, TICK),
            (good, bad, TICK),
            (good, 1.0, Elapsed::seconds(bad)),
        ] {
            assert_eq!(tilt.step(&imu, stands, time), None);
            assert_eq!(tilt, before);
        }
    }
    assert!(tilt.step(&good, 1.0, TICK).is_some());
}

#[test]
fn an_imu_that_sits_crooked_is_fine_after_somebody_stood_and_after_a_gap_it_finds_up_again() {
    let mut dice = Dice(4);
    // The IMU sits 3° off from the drawing.
    let off = Errors {
        crooked: Vector3::new(0.0, 0.05, 0.0),
        ..NONE
    };
    let mut ankle = JointAngle::new(hinge(&NONE));
    for i in 0..450 {
        let imu = feels(&LEG, &off, f64::from(i) / RATE, &mut dice);
        ankle.step(&[imu; 2], TICK);
    }
    assert!(ankle.stand());
    let mut tilt = FootTilt::new(&ankle.hinge(), ARM);
    assert_eq!(tilt.angle(), None);
    let mut worst = [0.0_f64; 2];
    for i in 450..15_000 {
        let time = f64::from(i) / RATE;
        // It misses 0.4 s in the middle of a walk.
        if (7000..7200).contains(&i) {
            continue;
        }
        let gap = if i == 7200 {
            Elapsed::seconds(0.402)
        } else {
            TICK
        };
        let now = tilt
            .step(&feels(&LEG, &off, time, &mut dice), stands(&LEG, time), gap)
            .unwrap();
        let error = (f64::from(now.angle) - LEG.foot(at(time)).1)
            .to_degrees()
            .abs();
        match i {
            2500..7000 => worst[0] = worst[0].max(error),
            9000.. => worst[1] = worst[1].max(error),
            _ => {}
        }
    }
    assert!(worst.iter().all(|worst| *worst < 0.7), "{worst:?}°");
}

/// The largest error in ° after 10 s for somebody on the toes, if the ball seems to stand like this.
fn worst_on_toes(says: impl Fn(f32) -> f32) -> f64 {
    let toes = Toes {
        arm: ARM.map(f64::from),
    };
    let (mut tilt, mut dice, mut worst) = (FootTilt::new(&hinge(&NONE), ARM), Dice(4), 0.0_f64);
    for i in 0..20_000 {
        let time = f64::from(i) / RATE;
        let Imu { gyro, accel } = toes.imu(time);
        let imu = Imu {
            gyro: (gyro - Vector3::y() * 0.01).map(|x| (x + 0.002 * dice.noise()) as f32),
            accel: accel.map(|x| (x + 0.03 * dice.noise()) as f32),
        };
        let stands = if Toes::stands(time) { 1.0 } else { 0.0 };
        let now = tilt.step(&imu, says(stands), TICK).unwrap();
        if time > 10.0 {
            let error = f64::from(now.angle) - Toes::ball(time).1;
            worst = worst.max(error.to_degrees().abs());
        }
    }
    worst
}

#[test]
fn a_foot_that_is_never_flat_shows_its_tilt_by_the_ball_that_stands() {
    let exact = worst_on_toes(|stands| stands);
    assert!(exact < 0.5, "{exact}°");
    // Without the floor, there is only gravity, and that is never alone here.
    let never = worst_on_toes(|_| 0.0);
    assert!(never > 3.0 * exact && never < 15.0, "{never}°");
}

#[test]
fn the_less_surely_the_ball_stands_the_less_it_counts() {
    let error = |sure: f32| worst_on_toes(|stands| stands * sure);
    let errors = [1.0, 0.1, 0.03, 0.0].map(error);
    assert!(errors.is_sorted(), "{errors:?}°");
    assert!(errors[2] > 1.3 * errors[0], "{errors:?}°");
}

#[test]
fn a_foot_that_slides_over_the_floor_does_not_look_tilted() {
    let (mut tilt, mut dice) = (FootTilt::new(&hinge(&NONE), ARM), Dice(5));
    let (mut worst, mut last) = (0.0_f64, 0.0_f64);
    for i in 0..4000 {
        let time = f64::from(i) / RATE;
        // It stands for 0.2 s, slides 0.6 m forward within 1 s, and stands again. All of it flat on the floor, so the ball seems to stand.
        let s = (time - 0.2).clamp(0.0, 1.0);
        let push = 0.6 * (60.0 * s - 180.0 * s * s + 120.0 * s * s * s);
        let imu = Imu {
            gyro: Vector3::zeros().map(|x: f64| (x + 0.002 * dice.noise()) as f32),
            accel: Vector3::new(push, 0.0, 9.80665).map(|x| (x + 0.03 * dice.noise()) as f32),
        };
        let now = tilt.step(&imu, 1.0, TICK).unwrap();
        last = f64::from(now.angle).to_degrees().abs();
        worst = worst.max(last);
    }
    // Without a doubt about the ball, that is 11°.
    assert!(worst < 6.0 && last < 0.5, "{worst}°, at last {last}°");
}
