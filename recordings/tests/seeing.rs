//! The whole controller with a lidar and no sensor below the foot, on a foot that rolls over a level floor.

use outrigger::{
    ankle::Hinge,
    floor::Foot,
    limits::Limits,
    seeing::Seeing,
    smooth::{Senses, Settings, Smooth},
};
use recordings::made_up::{Dice, ROLLS, Roller, Touch};
use trimline::{imu::Imu, nalgebra::Vector3, skeg::Elapsed};

const LEG: Roller = Roller {
    heel: -0.06,
    ball: 0.135,
    height: 0.083,
    imu: [0.09, -0.033],
    slope: 0.0,
    length: 1.2,
};
const SETTINGS: Settings = Settings {
    kg: 75.0,
    leg: 0.93,
    heel: -0.06,
    ball: 0.135,
    height: 0.083,
    share: 0.15,
    snug: 0.0,
};
const LIMITS: Limits = Limits {
    strongest: 25.0,
    average: 12.0,
    seconds: 20.0,
    rate: 1500.0,
};
const DT: f64 = 0.002;
const STAND: f64 = 2.0;
const EVERY: usize = 15;
const LATE: usize = 17;
/// What the encoder reads with a right angle at the ankle, in rad.
const SQUARE: f32 = 1.3;

fn smooth() -> Smooth {
    let hinge = Hinge {
        on_foot: -Vector3::y(),
        on_shank: -Vector3::y(),
        foot_up: Vector3::z(),
        shank_up: Vector3::z(),
    };
    Smooth::new(hinge, SETTINGS, LIMITS)
}

fn seeing() -> Seeing {
    let foot = Foot {
        imu: [0.09, -0.033],
        ball: [0.135, -0.083],
        from: 0.12,
    };
    Seeing::new(smooth(), foot)
}

/// Where in its stride the leg is. It stands with a flat foot and an upright shank first.
fn at(time: f64) -> f64 {
    0.25 + (time - STAND).max(0.0)
}

fn senses(time: f64, dice: &mut Dice) -> ([Imu<f32>; 2], f32) {
    let still = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, 0.0, 9.81),
    };
    let imus = if time < STAND {
        [still; 2]
    } else {
        LEG.imus(at(time))
    };
    let bend = LEG.foot(at(time)).1 + LEG.lean(at(time));
    (
        imus.map(|imu| Imu {
            gyro: imu.gyro.map(|x| (x + 0.002 * dice.noise()) as f32),
            accel: imu.accel.map(|x| (x + 0.02 * dice.noise()) as f32),
        }),
        SQUARE + if time < STAND { 0.0 } else { bend as f32 },
    )
}

/// What the lidar on the shank sees of a level floor: 24 rows from 17° to 72° below straight ahead, with 8 mm of noise.
fn picture(time: f64, dice: &mut Dice) -> Vec<[f32; 2]> {
    let height = LEG.foot(at(time)).0[1];
    let tilt = if time < STAND {
        0.0
    } else {
        -LEG.lean(at(time))
    };
    let (sin, cos) = tilt.sin_cos();
    let up = |[x, z]: [f64; 2]| x * sin + z * cos;
    (0..24 * 6)
        .filter_map(|zone| {
            let down = 0.305 + 0.04 * f64::from(zone / 6);
            let way = [down.cos(), -down.sin()];
            let far = -(height + up([0.07, 0.38])) / up(way);
            let far = far + 0.008 * dice.noise();
            (0.05..2.0)
                .contains(&far)
                .then_some([0.07 + far * way[0], 0.38 + far * way[1]].map(|x| x as f32))
        })
        .collect()
}

/// Torque and trust of the lidar and of a perfect distance sensor, for each moment. `sees` says when there are pictures.
fn walk(seconds: f64, sees: impl Fn(f64) -> bool) -> Vec<[(f32, f32); 2]> {
    let (mut lidar, mut below, mut dice) = (seeing(), smooth(), Dice(6));
    (0..((STAND + seconds) / DT) as usize)
        .map(|i| {
            let time = i as f64 * DT;
            let (imus, encoder) = senses(time, &mut dice);
            // The other foot stands whenever this one is in the air.
            let other = Some(if LEG.foot(at(time)).2 == Touch::Air {
                1.0
            } else {
                0.0
            });
            let distance = Some((0.05 + LEG.gap(at(time), LEG.ball)) as f32);
            let step = Elapsed::seconds(DT as f32);
            let one = lidar.step(&imus, encoder, other, step).unwrap();
            let two = below
                .step(
                    &Senses {
                        imus,
                        encoder,
                        distance,
                        other,
                    },
                    step,
                )
                .unwrap();
            if i > LATE && i % EVERY == 0 && sees(time) {
                lidar.see(&picture(time - LATE as f64 * DT, &mut dice), LATE);
            }
            if i == 500 {
                assert!(lidar.stand_square(SQUARE) && below.stand_square(SQUARE));
            }
            [(one.torque, one.trust), (two.torque, two.trust)]
        })
        .collect()
}

#[test]
fn pushes_like_with_a_perfect_distance_sensor() {
    let answers = walk(15.0, |_| true);
    let late = &answers[3500..];
    let [mut both, mut one, mut two] = [0.0; 3];
    for [(lidar, trust), (below, _)] in late {
        assert!(*trust > 0.9, "{trust}");
        both += lidar * below;
        one += lidar * lidar;
        two += below * below;
    }
    let (shape, size) = (both / (one * two).sqrt(), both / two);
    assert!(
        shape > 0.97 && (size - 1.0).abs() < 0.1,
        "{shape} {size} times"
    );
}

#[test]
fn does_not_push_in_the_air() {
    let answers = walk(15.0, |_| true);
    for (i, [(torque, _), _]) in answers.iter().enumerate().skip(3500) {
        // In the middle of the swing.
        let t = at(i as f64 * DT).rem_euclid(ROLLS[3]);
        assert!(
            !(0.75..0.95).contains(&t) || torque.abs() < 0.5,
            "{torque} at {t}"
        );
    }
}

#[test]
fn nobody_can_stand_without_a_picture() {
    let (mut device, mut dice) = (seeing(), Dice(6));
    for i in 0..500 {
        let (imus, encoder) = senses(f64::from(i) * DT, &mut dice);
        let answer = device.step(&imus, encoder, Some(1.0), Elapsed::seconds(DT as f32));
        assert_eq!(answer.unwrap().torque, 0.0);
    }
    assert!(!device.stand_square(SQUARE));
}

#[test]
fn lets_go_if_the_pictures_stop() {
    let answers = walk(12.0, |time| time < 8.0);
    assert!(
        answers[3000..4000]
            .iter()
            .any(|[(torque, _), _]| *torque > 5.0)
    );
    for [(torque, trust), _] in &answers[4500..] {
        assert!(torque.abs() < 0.01 && *trust == 0.0, "{torque} {trust}");
    }
}

#[test]
fn makes_no_sense_of_a_time_that_is_none() {
    let mut device = seeing();
    let (imus, encoder) = senses(0.0, &mut Dice(6));
    let nothing = device.step(&imus, encoder, None, Elapsed::seconds(f32::NAN));
    assert_eq!(nothing, None);
}

#[test]
fn whatever_happened_before_somebody_stands_does_not_matter() {
    let (mut device, mut dice) = (seeing(), Dice(6));
    for i in 0..4500 {
        let time = i as f64 * DT;
        let (mut imus, encoder) = senses(time, &mut dice);
        if (250..450).contains(&i) {
            // Somebody handles the device, so it gets carried up by a meter or so.
            imus[0].accel.z += 12.0;
        }
        let other = Some(if LEG.foot(at(time)).2 == Touch::Air {
            1.0
        } else {
            0.0
        });
        let answer = device.step(&imus, encoder, other, Elapsed::seconds(DT as f32));
        if i > LATE && i % EVERY == 0 && !(260..485).contains(&i) {
            device.see(&picture(time - LATE as f64 * DT, &mut dice), LATE);
        }
        if i == 484 {
            // One old picture, so that it may stand.
            device.see(&picture(0.0, &mut dice), LATE);
        }
        if i == 485 {
            assert!(device.stand_square(SQUARE));
        }
        if i > 485 && time < STAND {
            let gap = device.floor().gap().unwrap();
            assert!(gap.abs() < 0.003, "{gap}");
        }
        // In the middle of a swing, nothing holds.
        if time > STAND && (0.75..0.95).contains(&at(time).rem_euclid(ROLLS[3])) {
            let hold = answer.unwrap().hold.unwrap();
            assert!(hold < 0.05, "{hold} at {time}");
        }
    }
}

#[test]
fn finds_its_way_after_a_gap_in_time() {
    // The board loses 0.2 s just as the toes leave the floor.
    let (mut device, mut dice) = (seeing(), Dice(6));
    let (mut time, mut since) = (0.0, 0);
    let mut lost = false;
    for i in 0..6500 {
        let mut step = DT;
        if !lost && time > 7.0 && (0.645..0.65).contains(&at(time).rem_euclid(ROLLS[3])) {
            (step, lost) = (0.2, true);
        }
        time += step;
        let (imus, encoder) = senses(time, &mut dice);
        let other = Some(if LEG.foot(at(time)).2 == Touch::Air {
            1.0
        } else {
            0.0
        });
        let answer = device
            .step(&imus, encoder, other, Elapsed::seconds(step as f32))
            .unwrap();
        if i > LATE && i % EVERY == 0 {
            device.see(&picture(time - LATE as f64 * DT, &mut dice), LATE);
        }
        if i == 500 {
            assert!(device.stand_square(SQUARE));
        }
        since += usize::from(lost);
        // The ground is level all the time. As long as nobody knows the tilt, it may look steep, but then there is no trust.
        let ground = device.smooth().ground();
        assert!(
            ground.abs() < 0.2 || answer.trust < 0.1,
            "{ground} at {time}"
        );
        // Nobody knows how the foot is tilted until it is calm for the first time. It must not push by a wrong tilt.
        let tilt = f64::from(device.smooth().tilts().map_or(0.0, |tilts| tilts[0]));
        if since > 50 && (tilt - LEG.foot(at(time)).1).abs() > 0.2 {
            assert!(answer.trust < 0.5, "{} at {time}", answer.trust);
        }
        if since > 2000 {
            assert!(
                (tilt - LEG.foot(at(time)).1).abs() < 0.03,
                "{tilt} at {time}"
            );
        }
        if since > 3000 {
            assert!(answer.trust > 0.9, "{} at {time}", answer.trust);
        }
    }
    assert!(lost);
}

/// One picture of a level floor by somebody who stands with a flat foot and the shank this far forward, in rad. The lidar really leans back by `slipped`.
fn level(lean: f64, slipped: f64, dice: &mut Dice) -> Vec<[f32; 2]> {
    let (sin, cos) = lean.sin_cos();
    let above = 0.38 * cos - 0.07 * sin + 0.083;
    (0..24 * 6)
        .map(|zone| {
            let down = 0.305 + 0.04 * f64::from(zone / 6);
            let far = above / (down + lean - slipped).sin() + 0.008 * dice.noise();
            [0.07 + far * down.cos(), 0.38 - far * down.sin()].map(|x| x as f32)
        })
        .collect()
}

/// How far the board thinks that the lidar leans back after somebody stood still on a level floor, each time with the shank this far forward, in rad.
/// The lidar really leans back by `slipped`.
fn learned(leans: &[f64], slipped: f64) -> f32 {
    let (mut seeing, mut dice) = (seeing(), Dice(8));
    for lean in leans {
        let (sin, cos) = lean.sin_cos();
        let up = Vector3::new(0.0, 0.0, 9.81);
        let shank = Vector3::new(-9.81 * sin, 0.0, 9.81 * cos);
        let imus = [up, shank].map(|accel| Imu {
            gyro: Vector3::zeros(),
            accel: accel.map(|x| x as f32),
        });
        for i in 0..1000 {
            let encoder = SQUARE + *lean as f32;
            let answer = seeing.step(&imus, encoder, Some(1.0), Elapsed::seconds(DT as f32));
            assert!(answer.is_some());
            if i % EVERY == 0 {
                seeing.see(&level(*lean, slipped, &mut dice), LATE);
            }
        }
        assert!(seeing.stand_square(SQUARE));
    }
    seeing.smooth().lean()
}

#[test]
fn bent_knees_are_no_lidar_that_leans() {
    for slipped in [0.0, 0.035] {
        for leans in [
            &[0.0][..],
            &[0.3],
            &[-0.1],
            &[0.3, 0.3],
            &[0.0, 0.3],
            &[0.3, 0.0],
        ] {
            let lean = learned(leans, slipped);
            assert!(
                (lean - slipped as f32).abs() < 0.012,
                "{leans:?}: {lean} and not {slipped}"
            );
        }
    }
}

#[test]
fn a_late_picture_after_standing_with_bent_knees_shows_no_step() {
    let mut last = 0.0_f32;
    for lean in [0.0_f64, 0.3] {
        let (mut seeing, mut dice) = (seeing(), Dice(8));
        let (sin, cos) = lean.sin_cos();
        let shank = Vector3::new(-9.81 * sin, 0.0, 9.81 * cos);
        let imus = [Vector3::new(0.0, 0.0, 9.81), shank].map(|accel| Imu {
            gyro: Vector3::zeros(),
            accel: accel.map(|x| x as f32),
        });
        for i in 0..1010 {
            let step = Elapsed::seconds(DT as f32);
            seeing.step(&imus, SQUARE + lean as f32, Some(1.0), step);
            if i == 1000 {
                assert!(seeing.stand_square(SQUARE));
            }
            // The last one was taken before somebody stood, and comes after that.
            if i % EVERY == 0 || i == 1009 {
                seeing.see(&level(lean, 0.0, &mut dice), LATE);
            }
        }
        last = last.max(seeing.smooth().rise());
    }
    assert!(last < 0.015, "{last}");
}

/// The largest error of the tilt of the foot, in °, from 10 s on: with the lidar, and with a perfect distance sensor but only calm moments.
/// `change` breaks readings.
fn worst_tilts(change: impl Fn(&mut [Imu<f32>; 2], f64)) -> [f64; 2] {
    let (mut lidar, mut below, mut dice) = (seeing(), smooth(), Dice(9));
    let mut worst = [0.0_f64; 2];
    for i in 0..10_000 {
        let time = f64::from(i) * DT;
        let (mut imus, encoder) = senses(time, &mut dice);
        // No gyroscope is without this, and nobody tells the controller.
        imus[0].gyro.y += 0.01;
        change(&mut imus, time);
        let distance = Some((0.05 + LEG.gap(at(time), LEG.ball)) as f32);
        let step = Elapsed::seconds(DT as f32);
        lidar.step(&imus, encoder, Some(1.0), step).unwrap();
        let senses = Senses {
            imus,
            encoder,
            distance,
            other: Some(1.0),
        };
        below.step(&senses, step).unwrap();
        if i as usize > LATE && (i as usize).is_multiple_of(EVERY) {
            lidar.see(&picture(time - LATE as f64 * DT, &mut dice), LATE);
        }
        if i == 500 {
            assert!(lidar.stand_square(SQUARE) && below.stand_square(SQUARE));
        }
        if time > 10.0 {
            let tilt = LEG.foot(at(time)).1;
            for (worst, smooth) in worst.iter_mut().zip([lidar.smooth(), &below]) {
                let error = f64::from(smooth.tilts().unwrap()[0]) - tilt;
                *worst = worst.max(error.to_degrees().abs());
            }
        }
    }
    worst
}

#[test]
fn the_floor_shows_how_the_foot_is_tilted() {
    let [floor, calm] = worst_tilts(|_, _| {});
    assert!(floor < 0.6 && floor < 0.75 * calm, "{floor}° and {calm}°");
}

#[test]
fn knows_the_tilt_again_after_bad_readings_of_the_foot() {
    // One reading in the middle of a swing, some, and then none for 0.3 s. Either only the accelerometer fails, or the whole IMU.
    for missing in [0.002, 0.05, 0.3] {
        for all in [false, true] {
            let [floor, calm] = worst_tilts(|imus, time| {
                if (6.95..6.95 + missing).contains(&time) {
                    imus[0].accel.x = f32::NAN;
                    if all {
                        imus[0].gyro.y = f32::NAN;
                    }
                }
            });
            // Without a gyroscope for that long, nobody knows how far it turned.
            let most = if all && missing > 0.1 { 2.0 } else { 0.6 };
            assert!(
                floor < most && calm < 1.5,
                "{floor}° and {calm}° after {missing} s, {all}"
            );
        }
    }
}

#[test]
fn trusts_less_in_a_bus_that_brakes() {
    // The accelerometer cannot tell that from a tilt of 19°, but the gyroscope and the floor say that nothing turned.
    let (mut device, mut dice) = (seeing(), Dice(9));
    let (mut before, mut least, mut late) = (1.0_f32, 1.0_f32, 1.0_f32);
    for i in 0..13_000 {
        let (mut imus, encoder) = senses(0.0, &mut dice);
        if (5000..6000).contains(&i) {
            for imu in &mut imus {
                imu.accel.x -= 3.3;
            }
        }
        let step = Elapsed::seconds(DT as f32);
        let trust = device.step(&imus, encoder, Some(1.0), step).unwrap().trust;
        if i > LATE && i % EVERY == 0 {
            device.see(&picture(0.0, &mut dice), LATE);
        }
        if i == 500 {
            assert!(device.stand_square(SQUARE));
        }
        match i {
            4000..5000 => before = before.min(trust),
            5000..6500 => least = least.min(trust),
            11_000.. => late = late.min(trust),
            _ => {}
        }
    }
    assert!(
        before > 0.9 && least < 0.8 && late > 0.9,
        "{before}, {least}, {late}"
    );
}

#[test]
fn an_accelerometer_that_fails_in_a_swing_does_not_confuse_the_tilt() {
    // The gyroscope goes on, so nothing is lost but how fast the foot flies.
    for from in 0..8 {
        let (mut device, mut dice) = (seeing(), Dice(9));
        let start = 3300 + 25 * from;
        for i in 0..4500 {
            let time = f64::from(i) * DT;
            let (mut imus, encoder) = senses(time, &mut dice);
            if (start..start + 150).contains(&i) {
                imus[0].accel.x = f32::NAN;
            }
            let step = Elapsed::seconds(DT as f32);
            device.step(&imus, encoder, Some(1.0), step).unwrap();
            if i as usize > LATE && (i as usize).is_multiple_of(EVERY) {
                device.see(&picture(time - LATE as f64 * DT, &mut dice), LATE);
            }
            if i == 500 {
                assert!(device.stand_square(SQUARE));
            }
            if i > start {
                let error = f64::from(device.smooth().tilts().unwrap()[0]) - LEG.foot(at(time)).1;
                assert!(error.abs() < 0.05, "{error} at {time}, from {start}");
            }
        }
    }
}
