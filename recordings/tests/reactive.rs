//! The controller that only looks at what the floor does now.

use outrigger::{
    ankle::Hinge,
    limits::Limits,
    moment::Correction,
    reactive::{Answer, Reactive, Senses, Settings},
};
use recordings::made_up::{Dice, Leg, TOE_OFF, Walker};
use trimline::{imu::Imu, nalgebra::Vector3, skeg::Elapsed};

const PLACES: [f32; 4] = [-0.05, 0.01, 0.07, 0.13];
const LIMITS: Limits = Limits {
    strongest: 25.0,
    average: 10.0,
    seconds: 20.0,
    rate: 500.0,
};
const SETTINGS: Settings = Settings {
    kg: 75.0,
    height: 0.08,
    share: 0.15,
    snug: 0.0,
    wiggle: 0.0,
    correction: Correction([0.0; 8]),
};
const DT: f64 = 0.002;

/// Everything about one moment: what the sensors read, and the true torque in N·m.
#[derive(Clone, Copy)]
struct Moment {
    senses: Senses<4>,
    truth: f64,
    on_floor: bool,
}

/// How hard the floor pushes straight up, in N/kg, and the middle of the push along the sole, in m.
fn push(phase: f64) -> (f64, f64) {
    if phase >= TOE_OFF {
        return (0.0, 0.0);
    }
    let x = phase / TOE_OFF;
    (10.5 * (1.0 - (2.0 * x - 1.0).powi(8)), -0.04 + 0.16 * x)
}

fn moment(leg: Leg, imus: [Imu<f64>; 2], (force, place): (f64, f64), dice: &mut Dice) -> Moment {
    let (sin, cos) = leg.foot.sin_cos();
    let at = (place + 0.05) / 0.06;
    let cell = (at.max(0.0) as usize).min(2);
    let mut insole = [0.0_f32; 4];
    // An insole reads 100 for each N/kg here.
    insole[cell] = (100.0 * force * cos * (1.0 - (at - cell as f64))) as f32;
    insole[cell + 1] = (100.0 * force * cos * (at - cell as f64)) as f32;
    let mut noisy = |v: Vector3<f64>, size: f64| v.map(|x| (x + size * dice.noise()) as f32);
    let senses = Senses {
        imus: imus.map(|imu| Imu {
            gyro: noisy(imu.gyro, 0.002),
            accel: noisy(imu.accel, 0.02),
        }),
        insole,
        // Where 0 of the encoder is, nobody knows.
        encoder: (leg.foot - leg.shank + 1.3) as f32,
        other: None,
    };
    Moment {
        senses,
        truth: 75.0 * force * (place * cos + 0.08 * sin),
        on_floor: force > 0.0,
    }
}

/// Stands for 2 s, so that everybody knows where 0 is, and walks for so many s.
fn walk(walker: Walker, seconds: f64) -> Vec<Moment> {
    let mut dice = Dice(5);
    let still = Leg {
        foot: 0.0,
        shank: 0.0,
        foot_rate: 0.0,
        shank_rate: 0.0,
    };
    let upright = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, 0.0, 9.81),
    };
    let mut all: Vec<_> = (0..1000)
        .map(|_| moment(still, [upright; 2], (4.905, 0.05), &mut dice))
        .collect();
    all.extend((0..(seconds / DT) as u32).map(|i| {
        let time = f64::from(i) * DT;
        moment(
            walker.leg(time),
            walker.imus(time),
            push((time / walker.stride).rem_euclid(1.0)),
            &mut dice,
        )
    }));
    all
}

const BRISK: Walker = Walker {
    stride: 1.1,
    size: 0.8,
};

fn device(settings: Settings) -> Reactive<4> {
    let hinge = Hinge {
        on_foot: -Vector3::y(),
        on_shank: -Vector3::y(),
        foot_up: Vector3::z(),
        shank_up: Vector3::z(),
    };
    Reactive::new(hinge, PLACES, 0.01, settings, LIMITS)
}

fn answers(settings: Settings, moments: &[Moment]) -> Vec<Answer> {
    let mut device = device(settings);
    moments
        .iter()
        .enumerate()
        .map(|(i, moment)| {
            let answer = device
                .step(&moment.senses, Elapsed::seconds(DT as f32))
                .unwrap();
            if i == 400 {
                assert!(device.stand());
            }
            answer
        })
        .collect()
}

#[test]
fn gives_its_share_of_the_true_torque() {
    let moments = walk(BRISK, 10.0);
    let answers = answers(SETTINGS, &moments);
    let mut squares = (0.0, 0.0);
    for (moment, answer) in moments.iter().zip(&answers).skip(2500) {
        assert!(answer.doubts.sure(), "{:?}", answer.doubts);
        let truth = if moment.on_floor {
            0.15 * moment.truth.max(0.0)
        } else {
            0.0
        };
        squares.0 += (f64::from(answer.torque) - truth).powi(2);
        squares.1 += truth.powi(2);
    }
    let error = (squares.0 / squares.1).sqrt();
    // The insole and the motor are a bit late. That is most of it.
    assert!(error < 0.2, "{error}");
}

#[test]
fn does_not_push_in_the_air() {
    let moments = walk(BRISK, 10.0);
    let answers = answers(SETTINGS, &moments);
    let late = 25; // 50 ms, until the insole and the motor have let go
    for i in 2500 + late..moments.len() {
        if moments[i - late..=i].iter().all(|moment| !moment.on_floor) {
            assert_eq!(answers[i].torque, 0.0, "at {i}");
        }
    }
}

#[test]
fn helps_a_person_who_only_stands() {
    // Nothing here ever was a step.
    let answers = answers(SETTINGS, &walk(BRISK, 0.0));
    let truth = 0.15 * 75.0 * 4.905 * 0.05;
    assert!(
        (answers.last().unwrap().torque - truth as f32).abs() < 0.1,
        "{:?}",
        answers.last()
    );
    // It has to be sure for a second first.
    assert!(answers[..850].iter().all(|answer| answer.torque == 0.0));
}

#[test]
fn a_new_movement_is_no_reason_to_stop() {
    // It stops in the middle of a step, for 3 s, and goes on. No phase of a step fits that.
    let mut moments = walk(BRISK, 5.0);
    let (rest, still) = (moments.split_off(3150), moments[3149]);
    let mut held = still;
    held.senses.imus = held.senses.imus.map(|imu| Imu {
        gyro: imu.gyro * 0.0,
        accel: imu.accel,
    });
    moments.extend(std::iter::repeat_n(held, 1500));
    moments.extend(rest);
    let answers = answers(SETTINGS, &moments);
    assert!(answers[2500..].iter().all(|answer| answer.doubts.sure()));
    let truth = (0.15 * still.truth.max(0.0)) as f32;
    assert!(
        (answers[4600].torque - truth).abs() < 0.15 * truth + 0.3,
        "{} instead of {truth}",
        answers[4600].torque
    );
}

/// Breaks something at 6 s for 2 s. Gives how long it still pushes, in s, and checks that it comes back.
fn breaks(change: impl Fn(&mut Senses<4>)) -> f64 {
    let mut moments = walk(BRISK, 14.0);
    for moment in &mut moments[3000..4000] {
        change(&mut moment.senses);
    }
    let answers = answers(SETTINGS, &moments);
    assert!(answers[2900].doubts.sure() && answers.last().unwrap().doubts.sure());
    let after = answers[3000..4450]
        .iter()
        .rposition(|answer| answer.torque != 0.0);
    after.map_or(0.0, |last| last as f64 * DT)
}

#[test]
fn lets_go_if_something_breaks() {
    assert!(breaks(|senses| senses.insole[1] = f32::NAN) <= 0.06);
    assert!(breaks(|senses| senses.imus[0].gyro.y = f32::INFINITY) <= 0.06);
    assert!(breaks(|senses| senses.imus[1].gyro.x = f32::NAN) <= 0.06);
    assert!(breaks(|senses| senses.encoder = f32::NAN) <= 0.06);
    // The encoder slips on its shaft by 15°.
    assert!(breaks(|senses| senses.encoder += 0.26) <= 0.12);
    // The insole hangs at what it read last. The foot tells within one stride.
    assert!(breaks(|senses| senses.insole = [0.0, 300.0, 400.0, 0.0]) <= 1.2);
}

#[test]
fn makes_no_sense_of_bad_settings() {
    for bad in [f32::NAN, f32::INFINITY, -1.0] {
        for settings in [
            Settings {
                kg: bad,
                ..SETTINGS
            },
            Settings {
                share: bad,
                ..SETTINGS
            },
            Settings {
                height: bad,
                ..SETTINGS
            },
        ] {
            assert!(
                answers(settings, &walk(BRISK, 3.0))
                    .iter()
                    .all(|answer| answer.torque == 0.0),
                "{settings:?}"
            );
        }
    }
    // More than half would leave the calf less than the motor does, and the floor would answer to the motor more than to the person.
    let all = answers(
        Settings {
            share: 5.0,
            ..SETTINGS
        },
        &walk(BRISK, 0.0),
    );
    assert!(all.last().unwrap().torque <= 0.5 * 75.0 * 4.905 * 0.05 + 0.1);
}

#[test]
fn bad_time_gives_nothing() {
    let mut device = device(SETTINGS);
    let senses = walk(BRISK, 0.0)[0].senses;
    assert!(device.step(&senses, Elapsed::seconds(f32::NAN)).is_none());
    assert!(!device.stand());
}

#[test]
fn never_pushes_before_it_knows_where_zero_is() {
    let mut device = device(SETTINGS);
    for moment in walk(BRISK, 5.0) {
        let answer = device
            .step(&moment.senses, Elapsed::seconds(DT as f32))
            .unwrap();
        assert_eq!(answer.torque, 0.0);
    }
}

#[test]
fn it_does_not_matter_how_the_shank_is_held_while_standing() {
    // The knees are bent, so the shank leans by 23°, and the encoder says so as well.
    let moments: Vec<_> = walk(BRISK, 0.0)
        .into_iter()
        .map(|mut moment| {
            moment.senses.imus[1].accel = Vector3::new(-3.82, 0.0, 9.04);
            moment.senses.encoder += 0.4;
            moment
        })
        .collect();
    // Long enough for the slow check to notice, if it had learned the wrong 0.
    let moments = moments.repeat(4);
    let answers = answers(SETTINGS, &moments);
    let last = answers.last().unwrap();
    assert!(last.doubts.sure(), "{last:?}");
    assert!((last.torque - 0.15 * 75.0 * 4.905 * 0.05).abs() < 0.1);
}

#[test]
fn says_what_is_wrong() {
    let mut moments = walk(BRISK, 3.0);
    moments[2200].senses.imus[1].gyro.x = f32::NAN;
    assert!(answers(SETTINGS, &moments)[2200].doubts.nonsense);
    // Two feet that carry only 60 % of the person.
    let mut moments = walk(BRISK, 0.0);
    for moment in &mut moments {
        moment.senses.other = Some(1.0);
    }
    moments.extend(moments.clone());
    let answers = answers(SETTINGS, &moments);
    let last = answers.last().unwrap();
    assert!(last.doubts.weight && last.torque == 0.0);
}

#[test]
fn keeps_the_cuff_snug_on_the_floor_only() {
    let moments = walk(BRISK, 5.0);
    let snug = Settings {
        snug: 1.5,
        ..SETTINGS
    };
    let answers = answers(snug, &moments);
    for i in 2500..moments.len() {
        let stays = |on_floor: bool| {
            let before = &moments[i - 25..=i];
            before.iter().all(|moment| moment.on_floor == on_floor)
        };
        let torque = answers[i].torque;
        assert!(!stays(true) || torque >= 1.49, "{torque} at {i}");
        assert!(!stays(false) || torque == 0.0, "{torque} at {i}");
    }
}

#[test]
fn finds_an_insole_that_reads_too_little() {
    let still = Leg {
        foot: 0.0,
        shank: 0.0,
        foot_rate: 0.0,
        shank_rate: 0.0,
    };
    let upright = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, 0.0, 9.81),
    };
    let wiggles = Settings {
        wiggle: 2.0,
        ..SETTINGS
    };
    for truth in [1.0, 0.6] {
        let (mut device, mut dice) = (device(wiggles), Dice(9));
        let (mut motor, mut calf) = (0.0, 30.0);
        for i in 0..30_000 {
            // Somebody stands and sways. The floor answers to calf and motor together.
            calf += 0.01 * (30.0 + 20.0 * dice.noise() - calf);
            let place = (calf + motor) / (75.0 * 4.905);
            let mut senses = moment(still, [upright; 2], (4.905, place), &mut dice).senses;
            senses.insole = senses.insole.map(|cell| truth * cell);
            let answer = device.step(&senses, Elapsed::seconds(DT as f32)).unwrap();
            motor = f64::from(answer.torque);
            if i == 400 {
                device.stand();
            }
        }
        let (gain, spread) = device.insole_gain().unwrap();
        assert!(
            (gain - truth).abs() < 0.08,
            "{gain} ± {spread} instead of {truth}"
        );
    }
}
