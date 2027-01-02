//! The controller without states: one smooth formula, with a distance sensor.

use outrigger::calf::Felt;
use outrigger::warmth::Warmth;
use outrigger::{
    ahead::Look,
    ankle::Hinge,
    clearance::Clearance,
    footing::arc,
    joint::Places,
    limits::Limits,
    need::Need,
    smooth::{Answer, Senses, Settings, Smooth, push_point},
    swing::Lift,
};
use outrigger_ankle::COOLING;
use recordings::made_up::{Dice, ROLLS, Roller, Toes, Touch, mounted};
use trimline::{
    Rotation,
    imu::{GRAVITY, Imu},
    nalgebra::Vector3,
    skeg::Elapsed,
};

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
/// It stands for so long at first, in s.
const STAND: f64 = 2.0;
const STILL: Imu<f32> = Imu {
    gyro: Vector3::new(0.0, 0.0, 0.0),
    accel: Vector3::new(0.0, 0.0, 9.81),
};

type Pair = [Senses; 2];

/// Where in its stride the first leg is, in s.
fn at(time: f64) -> f64 {
    0.25 + time - STAND
}

/// What both legs read. The second one is half a stride later. Both start with the foot flat.
fn senses(leg: &Roller, time: f64, dice: &mut Dice) -> Pair {
    [0.0, ROLLS[3] / 2.0].map(|later| {
        let still = time < STAND;
        let at = if still { 0.25 } else { at(time) + later };
        let imus = if still {
            [STILL.cast(), STILL.cast()]
        } else {
            leg.imus(at)
        };
        Senses {
            imus: imus.map(|imu| Imu {
                gyro: imu.gyro.map(|x| (x + 0.002 * dice.noise()) as f32),
                accel: imu.accel.map(|x| (x + 0.02 * dice.noise()) as f32),
            }),
            // The shank leans against the foot. Nobody knows where the encoder has its 0.
            encoder: 1.3
                + if still {
                    0.0
                } else {
                    (leg.foot(at).1 + leg.lean(at)) as f32
                },
            // It hangs 5 cm above the sole.
            distance: Some((0.05 + leg.gap(at, leg.ball) + 0.002 * dice.noise()) as f32),
            other: None,
        }
    })
}

/// So that both kinds of IMU readings fit.
trait Cast {
    fn cast(self) -> Imu<f64>;
}

impl Cast for Imu<f32> {
    fn cast(self) -> Imu<f64> {
        Imu {
            gyro: self.gyro.map(f64::from),
            accel: self.accel.map(f64::from),
        }
    }
}

fn hinge() -> Hinge {
    Hinge {
        on_foot: -Vector3::y(),
        on_shank: -Vector3::y(),
        foot_up: Vector3::z(),
        shank_up: Vector3::z(),
    }
}

/// Walks for so many s, and may change what is read. Gives what both devices said.
fn walk(
    settings: Settings,
    leg: &Roller,
    seconds: f64,
    change: impl Fn(&mut Pair, f64),
) -> Vec<[Answer; 2]> {
    walk_with(
        &Smooth::new(hinge(), settings, LIMITS),
        leg,
        seconds,
        change,
    )
}

/// The same with this device on both legs.
fn walk_with(
    device: &Smooth,
    leg: &Roller,
    seconds: f64,
    change: impl Fn(&mut Pair, f64),
) -> Vec<[Answer; 2]> {
    walk_and_look(device, leg, seconds, change, |_| {})
}

/// The same, and shows the device of the first leg after each reading.
fn walk_and_look(
    device: &Smooth,
    leg: &Roller,
    seconds: f64,
    change: impl Fn(&mut Pair, f64),
    look: impl Fn(&Smooth),
) -> Vec<[Answer; 2]> {
    let (mut devices, mut dice) = ([*device; 2], Dice(6));
    let mut holds = [Some(1.0); 2];
    (0..((STAND + seconds) / DT) as usize)
        .map(|i| {
            let time = i as f64 * DT;
            let mut pair = senses(leg, time, &mut dice);
            pair[0].other = holds[1];
            pair[1].other = holds[0];
            change(&mut pair, time);
            let answers = [0, 1].map(|k| {
                devices[k]
                    .step(&pair[k], Elapsed::seconds(DT as f32))
                    .unwrap()
            });
            holds = answers.map(|answer| answer.hold);
            look(&devices[0]);
            if i == 500 {
                assert!(devices.iter_mut().all(Smooth::stand));
            }
            answers
        })
        .collect()
}

/// What the ankle has to hold while only this foot carries, by statics, in N·m. `None` while both feet do or this one flies.
fn truth(leg: &Roller, time: f64) -> Option<f64> {
    let ((_, tilt, touch), other) = (leg.foot(at(time)), leg.foot(at(time) + ROLLS[3] / 2.0).2);
    let place = match touch {
        Touch::Ball => leg.ball,
        Touch::Flat => f64::from(arc(
            leg.lean(at(time)) as f32,
            0.279,
            0.04,
            leg.height as f32,
        ))
        .min(leg.ball),
        _ => return None,
    };
    (other == Touch::Air).then(|| 75.0 * 9.81 * (place * tilt.cos() + leg.height * tilt.sin()))
}

#[test]
fn gives_its_share_of_what_statics_says() {
    for slope in [0.0, 0.12, -0.12] {
        let leg = Roller { slope, ..LEG };
        let answers = walk(SETTINGS, &leg, 12.0, |_, _| {});
        let (mut error, mut size) = (0.0, 0.0);
        for (i, [answer, _]) in answers.iter().enumerate().skip(3000) {
            assert!(answer.trust > 0.95, "{} at {i}", answer.trust);
            if let Some(truth) = truth(&leg, i as f64 * DT) {
                let truth = 0.15 * truth.max(0.0);
                error += (f64::from(answer.torque) - truth).powi(2);
                size += truth * truth;
            }
        }
        let error = (error / size).sqrt();
        assert!(error < 0.25, "{error} at {slope}");
    }
}

#[test]
fn the_push_stays_between_heel_and_ball_and_goes_forward() {
    let at = |lean: f32, up: f32| push_point(&SETTINGS, lean, up);
    for k in -50..50 {
        let x = k as f32 * 0.02;
        for point in [at(x, 0.0), at(0.0, x), at(x, x)] {
            assert!((SETTINGS.heel..=SETTINGS.ball).contains(&point));
        }
        assert!(at(x + 0.02, 0.0) >= at(x, 0.0) && at(0.0, x + 0.02) >= at(0.0, x));
    }
    // Close to the wheel while the foot is flat and the shank upright, and close to the ball when the heel is well up.
    assert!((at(0.0, 0.0) - arc(0.0, 0.279, 0.04, 0.083)).abs() < 0.001);
    assert!((at(0.3, 0.3) - SETTINGS.ball).abs() < 0.02);
}

#[test]
fn never_jumps() {
    // The torque of a calf rises by about 100 N·m in 0.2 s. A share of 15 % of that is 75 N·m/s. Letting go is faster.
    let answers = walk(SETTINGS, &LEG, 30.0, |_, _| {});
    for (i, pair) in answers.windows(6).enumerate() {
        let change = f64::from(pair[5][0].torque - pair[0][0].torque) / (5.0 * DT);
        assert!(change.abs() < 400.0, "{change} N·m/s at {i}");
    }
}

#[test]
fn does_not_push_in_the_air() {
    let answers = walk(SETTINGS, &LEG, 12.0, |_, _| {});
    let flies = |i: usize| LEG.foot(at(i as f64 * DT)).2 == Touch::Air;
    let mut most: f32 = 0.0;
    for (i, [answer, _]) in answers.iter().enumerate().skip(3000) {
        if (i - 60..=i).all(flies) {
            most = most.max(answer.torque);
        }
    }
    assert!(most < 0.5, "{most}");
}

#[test]
fn both_feet_carry_the_person_together() {
    let answers = walk(SETTINGS, &LEG, 12.0, |_, _| {});
    let whole = 75.0 * 9.81 * 0.135;
    // Never more than one person, even if both feet are at their ball.
    for [one, other] in &answers[3000..] {
        let sum = one.needs.unwrap().max(0.0) + other.needs.unwrap().max(0.0);
        assert!(sum < 1.05 * whole, "{sum}");
    }
}

#[test]
fn gives_nothing_while_nothing_moves() {
    let answers = walk(SETTINGS, &LEG, 0.0, |_, _| {});
    assert!(answers.iter().flatten().all(|answer| answer.torque == 0.0));
    let answers = walk(SETTINGS, &LEG, 10.0, |pair, time| {
        if time > 6.0 {
            for senses in pair {
                (senses.imus, senses.encoder, senses.distance) = ([STILL; 2], 1.4, Some(0.05));
            }
        }
    });
    assert!(
        answers[4500..]
            .iter()
            .flatten()
            .all(|answer| answer.torque == 0.0)
    );
}

#[test]
fn does_not_push_with_a_still_foot_in_the_air() {
    let answers = walk(SETTINGS, &LEG, 10.0, |pair, time| {
        if time > 8.3 {
            (pair[0].imus, pair[0].distance) = ([STILL; 2], Some(0.10));
        }
    });
    assert!(
        answers[4300..]
            .iter()
            .all(|[answer, _]| answer.torque < 0.01 && answer.hold == Some(0.0))
    );
}

#[test]
fn needs_every_sensor_before_it_begins() {
    let missing: [fn(&mut Senses); 3] = [
        |senses| senses.distance = None,
        |senses| senses.encoder = f32::NAN,
        |senses| senses.imus[1].gyro.y = f32::NAN,
    ];
    for missing in missing {
        let (mut device, mut dice) = (Smooth::new(hinge(), SETTINGS, LIMITS), Dice(6));
        for i in 0..5000 {
            let [mut mine, _] = senses(&LEG, f64::from(i) * DT, &mut dice);
            mine.other = Some(0.0);
            missing(&mut mine);
            let answer = device.step(&mine, Elapsed::seconds(DT as f32)).unwrap();
            assert_eq!((answer.torque, answer.hold), (0.0, None));
        }
        assert!(!device.stand());
    }
    // Nor does it push if nobody ever told it that the person stands.
    let (mut device, mut dice) = (Smooth::new(hinge(), SETTINGS, LIMITS), Dice(6));
    for i in 0..5000 {
        let [mut mine, _] = senses(&LEG, f64::from(i) * DT, &mut dice);
        mine.other = Some(0.0);
        let answer = device.step(&mine, Elapsed::seconds(DT as f32)).unwrap();
        assert_eq!(answer.torque, 0.0);
    }
}

/// Breaks something of the first leg at 8 s. Gives what both devices said from then on.
fn breaks(change: impl Fn(&mut Senses)) -> Vec<[Answer; 2]> {
    let mut answers = walk(SETTINGS, &LEG, 14.0, |pair, time| {
        if time >= 8.0 {
            change(&mut pair[0]);
        }
    });
    assert!(answers[3900][0].trust > 0.95);
    answers.split_off(4000)
}

/// When the first leg pushed for the last time, in s after something broke.
fn last(answers: &[[Answer; 2]]) -> f64 {
    answers
        .iter()
        .rposition(|[answer, _]| answer.torque > 0.05)
        .map_or(0.0, |last| last as f64 * DT)
}

#[test]
fn lets_go_at_once_without_a_reading() {
    let missing: [fn(&mut Senses); 3] = [
        |senses| senses.imus[0].gyro.y = f32::NAN,
        |senses| senses.imus[1].gyro.y = f32::NAN,
        |senses| senses.encoder = f32::NAN,
    ];
    for missing in missing {
        assert!(last(&breaks(missing)) <= 0.03);
    }
}

#[test]
fn an_accelerometer_that_fails_does_not_make_it_push_for_ever() {
    // The gyroscopes go on alone, and drift.
    let answers = breaks(|senses| senses.imus[0].accel.x = f32::NAN);
    assert!(answers.iter().all(|[answer, _]| answer.torque.is_finite()));
}

#[test]
fn lets_go_softly_if_the_other_device_is_silent_and_comes_back() {
    let answers = walk(SETTINGS, &LEG, 16.0, |pair, time| {
        if (8.0..10.0).contains(&time) {
            pair[0].other = None;
        }
    });
    let trust = |time: f64| answers[(time / DT).round() as usize][0].trust;
    // It does not mind a short silence, and then fades.
    assert!(trust(8.2) > 0.95);
    assert!((1..500).all(|i| trust(8.2 + f64::from(i) * DT) <= trust(8.2 + f64::from(i - 1) * DT)));
    let drops =
        (0..400).map(|i| trust(8.2 + f64::from(i) * DT) - trust(8.2 + f64::from(i + 1) * DT));
    assert!(drops.fold(0.0, f32::max) < 0.03);
    assert_eq!(trust(8.9), 0.0);
    assert!(trust(9.9) == 0.0 && trust(15.5) > 0.95);
}

#[test]
fn the_other_device_lets_go_as_well_but_softly() {
    let answers = breaks(|senses| senses.encoder = f32::NAN);
    let trust = |time: f64| answers[(time / DT).round() as usize][1].trust;
    assert!(trust(0.2) > 0.7 && trust(0.9) == 0.0);
}

#[test]
fn notices_sensors_that_contradict_each_other() {
    // The encoder hangs.
    let hangs = last(&breaks(|senses| senses.encoder = 1.3));
    assert!(hangs <= 1.2, "{hangs}");
    // The IMU on the foot hangs.
    let hangs = last(&breaks(|senses| senses.imus[0] = STILL));
    assert!(hangs <= 1.2, "{hangs}");
    // The IMU on the foot has slipped by 25°.
    let (sin, cos) = 25_f32.to_radians().sin_cos();
    let slipped = breaks(|senses| {
        let accel = senses.imus[0].accel;
        senses.imus[0].accel = Vector3::new(
            cos * accel.x + sin * accel.z,
            accel.y,
            cos * accel.z - sin * accel.x,
        );
    });
    assert!(last(&slipped) <= 4.0, "{}", last(&slipped));
}

#[test]
fn a_distance_sensor_that_fails_does_not_push_in_the_air() {
    // It sees nothing, or nonsense.
    for nonsense in [None, Some(f32::NAN), Some(-1.0), Some(0.0)] {
        let answers = breaks(|senses| senses.distance = nonsense);
        assert!(last(&answers) < 0.2, "{}", last(&answers));
        assert_eq!(answers.last().unwrap()[0].hold, None);
    }
    // It has come loose and looks to the side.
    assert!(last(&breaks(|senses| senses.distance = Some(0.6))) < 0.2);
    // Dirt sits on it. It always sees the floor, but no leg swings with the foot on the floor.
    let answers = breaks(|senses| senses.distance = Some(0.05));
    for (i, [answer, _]) in answers.iter().enumerate().skip(700) {
        if LEG.foot(at(8.0 + i as f64 * DT)).2 == Touch::Air {
            assert!(answer.torque < 3.0, "{} at {i}", answer.torque);
        }
    }
    assert!(answers[700..].iter().any(|[answer, _]| answer.trust < 0.1));
}

#[test]
fn does_not_mind_single_readings_that_are_missing() {
    let whole = walk(SETTINGS, &LEG, 10.0, |_, _| {});
    // Every 10th reading of a sensor that has 100 of them per second.
    let gaps = walk(SETTINGS, &LEG, 10.0, |pair, time| {
        if (time / DT) as usize % 50 < 5 {
            pair[0].distance = None;
        }
    });
    for ([whole, _], [gaps, _]) in whole.iter().zip(&gaps) {
        assert!((whole.torque - gaps.torque).abs() < 1.0);
    }
}

#[test]
fn makes_no_sense_of_bad_settings() {
    for bad in [f32::NAN, f32::INFINITY, -1.0] {
        let settings = [
            Settings {
                kg: bad,
                ..SETTINGS
            },
            Settings {
                leg: bad,
                ..SETTINGS
            },
            Settings {
                height: bad,
                ..SETTINGS
            },
            Settings {
                share: bad,
                ..SETTINGS
            },
            Settings {
                snug: bad,
                ..SETTINGS
            },
            Settings {
                ball: bad,
                ..SETTINGS
            },
        ];
        for settings in settings {
            let answers = walk(settings, &LEG, 5.0, |_, _| {});
            assert!(answers.iter().flatten().all(|answer| answer.torque == 0.0));
        }
    }
    let mut device = Smooth::new(hinge(), SETTINGS, LIMITS);
    let reading = senses(&LEG, 0.0, &mut Dice(1))[0];
    assert!(device.step(&reading, Elapsed::seconds(f32::NAN)).is_none());
}

#[test]
fn a_foot_that_sees_nothing_counts_as_in_the_air_for_a_moment() {
    // The foot has just become flat.
    let begin = 8.5;
    assert_eq!(LEG.foot(at(begin)).2, Touch::Flat);
    let answers = walk(SETTINGS, &LEG, 10.0, |pair, time| {
        if time >= begin {
            pair[0].distance = None;
        }
    });
    let hold = |later: f64| answers[((begin + later) / DT).round() as usize][0].hold;
    assert!(hold(0.0).unwrap() > 0.9);
    // The other leg may carry on until it is clear that the sensor is broken.
    assert_eq!(
        (hold(0.07), hold(0.4), hold(0.6)),
        (Some(0.0), Some(0.0), None)
    );
}

#[test]
fn a_leg_that_swings_forward_does_not_carry_even_if_the_sensor_says_so() {
    let answers = breaks(|senses| senses.distance = Some(0.05));
    let swings = |i: usize| {
        let time = at(8.0 + i as f64 * DT);
        (LEG.lean(time + DT) - LEG.lean(time - DT)) / (2.0 * DT) < -3.2
    };
    let fast: Vec<_> = (0..answers.len()).filter(|i| swings(*i)).collect();
    assert!(fast.len() > 50);
    assert!(fast.iter().all(|i| answers[*i][0].hold.unwrap() < 0.4));
}

#[test]
fn keeps_the_cuff_snug_as_soon_as_the_foot_carries() {
    let snug = Settings {
        snug: 1.5,
        ..SETTINGS
    };
    // The foot has just become flat, and the shank still leans back.
    let begin = ((6.0 * ROLLS[3] - 0.25 + STAND + 0.17) / DT) as usize;
    let least = |settings: Settings| walk(settings, &LEG, 12.0, |_, _| {})[begin][0].torque;
    assert!(
        least(SETTINGS) < 0.5 && least(snug) > 0.7,
        "{} and {}",
        least(SETTINGS),
        least(snug)
    );
}

#[test]
fn notices_an_encoder_that_slips_slowly() {
    // By 2° per second. No single moment looks wrong.
    let answers = walk(SETTINGS, &LEG, 30.0, |pair, time| {
        pair[0].encoder += 0.035 * (time - 8.0).max(0.0) as f32;
    });
    assert!(answers[5000][0].trust > 0.95);
    assert_eq!(answers.last().unwrap()[0].trust, 0.0);
}

#[test]
fn comes_back_slowly_after_a_missing_reading() {
    let answers = walk(SETTINGS, &LEG, 14.0, |pair, time| {
        if (8.0..8.01).contains(&time) {
            pair[0].encoder = f32::NAN;
        }
    });
    let trust = |time: f64| answers[(time / DT).round() as usize][0].trust;
    assert!(trust(7.9) > 0.95 && trust(8.5) == 0.0 && trust(14.0) > 0.95);
}

#[test]
fn begins_anew_after_a_gap() {
    let (mut device, mut dice) = (Smooth::new(hinge(), SETTINGS, LIMITS), Dice(6));
    let mut step = |i: u32, seconds: f64| {
        let [mut mine, _] = senses(&LEG, f64::from(i) * DT, &mut dice);
        mine.other = Some(0.0);
        let answer = device
            .step(&mine, Elapsed::seconds(seconds as f32))
            .unwrap();
        if i == 500 {
            assert!(device.stand());
        }
        answer.trust
    };
    let before = (0..4000).map(|i| step(i, DT)).last().unwrap();
    assert!(before > 0.95);
    assert!(step(4000, 0.2) < 0.1);
}

const LIFT: Lift = Lift {
    share: 1.0,
    kg: 1.6,
    middle: [0.05, -0.04],
    turns: 0.02,
    neutral: 0.0,
    returns: 0.15,
    most: 12.0,
};

fn lifting(share: f32) -> Smooth {
    Smooth::new(hinge(), SETTINGS, LIMITS).lifting(Lift { share, ..LIFT })
}

#[test]
fn without_a_share_of_the_lift_nothing_changes() {
    let (old, new) = (
        walk(SETTINGS, &LEG, 8.0, |_, _| {}),
        walk_with(&lifting(0.0), &LEG, 8.0, |_, _| {}),
    );
    assert_eq!(old, new);
}

#[test]
fn lifts_the_toes_only_in_the_air_and_leaves_the_push_off_alone() {
    let (old, new) = (
        walk(SETTINGS, &LEG, 12.0, |_, _| {}),
        walk_with(&lifting(1.0), &LEG, 12.0, |_, _| {}),
    );
    let mut lifts = 0;
    for (i, ([old, _], [new, _])) in old.iter().zip(&new).enumerate().skip(3000) {
        let touches = |later: f64| LEG.foot(at(i as f64 * DT + later)).2;
        // The ankle is still bent down by more than 7° for a while after this leg has left the floor.
        let (tilt, lean) = (LEG.foot(at(i as f64 * DT)).1, LEG.lean(at(i as f64 * DT)));
        // The ball is well above the floor.
        if touches(0.0) == Touch::Air
            && tilt + lean < -0.12
            && LEG.gap(at(i as f64 * DT - 0.04), LEG.ball) > 0.02
        {
            assert!(new.torque < -1.0, "{} at {i}", new.torque);
            lifts += 1;
        }
        // On the floor, from when the sensors have settled until the ball leaves.
        if [0.0, -0.06]
            .iter()
            .all(|later| matches!(touches(*later), Touch::Flat | Touch::Ball))
        {
            assert!(
                (new.torque - old.torque).abs() < 0.3,
                "{} at {i}",
                new.torque
            );
        }
    }
    assert!(lifts > 100, "{lifts}");
}

#[test]
fn never_jumps_with_the_lift() {
    let answers = walk_with(&lifting(1.0), &LEG, 30.0, |_, _| {});
    for (i, pair) in answers.windows(6).enumerate() {
        let change = f64::from(pair[5][0].torque - pair[0][0].torque) / (5.0 * DT);
        assert!(change.abs() < 400.0, "{change} N·m/s at {i}");
    }
}

/// Holds the first leg still in the air from 8.3 s on, with the toes 20° down. `change` may break something.
fn dangles(change: impl Fn(&mut Senses, f64)) -> Vec<[Answer; 2]> {
    walk_with(&lifting(1.0), &LEG, 14.0, |pair, time| {
        if time > 8.3 {
            (pair[0].imus, pair[0].distance) = ([STILL; 2], Some(0.10));
            pair[0].encoder = 1.3 - 0.35;
        }
        change(&mut pair[0], time);
    })
}

#[test]
fn does_not_hold_the_toes_up_for_ever_while_nothing_moves() {
    // Somebody sits, and the toes hang down.
    let answers = dangles(|_, _| {});
    assert_eq!(answers.last().unwrap()[0].torque, 0.0);
}

#[test]
fn lets_the_toes_go_without_a_reading() {
    let answers = walk_with(&lifting(1.0), &LEG, 10.0, |pair, time| {
        if time > 8.3 {
            pair[0].imus[0].gyro.y = f32::NAN;
        }
    });
    let begin = (8.3 / DT) as usize;
    // It was lifting just then, or this shows nothing.
    assert!(
        answers[begin - 1][0].torque < -0.5,
        "{}",
        answers[begin - 1][0].torque
    );
    assert!(
        answers[begin + 15..]
            .iter()
            .all(|[answer, _]| answer.torque == 0.0)
    );
}

#[test]
fn a_distance_sensor_that_is_stuck_ends_the_lift_too() {
    // Dirt: it always sees the floor.
    let answers = walk_with(&lifting(1.0), &LEG, 14.0, |pair, time| {
        if time > 8.0 {
            pair[0].distance = Some(0.05);
        }
    });
    assert!(
        answers[6000..]
            .iter()
            .all(|[answer, _]| answer.torque > -2.0)
    );
    // It always sees nothing.
    let answers = walk_with(&lifting(1.0), &LEG, 14.0, |pair, time| {
        if time > 8.0 {
            pair[0].distance = None;
        }
    });
    assert!(
        answers[4300..]
            .iter()
            .all(|[answer, _]| answer.torque == 0.0)
    );
}

#[test]
fn lifts_again_after_a_bad_reading_of_the_accelerometer() {
    let answers = walk_with(&lifting(1.0), &LEG, 14.0, |pair, time| {
        if (8.0..8.01).contains(&time) {
            pair[0].imus[0].accel.x = f32::NAN;
        }
    });
    let most = answers[6000..]
        .iter()
        .map(|[answer, _]| answer.torque)
        .fold(0.0, f32::min);
    assert!(most < -2.0, "{most}");
}

#[test]
fn an_accelerometer_that_shakes_does_not_shake_the_motor() {
    // Up and down by 20 m/s² from one reading to the next. That alone would change the torque by 3 N·m each time.
    let answers = walk_with(&lifting(1.0), &LEG, 12.0, |pair, time| {
        let sign = if ((time / DT).round() as usize).is_multiple_of(2) {
            20.0
        } else {
            -20.0
        };
        pair[0].imus[0].accel.z += sign;
    });
    for pair in answers[3000..].windows(2) {
        let change = (pair[1][0].torque - pair[0][0].torque).abs();
        assert!(change < 1.0, "{change}");
    }
}

/// Walks with the distance sensor of the first leg moved by so many m from 8 s on. Gives what the devices said, and where the floor seems now.
fn walk_with_a_moved_sensor(seconds: f64, moved: f32) -> (Vec<[Answer; 2]>, f32) {
    let shift = core::cell::Cell::new(0.0);
    let answers = walk_and_look(
        &Smooth::new(hinge(), SETTINGS, LIMITS),
        &LEG,
        seconds,
        |pair, time| {
            if time >= 8.0 {
                pair[0].distance = pair[0]
                    .distance
                    .map(|distance| (distance + moved).max(0.001));
            }
        },
        |device| shift.set(device.shift()),
    );
    (answers, shift.get())
}

#[test]
fn a_sensor_that_has_moved_finds_the_floor_again() {
    let (whole, _) = walk_with_a_moved_sensor(20.0, 0.0);
    for moved in [-0.01, 0.01, 0.015] {
        let (answers, shift) = walk_with_a_moved_sensor(20.0, moved);
        assert!((shift - moved).abs() < 0.0015, "{shift} for {moved}");
        // After 6 more strides, it helps as before.
        for ([now, _], [before, _]) in answers.iter().zip(&whole).skip(7300) {
            assert!(
                (now.torque - before.torque).abs() < 1.5,
                "{} instead of {}",
                now.torque,
                before.torque
            );
        }
    }
}

#[test]
fn a_sensor_that_sits_well_keeps_its_zero() {
    for slope in [0.0, 0.12, -0.12] {
        let shift = core::cell::Cell::new(0.0_f32);
        let leg = Roller { slope, ..LEG };
        let _ = walk_and_look(
            &Smooth::new(hinge(), SETTINGS, LIMITS),
            &leg,
            60.0,
            |_, _| {},
            |device| {
                shift.set(shift.get().max(device.shift().abs()));
            },
        );
        assert!(shift.get() < 0.002, "{} at {slope}", shift.get());
    }
}

#[test]
fn a_foot_in_the_air_is_no_floor() {
    // Held still 3 cm up for a minute, while the shank stays as it is, and then while it swings as on a chair.
    for swings in [0.0, 0.5] {
        let shift = core::cell::Cell::new(0.0);
        let _ = walk_and_look(
            &Smooth::new(hinge(), SETTINGS, LIMITS),
            &LEG,
            66.0,
            |pair, time| {
                if time >= 8.0 {
                    let (angle, rate) = (
                        (3.0 * time).sin() * swings,
                        3.0 * swings * (3.0 * time).cos(),
                    );
                    // Foot and shank swing together, because nothing holds the foot.
                    let imu = Imu {
                        gyro: Vector3::new(0.0, -rate as f32, 0.0),
                        accel: Vector3::new(
                            (9.81 * angle.sin()) as f32,
                            0.0,
                            (9.81 * angle.cos()) as f32,
                        ),
                    };
                    (pair[0].imus, pair[0].encoder, pair[0].distance) = ([imu; 2], 1.3, Some(0.08));
                }
            },
            |device| shift.set(device.shift()),
        );
        assert!(shift.get().abs() < 0.003, "{} with {swings}", shift.get());
    }
}

#[test]
fn lets_go_if_the_sensor_has_moved_far() {
    // At once by so much that this can be no floor. Then the foot seems to be in the air.
    for moved in [0.05, 0.35] {
        let (answers, shift) = walk_with_a_moved_sensor(20.0, moved);
        assert!(shift.abs() < 0.003);
        assert!(
            answers[4300..]
                .iter()
                .all(|[answer, _]| answer.torque < 0.3)
        );
    }
    // Or slowly, by 4 mm in each stride. It follows that until it hangs too loose.
    let answers = walk(SETTINGS, &LEG, 30.0, |pair, time| {
        let moved = 0.004 / ROLLS[3] * (time - 8.0).max(0.0);
        pair[0].distance = pair[0].distance.map(|distance| distance + moved as f32);
    });
    assert!(answers[5500][0].trust > 0.95);
    assert_eq!(answers.last().unwrap()[0].trust, 0.0);
}

#[test]
fn standing_again_learns_the_floor_anew() {
    let mut device = Smooth::new(hinge(), SETTINGS, LIMITS);
    let mut dice = Dice(6);
    for i in 0..10_000 {
        let time = f64::from(i) * DT;
        let [mut mine, _] = senses(&LEG, if time < 18.0 { time } else { 0.0 }, &mut dice);
        mine.distance = mine
            .distance
            .map(|distance| distance + if time < 5.0 { 0.0 } else { 0.01 });
        mine.other = Some(0.0);
        let _ = device.step(&mine, Elapsed::seconds(DT as f32));
        if i == 500 || i == 9999 {
            assert!(i == 500 || (device.shift() - 0.01).abs() < 0.0015);
            assert!(device.stand());
            assert_eq!(device.shift(), 0.0);
        }
    }
}

#[test]
fn an_old_reading_is_no_floor() {
    let shift = core::cell::Cell::new(0.0);
    // The foot is flat. One last reading is wrong by 15 mm, and then there is none for 0.25 s.
    assert_eq!(LEG.foot(at(8.5)).2, Touch::Flat);
    let _ = walk_and_look(
        &Smooth::new(hinge(), SETTINGS, LIMITS),
        &LEG,
        6.75,
        |pair, time| {
            if time >= 8.502 {
                pair[0].distance = None;
            } else if time >= 8.499 {
                pair[0].distance = Some(0.065);
            }
        },
        |device| shift.set(device.shift()),
    );
    assert!(shift.get() < 0.0007, "{}", shift.get());
}

#[test]
fn does_not_lift_while_the_distance_sensor_is_blind() {
    // It goes blind after the push-off, while the foot is in the air.
    let begin = 8.3;
    let answers = walk_with(&lifting(1.0), &LEG, 10.0, |pair, time| {
        if time >= begin {
            pair[0].distance = None;
        }
    });
    let torque = |later: f64| answers[((begin + later) / DT).round() as usize][0].torque;
    assert!(
        torque(0.0) < -0.5 && torque(0.2).abs() < 0.1,
        "{} {}",
        torque(0.0),
        torque(0.2)
    );
}

#[test]
fn notices_a_distance_sensor_that_never_sees_the_floor() {
    let far = |moved: f32| {
        walk_with(&lifting(1.0), &LEG, 20.0, |pair, time| {
            if time >= 8.0 {
                pair[0].distance = pair[0].distance.map(|distance| distance + moved);
            }
        })
    };
    // After 10 strides, it has let go for good.
    let answers = far(0.05);
    assert!(
        answers[9500..]
            .iter()
            .all(|[answer, _]| answer.torque.abs() < 0.05)
    );
    assert!(answers[4100][0].trust > 0.95);
}

#[test]
fn a_new_lift_works_like_one_that_was_there_from_the_start() {
    let lift = Lift {
        share: 1.0,
        kg: 1.6,
        middle: [0.05, -0.04],
        turns: 0.02,
        neutral: 0.09,
        returns: 0.15,
        most: 12.0,
    };
    let (mut given, mut dice) = (
        Smooth::new(hinge(), SETTINGS, LIMITS).lifting(lift),
        Dice(6),
    );
    let mut changed = Smooth::new(hinge(), SETTINGS, LIMITS);
    let (mut before, mut lifts) = (false, false);
    for i in 0..5000 {
        let [mut mine, _] = senses(&LEG, f64::from(i) * DT, &mut dice);
        mine.other = Some(0.0);
        let time = Elapsed::seconds(DT as f32);
        let (one, other) = (
            given.step(&mine, time).unwrap(),
            changed.step(&mine, time).unwrap(),
        );
        before |= i < 3000 && (one.torque - other.torque).abs() > 0.5;
        // The heat of the motor is another one after different walks, so only what is far from its limits is the same.
        lifts |= i > 4000 && one.torque < -0.5;
        assert!(i < 4000 || (one.torque - other.torque).abs() < 0.01);
        if i == 500 {
            assert!(given.stand() && changed.stand());
        }
        if i == 3000 {
            changed.set_lift(lift);
        }
    }
    assert!(before && lifts);
}

/// The leg is shaken hard while it swings, so the accelerometer on the shank does not feel where up is. On the floor, it does.
fn shaken_in_the_air(pair: &mut Pair, time: f64) {
    for (senses, later) in pair.iter_mut().zip([0.0, ROLLS[3] / 2.0]) {
        if time > STAND && LEG.foot(at(time) + later).2 == Touch::Air {
            // As strong as gravity, but 40° off, so that the strength alone does not give it away.
            senses.imus[1].accel = Vector3::new(6.3, 0.0, 7.5);
        }
    }
}

#[test]
fn keeps_its_trust_if_the_leg_is_shaken_while_it_swings() {
    let answers = walk(SETTINGS, &LEG, 60.0, shaken_in_the_air);
    let least = answers[4000..]
        .iter()
        .flatten()
        .fold(1.0_f32, |least, answer| least.min(answer.trust));
    assert!(least > 0.95, "{least}");
}

#[test]
fn notices_an_encoder_that_has_slipped_even_if_the_leg_is_shaken() {
    for slip in [-0.45_f32, 0.45] {
        let answers = walk(SETTINGS, &LEG, 40.0, |pair, time| {
            shaken_in_the_air(pair, time);
            // Within 10 s, so that no moment looks wrong.
            pair[0].encoder += slip * ((time - 10.0) / 10.0).clamp(0.0, 1.0) as f32;
        });
        assert!(answers[4500][0].trust > 0.95);
        assert!(
            answers.last().unwrap()[0].trust < 0.05,
            "{} for {slip}",
            answers.last().unwrap()[0].trust
        );
    }
}

#[test]
fn a_test_torque_only_reaches_a_foot_in_the_air() {
    let run = |test: f32| {
        let (mut device, mut dice) = (Smooth::new(hinge(), SETTINGS, LIMITS), Dice(6));
        device.set_test(test);
        (0..5000)
            .map(|i| {
                let [mut mine, _] = senses(&LEG, f64::from(i) * DT, &mut dice);
                mine.other = Some(0.0);
                let answer = device.step(&mine, Elapsed::seconds(DT as f32)).unwrap();
                if i == 500 {
                    assert!(device.stand());
                }
                (answer.torque, answer.trust)
            })
            .collect::<Vec<_>>()
    };
    let (without, with) = (run(0.0), run(-1.0));
    for (i, ((before, _), (now, trust))) in without.iter().zip(&with).enumerate().skip(3000) {
        // It takes 0.2 s until the foot counts as in the air for sure, or as on the floor.
        let only =
            |air: bool| (i - 100..=i).all(|i| (LEG.foot(at(i as f64 * DT)).2 == Touch::Air) == air);
        if only(true) {
            assert!((now - before + trust).abs() < 0.05, "{i}: {now} {before}");
        }
        if only(false) {
            assert!((now - before).abs() < 0.05, "{i}: {now} {before}");
        }
    }
    assert_eq!(run(f32::NAN), without);
}

const CLEAR: Clearance = Clearance {
    least: 0.025,
    highest: 0.5,
    keeps: 5.0,
};

/// The most that it held the toes above neutral, in rad, in a walk with this change.
fn most_raised(change: impl Fn(&mut Pair, f64)) -> f32 {
    let most = core::cell::Cell::new(0.0_f32);
    let _ = walk_and_look(
        &lifting(1.0).clearing(CLEAR),
        &LEG,
        12.0,
        change,
        |device| most.set(most.get().max(device.raised())),
    );
    most.get()
}

#[test]
fn a_normal_walk_does_not_lift_the_toes_higher() {
    let most = most_raised(|_, _| {});
    assert!(most < 0.02, "{most}");
    // And so it gives the same torque.
    let plain = walk_with(&lifting(1.0), &LEG, 8.0, |_, _| {});
    let clearing = walk_with(&lifting(1.0).clearing(CLEAR), &LEG, 8.0, |_, _| {});
    for ([plain, _], [clearing, _]) in plain.iter().zip(&clearing) {
        assert!((plain.torque - clearing.torque).abs() < 0.3);
    }
}

#[test]
fn an_edge_below_the_toes_lifts_them_higher() {
    // While the shank swings back fast, something is 5 mm below the ball for 40 ms in each stride.
    let edge = |pair: &mut Pair, time: f64| {
        let t = at(time).rem_euclid(ROLLS[3]);
        if time > 6.0 && (0.86..0.90).contains(&t) {
            pair[0].distance = Some(0.055);
        }
    };
    let most = most_raised(edge);
    assert!(most > 0.1, "{most}");
    // It works on the torque: toes that are higher take more to hold.
    let sum = |device: &Smooth| -> f32 {
        walk_with(device, &LEG, 12.0, edge)[5000..]
            .iter()
            .map(|[answer, _]| answer.torque.min(0.0))
            .sum()
    };
    assert!(sum(&lifting(1.0).clearing(CLEAR)) < 1.1 * sum(&lifting(1.0)));
}

#[test]
fn a_moved_sensor_or_a_blind_one_or_doubt_does_not_lift_the_toes_higher() {
    // The sensor hangs 15 mm lower, and the gap at the edge is just wide enough. It finds that out within some steps.
    let edge = |pair: &mut Pair, time: f64, reads: Option<f32>| {
        if (0.86..0.90).contains(&at(time).rem_euclid(ROLLS[3])) {
            pair[0].distance = reads;
        }
    };
    let late = |change: &dyn Fn(&mut Pair, f64)| {
        let end = core::cell::Cell::new(0.0_f32);
        let _ = walk_and_look(
            &lifting(1.0).clearing(CLEAR),
            &LEG,
            20.0,
            change,
            |device| {
                end.set(device.raised());
            },
        );
        end.get()
    };
    let moved = late(&|pair, time| {
        if time > 4.0 {
            pair[0].distance = pair[0].distance.map(|distance| distance - 0.015);
            edge(pair, time, Some(0.05 + 0.026 - 0.015));
        }
    });
    assert!(moved < 0.03, "{moved}");
    // The last reading is an old one: the foot was still on the floor.
    let blind = late(&|pair, time| {
        if time > 4.0 && (0.62..0.95).contains(&at(time).rem_euclid(ROLLS[3])) {
            pair[0].distance = None;
        }
    });
    assert!(blind < 0.03, "{blind}");
    // The encoder is stuck, so nothing that it says about the ankle counts.
    let doubt = late(&|pair, time| {
        pair[0].encoder = if time > 4.0 { 1.3 } else { pair[0].encoder };
        if time > 10.0 {
            edge(pair, time, Some(0.055));
        }
    });
    assert!(doubt < 0.03, "{doubt}");
}

#[test]
fn standing_again_forgets_the_stairs() {
    let mut device = lifting(1.0).clearing(CLEAR);
    let mut dice = Dice(6);
    for i in 0..4000 {
        let time = f64::from(i) * DT;
        let [mut mine, _] = senses(&LEG, time, &mut dice);
        mine.other = Some(0.0);
        if time > 4.0 && (0.86..0.90).contains(&at(time).rem_euclid(ROLLS[3])) {
            mine.distance = Some(0.055);
        }
        let _ = device.step(&mine, Elapsed::seconds(DT as f32));
        if i == 500 {
            assert!(device.stand());
        }
    }
    assert!(device.raised() > 0.05);
    assert!(device.stand());
    assert_eq!(device.raised(), 0.0);
}

const NEED: Need = Need {
    hangs: -0.17,
    fine: -0.035,
    starts: 0.0,
};

/// The most that it lifted in the last seconds of a walk in N·m, if the ankle is this much higher than usual while the leg swings, in rad.
fn lifts_as_needed(higher: f32) -> (f32, f32) {
    let needed = core::cell::Cell::new(0.0);
    let answers = walk_and_look(
        &lifting(1.0).as_needed(NEED),
        &LEG,
        12.0,
        |pair, time| {
            // The person holds the foot like this: foot and encoder agree, and the gyroscope sees nothing of it, because it changes slowly.
            pair[0].encoder += higher * ((time - 3.0) / 6.0).clamp(0.0, 1.0) as f32;
        },
        |device| needed.set(device.needed()),
    );
    let most = answers[5500..]
        .iter()
        .fold(0.0_f32, |most, [answer, _]| most.max(-answer.torque));
    (most, needed.get())
}

#[test]
fn lifts_only_toes_that_hang() {
    let (hanging, much) = lifts_as_needed(-0.25);
    let (healthy, little) = lifts_as_needed(0.25);
    assert!(much > 0.9 && hanging > 1.0, "{much} {hanging}");
    assert!(little < 0.1 && healthy < 0.3, "{little} {healthy}");
}

#[test]
fn standing_again_forgets_the_need() {
    let mut device = lifting(1.0).as_needed(NEED);
    assert_eq!(device.needed(), 0.0);
    assert_eq!(lifting(1.0).needed(), 1.0);
    let known = Need {
        starts: 1.0,
        ..NEED
    };
    assert_eq!(lifting(1.0).as_needed(known).needed(), 1.0);
    let mut dice = Dice(6);
    for i in 0..4500 {
        let [mut mine, _] = senses(&LEG, f64::from(i) * DT, &mut dice);
        mine.other = Some(0.0);
        mine.encoder -= 0.25 * ((f64::from(i) * DT - 3.0) / 4.0).clamp(0.0, 1.0) as f32;
        let _ = device.step(&mine, Elapsed::seconds(DT as f32));
        if i == 500 {
            assert!(device.stand());
        }
    }
    assert!(device.needed() > 0.5, "{}", device.needed());
    assert!(device.stand());
    assert_eq!(device.needed(), 0.0);
}

/// How far the shank leans over a foot that stands flat, in rad, before somebody walks. The knees are bent.
const CROUCH: f32 = 0.33;

#[test]
fn it_does_not_matter_how_the_person_stands_if_the_encoder_knows_its_zero() {
    let run = |bent: bool| {
        let (mut device, mut dice) = (lifting(1.0), Dice(6));
        (0..7000)
            .map(|i| {
                let time = f64::from(i) * DT;
                let [mut mine, _] = senses(&LEG, time, &mut dice);
                mine.other = Some(0.0);
                if bent && time < STAND {
                    // The shank leans forward, and its IMU feels that.
                    let (sin, cos) = CROUCH.sin_cos();
                    mine.imus[1].accel = Vector3::new(-9.81 * sin, 0.0, 9.81 * cos);
                    mine.encoder += CROUCH;
                }
                let answer = device.step(&mine, Elapsed::seconds(DT as f32)).unwrap();
                if i == 990 {
                    assert!(device.stand_square(1.3));
                }
                (answer.torque, answer.trust)
            })
            .collect::<Vec<_>>()
    };
    let (straight, bent) = (run(false), run(true));
    for ((straight, _), (bent, trust)) in straight.iter().zip(&bent).skip(5000) {
        assert!((straight - bent).abs() < 0.5, "{straight} {bent}");
        assert!(*trust > 0.95, "{trust}");
    }
    // A bad number is refused.
    assert!(!lifting(1.0).stand_square(f32::NAN));
}

/// Somebody stands before a step of this height in m, sees it with the lidar, and then walks on level ground.
/// The highest step seen at the end in m, the most that it lifted in N·m, and what is left of the step after standing again.
fn walks_after_seeing(rise: f32) -> (f32, f32, f32) {
    let look = Look {
        raise: 0.35,
        counts: [0.03, 0.08],
        // So long that it does not forget the step in this test.
        keeps: 1000.0,
        from: 0.2,
    };
    // Every 2 cm, a point on a floor that is as far below the ankle as the sole, and on the step behind it.
    let picture: Vec<[f32; 2]> = (12..50)
        .map(|k| 0.02 * k as f32)
        .map(|ahead| [ahead, -0.083 + if ahead > 0.55 { rise } else { 0.0 }])
        .collect();
    let mut device = lifting(1.0).looking(look);
    let (mut dice, mut most) = (Dice(6), 0.0_f32);
    for i in 0..5000 {
        let time = f64::from(i) * DT;
        let [mut mine, _] = senses(&LEG, time, &mut dice);
        mine.other = Some(0.0);
        let answer = device
            .step(&mine, Elapsed::seconds(DT as f32))
            .expect("all sensors work");
        if i == 500 {
            assert!(device.stand());
        }
        if (510..900).contains(&i) && i % 15 == 0 {
            device.see(&picture, 0);
        }
        if i > 2000 {
            most = most.max(-answer.torque);
        }
    }
    let seen = device.rise();
    assert!(device.stand());
    (seen, most, device.rise())
}

#[test]
fn a_step_that_the_lidar_sees_lifts_the_toes_higher_until_somebody_stands_again() {
    let (none, usual, _) = walks_after_seeing(0.0);
    let (seen, more, left) = walks_after_seeing(0.15);
    assert!(none < 0.01, "{none}");
    assert!((seen - 0.15).abs() < 0.02, "{seen}");
    assert!(more > usual + 2.0, "{more} and usually {usual}");
    assert_eq!(left, 0.0);
}

#[test]
fn a_gap_in_time_forgets_the_step_ahead() {
    let look = Look {
        raise: 0.35,
        counts: [0.03, 0.08],
        keeps: 1000.0,
        from: 0.2,
    };
    let picture: Vec<[f32; 2]> = (12..50)
        .map(|k| 0.02 * k as f32)
        .map(|ahead| [ahead, if ahead > 0.55 { 0.07 } else { -0.083 }])
        .collect();
    let (mut device, mut dice) = (lifting(1.0).looking(look), Dice(6));
    let [mut mine, _] = senses(&LEG, 0.0, &mut dice);
    mine.other = Some(1.0);
    for i in 0..100 {
        let _ = device.step(&mine, Elapsed::seconds(DT as f32));
        if i > 50 && i % 5 == 0 {
            device.see(&picture, 0);
        }
    }
    assert!(device.rise() > 0.1);
    let _ = device.step(&mine, Elapsed::seconds(0.2));
    assert_eq!(device.rise(), 0.0);
}

#[test]
fn a_step_ahead_counts_less_while_there_is_little_trust() {
    // The person stands only just before walking off, so the trust is still low in the first swing.
    let look = Look {
        raise: 0.35,
        counts: [0.03, 0.08],
        keeps: 1000.0,
        from: 0.2,
    };
    let picture: Vec<[f32; 2]> = (12..50)
        .map(|k| 0.02 * k as f32)
        .map(|ahead| [ahead, if ahead > 0.55 { 0.07 } else { -0.083 }])
        .collect();
    let walks = |sees: bool| {
        let (mut device, mut dice) = (lifting(1.0).looking(look), Dice(6));
        (0..6000)
            .map(|i| {
                let time = f64::from(i) * DT;
                let [mut mine, _] = senses(&LEG, time, &mut dice);
                mine.other = Some(0.0);
                let answer = device.step(&mine, Elapsed::seconds(DT as f32)).unwrap();
                if i == 900 {
                    assert!(device.stand());
                }
                if sees && (910..990).contains(&i) && i % 15 == 0 {
                    device.see(&picture, 0);
                }
                (answer.torque, answer.trust)
            })
            .collect::<Vec<_>>()
    };
    let (none, seen) = (walks(false), walks(true));
    // How much more it lifts because of the step, for each bit of trust, in the same part of the first swing and of a later one, in N·m.
    let more = |from: f64| {
        let first = ((STAND - 0.25 + from) / DT) as usize;
        let range = first..first + 60;
        let trust = none[range.clone()].iter().map(|one| one.1).sum::<f32>() / 60.0;
        let sum: f32 = none[range.clone()]
            .iter()
            .zip(&seen[range])
            .map(|(none, seen)| (none.0 - seen.0) / none.1.max(0.05))
            .sum();
        (trust, sum / 60.0)
    };
    let ((little, first), (full, later)) = (more(0.78), more(0.78 + 6.0 * ROLLS[3]));
    assert!(little < 0.7 && full > 0.99, "{little} {full}");
    assert!(later > 1.0 && first < 0.8 * later, "{first} {later}");
}

#[test]
fn no_ground_is_steeper_than_what_ends_the_trust() {
    // Somebody sits and lifts the toes by 57°, with something under the ball. That is no ground to walk on.
    let (mut device, mut dice) = (Smooth::new(hinge(), SETTINGS, LIMITS), Dice(6));
    let tilt =
        |time: f64| ((time - 1.5) / 0.5).clamp(0.0, 1.0) - ((time - 4.0) / 0.5).clamp(0.0, 1.0);
    let mut most = 0.0_f32;
    for i in 0..4000 {
        let time = f64::from(i) * DT;
        let [mut mine, _] = senses(&LEG, 0.0, &mut dice);
        let (now, rate) = (tilt(time), (tilt(time + DT) - tilt(time)) / DT);
        let (sin, cos) = now.sin_cos();
        mine.imus[0] = Imu {
            gyro: Vector3::new(0.0, -rate as f32, 0.0),
            accel: Vector3::new(9.81 * sin as f32, 0.0, 9.81 * cos as f32),
        };
        mine.encoder += now as f32;
        mine.other = Some(0.0);
        let _ = device.step(&mine, Elapsed::seconds(DT as f32));
        if i == 500 {
            assert!(device.stand());
        }
        most = most.max(device.ground().abs());
    }
    // It does learn that the foot is tilted, but no more than 22°.
    assert!(most > 0.35 && most < 0.39, "{most}");
}

/// Where the IMUs of [`Roller`] sit.
const PLACES: Places = Places {
    foot: Vector3::new(0.09, 0.0, -0.033),
    shank: Vector3::new(0.03, 0.0, 0.18),
};

/// The torque and the trust of the first leg from 8 s on, if something happens to it then.
fn checks(checked: bool, slope: f64, change: impl Fn(&mut Senses)) -> Vec<Answer> {
    let device = Smooth::new(hinge(), SETTINGS, LIMITS);
    let device = if checked {
        device.checking(PLACES)
    } else {
        device
    };
    let leg = Roller { slope, ..LEG };
    let answers = walk_with(&device, &leg, 14.0, |pair, time| {
        if time >= 8.0 {
            change(&mut pair[0]);
        }
    });
    assert!(answers[3900][0].trust > 0.95, "{}", answers[3900][0].trust);
    answers[4000..].iter().map(|pair| pair[0]).collect()
}

/// How long it takes until it does not trust at all, in s.
fn stops(answers: &[Answer]) -> Option<f64> {
    answers
        .iter()
        .position(|answer| answer.trust == 0.0)
        .map(|at| at as f64 * DT)
}

#[test]
fn an_encoder_that_slips_by_8_degrees_gets_noticed_at_once() {
    for slip in [8_f32, -8.0] {
        let slips = |senses: &mut Senses| senses.encoder += slip.to_radians();
        let checked = checks(true, 0.0, slips);
        assert!(
            stops(&checked).is_some_and(|after| after < 0.1),
            "{:?}",
            stops(&checked)
        );
        // And it does not forget that, because it is still so.
        assert!(checked[100..].iter().all(|answer| answer.trust == 0.0));
        // Encoder and accelerometers alone cannot tell so little.
        assert_eq!(stops(&checks(false, 0.0, slips)), None);
    }
}

#[test]
fn an_imu_that_slips_by_12_degrees_gets_noticed() {
    let (sin, cos) = 12_f32.to_radians().sin_cos();
    for part in 0..2 {
        let checked = checks(true, 0.0, |senses| {
            let accel = senses.imus[part].accel;
            senses.imus[part].accel = Vector3::new(
                cos * accel.x + sin * accel.z,
                accel.y,
                cos * accel.z - sin * accel.x,
            );
        });
        assert!(
            stops(&checked).is_some_and(|after| after < 3.0),
            "{part}: {:?}",
            stops(&checked)
        );
    }
}

#[test]
fn an_accelerometer_that_fails_leaves_the_encoder_unchecked_so_it_lets_go() {
    for part in 0..2 {
        let checked = checks(true, 0.0, |senses| senses.imus[part].accel.x = f32::NAN);
        assert!(
            stops(&checked).is_some_and(|after| after < 0.8),
            "{:?}",
            stops(&checked)
        );
    }
}

#[test]
fn the_check_does_not_mind_healthy_walks_or_small_slips() {
    for slope in [0.0, 0.12, -0.12] {
        for slip in [0.0_f32, 2.0, -2.0] {
            let checked = checks(true, slope, |senses| senses.encoder += slip.to_radians());
            assert!(
                checked.iter().all(|answer| answer.trust > 0.95),
                "{slip}° at {slope}"
            );
        }
    }
}

#[test]
fn the_check_knows_about_bent_knees() {
    // Somebody stands with the shank 17° forward, and the builder has said where the encoder is square.
    let lean = 0.3_f32;
    let (sin, cos) = lean.sin_cos();
    let mut device = Smooth::new(hinge(), SETTINGS, LIMITS).checking(PLACES);
    let still = Senses {
        imus: [
            STILL,
            Imu {
                gyro: Vector3::zeros(),
                accel: Vector3::new(-9.81 * sin, 0.0, 9.81 * cos),
            },
        ],
        encoder: 1.3 + lean,
        distance: Some(0.05),
        other: Some(1.0),
    };
    let mut trust = 0.0;
    for i in 0..5000 {
        trust = device.step(&still, Elapsed::seconds(0.002)).unwrap().trust;
        if i == 1000 {
            assert!(device.stand_square(1.3));
        }
    }
    assert!(trust > 0.95, "{trust}");
}

/// The controller on somebody who walks on the toes and never lies down a foot. The shank stays upright. Returns the largest errors after 10 s: of
/// the tilt in °, of the push on the IMU in m/s², and of the tilt by which it decides how much the foot carries, in °.
fn on_toes(device: &Smooth) -> [f64; 3] {
    let imu = [0.09, -0.033];
    let toes = Toes {
        arm: [imu[0] - LEG.ball, imu[1] + LEG.height],
    };
    let crooked = Rotation::exp::<f64>(&Vector3::new(0.0, 0.05, 0.0));
    let (mut device, mut dice, mut worst) = (*device, Dice(3), [0.0_f64; 3]);
    for i in 0..15_000 {
        let time = f64::from(i) * DT - 2.0;
        let ([_, up], tilt) = Toes::ball(time);
        // The IMU sits 3° off from the drawing. Standing still shows that.
        let mut foot = mounted(&toes.imu(time), &crooked);
        // Every gyroscope reads something while it does not turn.
        foot.gyro.y -= 0.01;
        let shank = Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::new(0.0, 0.0, GRAVITY),
        };
        let imus = [foot, shank].map(|imu| Imu {
            gyro: imu.gyro.map(|x| (x + 0.002 * dice.noise()) as f32),
            accel: imu.accel.map(|x| (x + 0.03 * dice.noise()) as f32),
        });
        let senses = Senses {
            imus,
            encoder: tilt as f32,
            distance: Some((0.05 + up) as f32),
            other: Some(if Toes::stands(time) { 0.0 } else { 1.0 }),
        };
        let answer = device.step(&senses, Elapsed::seconds(DT as f32)).unwrap();
        if i == 500 {
            assert!(device.stand_square(0.0));
        }
        if time < 10.0 {
            continue;
        }
        let mut now = [0.0; 3];
        now[0] = (f64::from(device.tilts().unwrap()[0]) - tilt).to_degrees();
        let push = device.foot_push(&imus[0]).unwrap();
        now[1] = (0..2)
            .map(|k| f64::from(push[k]) - toes.moves(time).1[k])
            .fold(0.0, |most: f64, error| most.max(error.abs()));
        // The heel counts as this far up. At 0.2 rad, the foot holds half.
        if (0.02..0.48).contains(&time.rem_euclid(1.0)) {
            let up = 0.2 * (1.0 / f64::from(answer.hold.unwrap()) - 1.0).sqrt();
            now[2] = (up - f64::from(device.ground()) + tilt).to_degrees();
        }
        for (worst, now) in worst.iter_mut().zip(now) {
            *worst = worst.max(now.abs());
        }
    }
    worst
}

#[test]
fn knows_the_tilt_of_a_foot_that_is_never_flat() {
    let device = || Smooth::new(hinge(), SETTINGS, LIMITS);
    let floor = on_toes(&device().standing_on([0.09, -0.033]));
    let calm = on_toes(&device());
    println!("{floor:?} {calm:?}");
    assert!(
        floor[0] < 0.6 && floor[1] < 0.3 && floor[2] < 0.8,
        "{floor:?}"
    );
    assert!((0..3).all(|k| calm[k] > 2.0 * floor[k]), "{calm:?}");
}

/// How warm the winding is by the controller at the end of a walk, and which share of the push it could afford at least. The torques of the first leg, too.
fn walk_warm(reads: Option<f32>) -> (Vec<f32>, f32, f32) {
    let mut device = Smooth::new(hinge(), SETTINGS, LIMITS).cooled(Warmth::new(COOLING));
    if let Some(reads) = reads {
        device.feel_warmth(reads);
    }
    let (warm, least) = (std::cell::Cell::new(0.0), std::cell::Cell::new(1.0_f32));
    let answers = walk_and_look(
        &device,
        &LEG,
        20.0,
        |_, _| {},
        |device| {
            warm.set(device.warmth().unwrap().knows().winding);
            least.set(least.get().min(device.shares()[0]));
        },
    );
    let torques = answers.iter().map(|[first, _]| first.torque).collect();
    (torques, warm.get(), least.get())
}

#[test]
fn a_cool_motor_changes_nothing_and_a_hot_one_pushes_less() {
    let usual = walk(SETTINGS, &LEG, 20.0, |_, _| {});
    let (cool, warm, least) = walk_warm(Some(30.0));
    assert!(least >= 1.0);
    assert!(
        usual
            .iter()
            .zip(&cool)
            .all(|([a, _], b)| (a.torque - b).abs() < 1e-5)
    );
    // It knows that its own torque has heated the winding. 15 % of the push makes some W for 20 s.
    assert!(warm > 32.0, "{warm}");
    let (hot, _, least) = walk_warm(Some(115.0));
    let highest = |torques: &[f32]| {
        torques[torques.len() / 2..]
            .iter()
            .copied()
            .fold(0.0, f32::max)
    };
    assert!(
        least < 0.5 && highest(&hot) < 0.7 * highest(&cool),
        "{least} {} {}",
        highest(&hot),
        highest(&cool)
    );
    // Nobody told the motor to cool without this, so there is nothing to ask.
    let mut bare = Smooth::new(hinge(), SETTINGS, LIMITS);
    bare.feel_warmth(150.0);
    assert!(bare.warmth().is_none() && bare.shares().iter().all(|share| *share >= 1.0));
}

#[test]
fn who_needs_the_lift_gets_a_smaller_push() {
    let pushes = |share: f32, lift: f32, weak: Option<f32>| -> Vec<f32> {
        let settings = Settings { share, ..SETTINGS };
        let mut device = Smooth::new(hinge(), settings, LIMITS).lifting(Lift {
            share: lift,
            ..LIFT
        });
        if let Some(weak) = weak {
            device = device.sparing(weak);
        }
        let answers = walk_with(&device, &LEG, 12.0, |_, _| {});
        answers.iter().map(|[first, _]| first.torque).collect()
    };
    let same = |a: &[f32], b: &[f32]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4);
    // Somebody who needs no lift gets all of the push, who needs all of it gets the smaller one, and in between it is in between.
    for (lift, share) in [(0.0, 0.2), (0.5, 0.15), (1.0, 0.1)] {
        let (spared, plain) = (pushes(0.2, lift, Some(0.1)), pushes(share, lift, None));
        assert!(same(&spared, &plain), "{lift}");
        assert!(plain.iter().copied().fold(0.0, f32::max) > 3.0);
    }
    // It never makes the push larger, and without a number there is nothing for those who need the lift.
    assert!(same(&pushes(0.1, 1.0, Some(0.3)), &pushes(0.1, 1.0, None)));
    assert!(
        pushes(0.2, 1.0, Some(f32::NAN))
            .iter()
            .all(|torque| *torque < 0.5)
    );
}

#[test]
fn a_healthy_leg_keeps_more_of_its_push_if_the_other_one_is_weak() {
    // The winding is cool, and the housing at its limit. That only counts for somebody who can do without the device.
    let push = |needs: f32| {
        let mut warmth = Warmth::new(COOLING);
        for _ in 0..600 {
            warmth.feel(COOLING.housing + 5.0);
            for _ in 0..100 {
                warmth.spend(0.0, 0.01);
            }
        }
        let settings = Settings {
            share: 0.3,
            ..SETTINGS
        };
        let mut device = Smooth::new(hinge(), settings, LIMITS).cooled(warmth);
        device.hear_need(needs);
        let least = std::cell::Cell::new(1.0_f32);
        walk_and_look(
            &device,
            &LEG,
            20.0,
            |_, _| {},
            |device| least.set(least.get().min(device.shares()[0])),
        );
        least.get()
    };
    let (alone, half, told) = (push(0.0), push(0.5), push(1.0));
    println!("{alone} {half} {told}");
    assert!(alone < 0.8 && alone < half && half <= told && told > 0.9);
    for nonsense in [f32::NAN, -1.0] {
        assert!((push(nonsense) - alone).abs() < 1e-6);
    }
}

/// Walks with an insole that feels this share of what the calf really does, and is so sure of it. Gives how far the first device is off from statics, as a
/// share, with settings that are 30 % off.
fn with_insole(felt: impl Fn(f64) -> Option<Felt>, seconds: f64) -> (Vec<Answer>, f64) {
    with_insole_on(&Smooth::new(hinge(), TOO_LIGHT, LIMITS), felt, seconds)
}

const TOO_LIGHT: Settings = Settings {
    kg: 0.7 * SETTINGS.kg,
    ..SETTINGS
};

/// The same with this device on both legs.
fn with_insole_on(
    device: &Smooth,
    felt: impl Fn(f64) -> Option<Felt>,
    seconds: f64,
) -> (Vec<Answer>, f64) {
    let (mut devices, mut dice) = ([*device; 2], Dice(6));
    let mut last = [None::<Answer>; 2];
    let mut answers = Vec::new();
    for i in 0..((STAND + seconds) / DT) as usize {
        let time = i as f64 * DT;
        let mut pair = senses(&LEG, time, &mut dice);
        for k in [0, 1] {
            pair[k].other = last[1 - k].map_or(Some(1.0), |other| other.hold);
            // What the ankle holds without the motor is left for the calf.
            let motor = last[k].map_or(0.0, |answer| answer.torque);
            let truth = truth(&LEG, time + k as f64 * ROLLS[3] / 2.0).unwrap_or(0.0);
            devices[k].feel_calf(felt(time).map(|felt| Felt {
                calf: felt.calf * (truth as f32 - motor),
                ..felt
            }));
        }
        last = [0, 1].map(|k| devices[k].step(&pair[k], Elapsed::seconds(DT as f32)));
        if i == 500 {
            assert!(devices.iter_mut().all(Smooth::stand));
        }
        answers.push(last[0].unwrap());
    }
    let (mut error, mut size) = (0.0, 0.0);
    for (i, answer) in answers.iter().enumerate().skip(3000) {
        if let Some(truth) = truth(&LEG, i as f64 * DT).filter(|truth| *truth > 10.0) {
            error += (f64::from(answer.torque) - 0.15 * truth).powi(2);
            size += (0.15 * truth).powi(2);
        }
    }
    (answers, (error / size).sqrt())
}

const FELT: Felt = Felt {
    calf: 1.0,
    force: Some(1.0),
    sure: 1.0,
};

#[test]
fn an_insole_that_is_sure_makes_up_for_wrong_settings() {
    let (_, without) = with_insole(|_| None, 12.0);
    let (_, with) = with_insole(|_| Some(FELT), 12.0);
    let (_, unsure) = with_insole(|_| Some(Felt { sure: 0.0, ..FELT }), 12.0);
    println!("{without} {with} {unsure}");
    assert!(without > 0.25, "{without}");
    assert!(with < 0.1, "{with}");
    assert!((unsure - without).abs() < 1e-6);
}

#[test]
fn it_goes_over_smoothly_if_the_insole_breaks() {
    let (good, _) = with_insole(|_| None, 12.0);
    // While this foot carries everything, and the calf works hard.
    let breaks_at = (4_000..12_000_i32)
        .map(|i| f64::from(i) * DT)
        .find(|time| truth(&LEG, *time).is_some_and(|truth| truth > 60.0))
        .unwrap();
    for broken in [
        None,
        Some(Felt {
            calf: f32::NAN,
            ..FELT
        }),
        Some(Felt {
            sure: f32::NAN,
            ..FELT
        }),
        Some(Felt {
            sure: 0.0,
            calf: 50.0,
            ..FELT
        }),
    ] {
        let (answers, _) = with_insole(
            |time| if time < breaks_at { Some(FELT) } else { broken },
            12.0,
        );
        // It breaks while this foot carries everything, and the motor pushes.
        let breaks = (breaks_at / DT) as usize;
        assert!(answers[breaks].torque > 4.0, "{}", answers[breaks].torque);
        for (i, pair) in answers.windows(6).enumerate().skip(breaks - 10).take(100) {
            let change = f64::from(pair[5].torque - pair[0].torque) / (5.0 * DT);
            assert!(
                change.abs() < 200.0,
                "{change} N·m/s at {i} with {broken:?}"
            );
        }
        for (with, without) in answers.iter().zip(&good).skip(4500) {
            assert!((with.torque - without.torque).abs() < 0.1);
        }
    }
}

#[test]
fn what_it_feels_does_not_feed_itself() {
    // Each newton metre that the motor makes comes back with the next reading. That has to die out.
    let (answers, _) = with_insole(|_| Some(FELT), 30.0);
    assert!(
        answers
            .iter()
            .all(|answer| answer.torque.abs() < 0.15 * 1.1 * 75.0 * 9.81 * 0.145)
    );
}

#[test]
fn an_insole_does_not_change_the_push_on_a_leg_that_needs_the_lift() {
    let errors = [0.0, 0.5, 1.0].map(|share| {
        let device = Smooth::new(hinge(), TOO_LIGHT, LIMITS).lifting(Lift { share, ..LIFT });
        let (with, error) = with_insole_on(&device, |_| Some(FELT), 12.0);
        let (without, _) = with_insole_on(&device, |_| None, 12.0);
        let most = with
            .iter()
            .zip(&without)
            .map(|(with, without)| (with.torque - without.torque).abs())
            .fold(0.0, f32::max);
        println!("{share}: {error:.3}, {most:.2} N·m");
        (error, most)
    });
    // Somebody healthy gets the right torque, a weak leg the same as without an insole, and there is something in between.
    assert!(errors[0].0 < 0.1 && errors[0].1 > 2.0);
    assert!(errors[1].0 > errors[0].0 && errors[1].0 < errors[2].0);
    assert!(errors[2].1 < 0.05);
}
