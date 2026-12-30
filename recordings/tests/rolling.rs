//! The controller that needs no force sensor, only IMUs and the encoder of the motor.

use outrigger::{
    ankle::Hinge,
    footing::{Contact, Sole, arc},
    limits::Limits,
    rolling::{Answer, Rolling, Senses, Settings},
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
    sole: Sole {
        heel: -0.06,
        ball: 0.135,
        tip: 0.135,
        height: 0.083,
        imu: [0.09, -0.033],
        eye: 0.135,
    },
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

type Pair = [Senses; 2];

/// What both legs read. The second one is half a stride later.
fn senses(leg: &Roller, i: usize, dice: &mut Dice) -> Pair {
    let time = i as f64 * DT;
    [0.0, ROLLS[3] / 2.0].map(|later| {
        // Both start with the foot flat, and the shank as upright as it gets then.
        let still = time < STAND;
        let at = if still {
            0.25
        } else {
            0.25 + time - STAND + later
        };
        let [foot, shank] = leg.imus(at);
        let (tilt, lean) = (leg.foot(at).1, leg.lean(at));
        let upright = Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::new(0.0, 0.0, 9.81),
        };
        let mut noisy = |imu: Imu<f64>| Imu {
            gyro: imu.gyro.map(|x| (x + 0.002 * dice.noise()) as f32),
            accel: imu.accel.map(|x| (x + 0.02 * dice.noise()) as f32),
        };
        Senses {
            imus: if still {
                [noisy(upright), noisy(upright)]
            } else {
                [noisy(foot), noisy(shank)]
            },
            // The shank leans against the foot. Nobody knows where the encoder has its 0.
            encoder: (if still { 0.0 } else { tilt + lean }) as f32 + 1.3,
            other: None,
            distance: None,
        }
    })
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
    let (mut devices, mut dice) = ([Rolling::new(hinge(), settings, LIMITS); 2], Dice(6));
    let mut contacts = [Some(Contact::Flat); 2];
    (0..((STAND + seconds) / DT) as usize)
        .map(|i| {
            let mut pair = senses(leg, i, &mut dice);
            pair[0].other = contacts[1];
            pair[1].other = contacts[0];
            change(&mut pair, i as f64 * DT);
            let answers = [0, 1].map(|k| {
                devices[k]
                    .step(&pair[k], Elapsed::seconds(DT as f32))
                    .unwrap()
            });
            contacts = answers.map(|answer| answer.contact);
            if i == 500 {
                assert!(devices.iter_mut().all(Rolling::stand));
            }
            answers
        })
        .collect()
}

/// What the ankle has to hold while only this foot carries, by statics, in N·m. `None` while both feet do or this one flies.
fn truth(leg: &Roller, time: f64) -> Option<f64> {
    let at = 0.25 + time - STAND;
    let ((_, tilt, touch), other) = (leg.foot(at), leg.foot(at + ROLLS[3] / 2.0).2);
    let place = match touch {
        Touch::Ball => leg.ball,
        Touch::Flat => f64::from(arc(leg.lean(at) as f32, 0.279, 0.04, leg.height as f32)),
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
            assert!(answer.doubts.sure(), "{:?} at {i}", answer.doubts);
            if let Some(truth) = truth(&leg, i as f64 * DT) {
                let truth = 0.15 * truth.max(0.0);
                error += (f64::from(answer.torque) - truth).powi(2);
                size += truth * truth;
            }
        }
        let error = (error / size).sqrt();
        // The truth jumps when the heel comes up, and the motor must not.
        assert!(error < 0.25, "{error} at {slope}");
    }
}

#[test]
fn keeps_the_cuff_snug_as_soon_as_the_foot_carries() {
    let snug = Settings {
        snug: 1.5,
        ..SETTINGS
    };
    let least = |settings: Settings| {
        let answers = walk(settings, &LEG, 12.0, |_, _| {});
        // The foot has just become flat, and the shank still leans back.
        let begin = ((6.0 * ROLLS[3] - 0.25 + STAND + 0.15) / DT) as usize;
        answers[begin][0].torque
    };
    assert!(
        least(SETTINGS) < 0.5 && least(snug) > 1.2,
        "{} and {}",
        least(SETTINGS),
        least(snug)
    );
}

#[test]
fn does_not_push_in_the_air() {
    let answers = walk(SETTINGS, &LEG, 12.0, |_, _| {});
    // It notices late that the foot has left the floor, but the other foot carries by then.
    let flies = |i: usize| LEG.foot(0.25 + i as f64 * DT - STAND).2 == Touch::Air;
    for (i, [answer, _]) in answers.iter().enumerate().skip(3000) {
        if (i - 40..=i).all(flies) {
            assert!(answer.torque < 0.5, "{} at {i}", answer.torque);
        }
    }
}

#[test]
fn gives_nothing_while_nothing_moves() {
    // Somebody who sits or stands still. It cannot tell how much the feet carry.
    let answers = walk(SETTINGS, &LEG, 0.0, |_, _| {});
    assert!(answers.iter().flatten().all(|answer| answer.torque == 0.0));
    // And when a walk ends with one foot in front, it stops after a while.
    let answers = walk(SETTINGS, &LEG, 10.0, |pair, time| {
        if time > 6.0 {
            for senses in pair {
                senses.imus = [Imu {
                    gyro: Vector3::zeros(),
                    accel: Vector3::new(0.0, 0.0, 9.81),
                }; 2];
                senses.encoder = 1.4;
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
fn never_pushes_before_it_knows_where_zero_is() {
    let (mut device, mut dice) = (Rolling::new(hinge(), SETTINGS, LIMITS), Dice(6));
    for i in 0..5000 {
        let [mut mine, _] = senses(&LEG, i, &mut dice);
        mine.other = Some(Contact::Air);
        assert_eq!(
            device
                .step(&mine, Elapsed::seconds(DT as f32))
                .unwrap()
                .torque,
            0.0
        );
    }
}

/// Breaks something of the first leg at 8 s. Gives how long it still pushes after that, in s.
fn breaks(change: impl Fn(&mut Senses)) -> f64 {
    let answers = walk(SETTINGS, &LEG, 12.0, |pair, time| {
        if time >= 8.0 {
            change(&mut pair[0]);
        }
    });
    assert!(answers[3900][0].doubts.sure());
    let after = answers[4000..]
        .iter()
        .rposition(|[answer, _]| answer.torque != 0.0);
    after.map_or(0.0, |last| last as f64 * DT)
}

#[test]
fn lets_go_if_something_breaks() {
    assert!(breaks(|senses| senses.imus[0].accel.x = f32::NAN) <= 0.03);
    assert!(breaks(|senses| senses.imus[0].gyro.y = f32::NAN) <= 0.03);
    assert!(breaks(|senses| senses.imus[1].gyro.y = f32::NAN) <= 0.03);
    assert!(breaks(|senses| senses.encoder = f32::NAN) <= 0.03);
    // The other device is silent.
    let answers = walk(SETTINGS, &LEG, 5.0, |pair, time| {
        pair[0].other = pair[0].other.filter(|_| time < 4.0);
    });
    assert!(answers.last().unwrap()[0].doubts.nonsense);
    assert!(breaks(|senses| senses.other = None) <= 0.03);
    // The encoder hangs.
    assert!(breaks(|senses| senses.encoder = 1.3) <= 1.2);
    // The IMU on the foot hangs.
    assert!(
        breaks(|senses| senses.imus[0] = Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::new(0.0, 0.0, 9.81)
        }) <= 1.2
    );
}

#[test]
fn notices_a_foot_imu_that_has_slipped() {
    // By 25°. The tilt follows that slowly, and after three steps the foot seems to stand on a slope that nobody walks on.
    let (sin, cos) = 25_f32.to_radians().sin_cos();
    let slips = |senses: &mut Senses| {
        let accel = senses.imus[0].accel;
        senses.imus[0].accel = Vector3::new(
            cos * accel.x + sin * accel.z,
            accel.y,
            cos * accel.z - sin * accel.x,
        );
    };
    assert!(breaks(slips) <= 3.3, "{}", breaks(slips));
}

#[test]
fn works_uphill_and_downhill() {
    for slope in [0.1, -0.1] {
        let leg = Roller { slope, ..LEG };
        let answers = walk(SETTINGS, &leg, 10.0, |_, _| {});
        assert!(
            answers[3000..]
                .iter()
                .all(|[answer, _]| answer.doubts.sure())
        );
        assert!(
            answers[3000..]
                .iter()
                .any(|[answer, _]| answer.torque > 8.0)
        );
    }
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
                leg: bad,
                ..SETTINGS
            },
            Settings {
                sole: Sole {
                    height: bad,
                    ..SETTINGS.sole
                },
                ..SETTINGS
            },
        ] {
            assert!(
                walk(settings, &LEG, 5.0, |_, _| {})
                    .iter()
                    .flatten()
                    .all(|answer| answer.torque == 0.0)
            );
        }
    }
    let mut device = Rolling::new(hinge(), SETTINGS, LIMITS);
    let mut dice = Dice(1);
    assert!(
        device
            .step(&senses(&LEG, 0, &mut dice)[0], Elapsed::seconds(f32::NAN))
            .is_none()
    );
}

#[test]
fn learns_how_long_the_weight_takes_to_shift_and_lets_go_by_then() {
    // The other foot lands so many s before this one leaves the floor. It notices both a bit late.
    for truth in [0.08, 0.20] {
        let (mut device, mut dice) = (Rolling::new(hinge(), SETTINGS, LIMITS), Dice(6));
        let mut last = 0.0;
        for i in 0..12_000 {
            let [mut mine, _] = senses(&LEG, i, &mut dice);
            let stride = (0.25 + i as f64 * DT - STAND).rem_euclid(ROLLS[3]);
            let flies = stride < ROLLS[2] - truth && stride > 0.1;
            mine.other = Some(if flies && i > 1000 {
                Contact::Air
            } else {
                Contact::Flat
            });
            let answer = device.step(&mine, Elapsed::seconds(DT as f32)).unwrap();
            if i == 500 {
                assert!(device.stand());
            }
            // Which share of the weight it takes this foot to carry, 10 ms before it leaves the floor.
            if i > 10_000 && (stride - (ROLLS[2] - 0.01)).abs() < DT / 2.0 {
                let (sin, cos) = LEG.foot(stride).1.sin_cos();
                let whole = 75.0 * 9.81 * (LEG.ball * cos + LEG.height * sin);
                last = f64::from(answer.needs.unwrap()) / whole;
            }
        }
        // If it goes very fast, it is late, because it takes 50 ms to notice that a foot has left.
        assert!(
            last > 0.0 && last < if truth > 0.1 { 0.35 } else { 0.55 },
            "{last} at {truth}"
        );
        let late = f64::from(device.shifts()) - truth;
        assert!(
            (-0.01..0.06).contains(&late),
            "{} instead of {truth}",
            device.shifts()
        );
    }
}

#[test]
fn both_let_go_if_one_does_not_know() {
    let answers = walk(SETTINGS, &LEG, 12.0, |pair, time| {
        if time >= 8.0 {
            pair[0].imus[0].gyro.y = f32::NAN;
        }
    });
    assert!(
        answers[3000..4000]
            .iter()
            .any(|[_, other]| other.torque > 5.0)
    );
    assert!(
        answers[4015..]
            .iter()
            .flatten()
            .all(|answer| answer.torque == 0.0)
    );
}

#[test]
fn has_no_jump_when_the_heel_comes_up() {
    let answers = walk(SETTINGS, &LEG, 30.0, |_, _| {});
    // Later it knows where the pressure is. Statics changes slowly there, so the motor should, too.
    for i in 10_000..answers.len() {
        let time = i as f64 * DT;
        if (
            LEG.foot(0.25 + time - STAND).2,
            LEG.foot(0.25 + time - STAND - 0.04).2,
        ) == (Touch::Ball, Touch::Ball)
        {
            let change = answers[i][0].torque - answers[i - 5][0].torque;
            assert!(change < 1.5, "{change} N·m in 10 ms at {time}");
        }
    }
}

/// What a distance sensor beside the ball reads, that hangs 0.05 m above the sole, in m.
fn distance(leg: &Roller, at: f64) -> f32 {
    (0.05 + leg.gap(at, leg.ball)) as f32
}

/// Like `walk`, with distance sensors. `held` keeps the foot of the first leg still in the air from that time on, 5 cm above the floor.
fn walk_with_eyes(seconds: f64, held: f64) -> Vec<[Answer; 2]> {
    walk(SETTINGS, &LEG, seconds, |pair, time| {
        for (senses, later) in pair.iter_mut().zip([0.0, ROLLS[3] / 2.0]) {
            let at = if time < STAND {
                0.25
            } else {
                0.25 + time - STAND + later
            };
            senses.distance = Some(distance(&LEG, at));
        }
        if time > held {
            pair[0].imus = [Imu {
                gyro: Vector3::zeros(),
                accel: Vector3::new(0.0, 0.0, 9.81),
            }; 2];
            pair[0].distance = Some(0.10);
        }
    })
}

#[test]
fn sees_that_a_still_foot_is_in_the_air() {
    let held = 8.3;
    let answers = walk_with_eyes(10.0, held);
    let begin = (held / DT) as usize;
    assert!(
        answers[begin + 100..]
            .iter()
            .all(|[answer, _]| answer.contact == Some(Contact::Air))
    );
    // Without the sensor, it takes the foot for one that stands.
    let blind = walk(SETTINGS, &LEG, 10.0, |pair, time| {
        if time > held {
            pair[0].imus = [Imu {
                gyro: Vector3::zeros(),
                accel: Vector3::new(0.0, 0.0, 9.81),
            }; 2];
        }
    });
    assert!(
        blind[begin + 100..]
            .iter()
            .all(|[answer, _]| answer.contact != Some(Contact::Air))
    );
}

#[test]
fn sees_a_foot_that_is_lifted_slowly() {
    // Straight up by 5 cm in a second. That is far too slow for an IMU.
    let lifts = |sees: bool| {
        walk(SETTINGS, &LEG, 6.0, |pair, time| {
            for senses in pair.iter_mut() {
                senses.imus = [Imu {
                    gyro: Vector3::zeros(),
                    accel: Vector3::new(0.0, 0.0, 9.81),
                }; 2];
                senses.encoder = 1.3;
                senses.distance = sees.then_some(0.05);
            }
            if sees {
                pair[0].distance = Some(0.05 + 0.05 * (time - 5.0).clamp(0.0, 1.0) as f32);
            }
        })
    };
    let last = |answers: &[[Answer; 2]]| answers.last().unwrap()[0].contact;
    assert_eq!(
        (last(&lifts(false)), last(&lifts(true))),
        (Some(Contact::Flat), Some(Contact::Air))
    );
}

#[test]
fn does_as_well_as_before_if_the_sensor_fails() {
    let blind = walk(SETTINGS, &LEG, 8.0, |_, _| {});
    // It sees nothing after 5 s, or nonsense.
    for nonsense in [None, Some(f32::NAN), Some(-1.0)] {
        let broken = walk(SETTINGS, &LEG, 8.0, |pair, time| {
            let at = if time < STAND {
                0.25
            } else {
                0.25 + time - STAND
            };
            pair[0].distance = if time < 5.0 {
                Some(distance(&LEG, at))
            } else {
                nonsense
            };
        });
        for ([broken, _], [blind, _]) in broken.iter().zip(&blind).skip(3700) {
            assert!(
                (broken.torque - blind.torque).abs() < 1.0,
                "{} instead of {}",
                broken.torque,
                blind.torque
            );
        }
    }
}

#[test]
fn does_not_push_if_the_sensor_always_sees_a_large_distance() {
    // It has come loose and looks to the side.
    let answers = walk(SETTINGS, &LEG, 8.0, |pair, time| {
        pair[0].distance = Some(if time < 4.0 { 0.05 } else { 0.6 });
    });
    assert!(
        answers[2100..]
            .iter()
            .all(|[answer, _]| answer.torque == 0.0)
    );
}
