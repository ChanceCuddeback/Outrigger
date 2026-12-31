//! Which part of the foot stands still.

use outrigger::footing::{Contact, Footing, Motion, Sole, arc};
use recordings::made_up::{Dice, ROLLS, Roller, Touch};
use trimline::skeg::{Controller, Elapsed};

const TICK: Elapsed<f32> = Elapsed {
    since_last: 0.002,
    give_or_take: 0.0,
};
const LEG: Roller = Roller {
    heel: -0.06,
    ball: 0.135,
    height: 0.083,
    imu: [0.09, -0.033],
    slope: 0.0,
    length: 1.2,
};

fn sole(leg: &Roller) -> Sole {
    Sole {
        heel: leg.heel as f32,
        ball: leg.ball as f32,
        tip: leg.ball as f32,
        height: leg.height as f32,
        imu: leg.imu.map(|x| x as f32),
        eye: leg.ball as f32,
    }
}

/// Tilt, rate and push of the foot at this time, with noise and a gyroscope that is a bit off.
fn motion(leg: &Roller, time: f64, dice: &mut Dice) -> Motion {
    let [foot, _] = leg.imus(time);
    let (_, tilt, _) = leg.foot(time);
    let (sin, cos) = tilt.sin_cos();
    let (x, z) = (
        foot.accel.x + 0.02 * dice.noise(),
        foot.accel.z + 0.02 * dice.noise(),
    );
    Motion {
        tilt: (tilt + 0.01) as f32,
        rate: (-foot.gyro.y + 0.005 + 0.002 * dice.noise()) as f32,
        push: [
            (x * cos - z * sin) as f32,
            (x * sin + z * cos - 9.81) as f32,
        ],
        gap: None,
    }
}

/// Walks for so many strides. Gives what was found and what is true.
fn walk(leg: &Roller, footing: &mut Footing, strides: usize) -> Vec<(Contact, Touch)> {
    let mut dice = Dice(4);
    (0..(strides as f64 * ROLLS[3] / 0.002) as usize)
        .map(|i| {
            // It begins in the middle of flat.
            let time = 0.25 + i as f64 * 0.002;
            (
                footing.step(&motion(leg, time, &mut dice), TICK).unwrap(),
                leg.foot(time).2,
            )
        })
        .collect()
}

#[test]
fn finds_what_touches_the_floor() {
    for slope in [0.0, 0.15, -0.15] {
        let leg = Roller { slope, ..LEG };
        let all = walk(&leg, &mut Footing::new(sole(&leg)), 10);
        let right = |touch: Touch, found: &[Contact]| {
            let these: Vec<_> = all
                .iter()
                .skip(500)
                .filter(|(_, truth)| *truth == touch)
                .collect();
            these
                .iter()
                .filter(|(contact, _)| found.contains(contact))
                .count() as f64
                / these.len() as f64
        };
        assert!(
            right(Touch::Air, &[Contact::Air]) > 0.75,
            "air {} at {slope}",
            right(Touch::Air, &[Contact::Air])
        );
        assert!(
            right(Touch::Flat, &[Contact::Flat]) > 0.9,
            "flat {} at {slope}",
            right(Touch::Flat, &[Contact::Flat])
        );
        assert!(
            right(Touch::Ball, &[Contact::Ball, Contact::Flat]) > 0.95,
            "ball at {slope}"
        );
        // Heel up is found after a few degrees.
        assert!(
            right(Touch::Ball, &[Contact::Ball]) > 0.7,
            "ball {} at {slope}",
            right(Touch::Ball, &[Contact::Ball])
        );
    }
}

#[test]
fn learns_where_the_ball_is() {
    for wrong in [0.7, 1.3] {
        let start = Sole {
            ball: 0.135 * wrong,
            tip: 0.135 * wrong + 0.02,
            ..sole(&LEG)
        };
        let mut footing = Footing::new(start);
        walk(&LEG, &mut footing, 20);
        let found = footing.sole();
        assert!((found.ball - 0.135).abs() < 0.01, "{found:?}");
        // The tip keeps its distance.
        assert!((found.tip - found.ball - 0.02).abs() < 1e-5);
    }
}

#[test]
fn a_foot_that_dangles_is_mostly_in_the_air() {
    // It swings back and forth in the air, as while somebody sits on a wall.
    let mut footing = Footing::new(sole(&LEG));
    let mut on = 0;
    for i in 0..5000 {
        let time = i as f32 * 0.002;
        let (sin, cos) = (5.0 * time).sin_cos();
        // Around the knee, 0.4 m above.
        let (tilt, rate, change) = (0.5 * sin, 2.5 * cos, -12.5 * sin);
        let (s, c) = tilt.sin_cos();
        let push = [
            0.4 * (change * c - rate * rate * s),
            0.4 * (change * s + rate * rate * c),
        ];
        let contact = footing
            .step(
                &Motion {
                    tilt,
                    rate,
                    push,
                    gap: None,
                },
                TICK,
            )
            .unwrap();
        on += usize::from(i > 1000 && matches!(contact, Contact::Flat | Contact::Ball));
    }
    // For a moment at each end it does stand still. It must not take the foot for one that carries most of the time.
    assert!(on < 2000, "{on} of 4000");
}

#[test]
fn does_not_remember_bad_readings() {
    let mut footing = Footing::new(sole(&LEG));
    walk(&LEG, &mut footing, 2);
    let before = footing.state();
    for motion in [
        Motion {
            tilt: f32::NAN,
            rate: 0.0,
            push: [0.0; 2],
            gap: None,
        },
        Motion {
            tilt: 0.0,
            rate: f32::INFINITY,
            push: [0.0; 2],
            gap: None,
        },
        Motion {
            tilt: 0.0,
            rate: 0.0,
            push: [0.0, f32::NAN],
            gap: None,
        },
    ] {
        assert_eq!(footing.step(&motion, TICK), None);
    }
    assert_eq!(
        footing.step(
            &Motion {
                tilt: 0.0,
                rate: 0.0,
                push: [0.0; 2],
                gap: None,
            },
            Elapsed::seconds(f32::NAN)
        ),
        None
    );
    assert_eq!(footing.state(), before);
}

#[test]
fn the_arc_is_a_wheel() {
    // A wheel of 0.3 m under the shank, whose middle is 0.04 m in front of it. Roll it, and see where it touches the floor.
    let (radius, offset, height) = (0.3_f64, 0.04, 0.08);
    for lean in [-0.4_f64, 0.0, 0.2, 0.5] {
        // The middle of the wheel relative to the ankle, along the shank and across. Its lowest point is right below.
        let (across, along) = (offset, radius - height);
        let middle = across * lean.cos() + along * lean.sin();
        assert!(
            (f64::from(arc(
                lean as f32,
                radius as f32,
                offset as f32,
                height as f32
            )) - middle)
                .abs()
                < 1e-6
        );
    }
}

#[test]
fn a_pause_with_the_heel_up_is_no_new_ground() {
    let mut footing = Footing::new(sole(&LEG));
    let mut run = |tilt: f32, rate: f32, seconds: f32| {
        let mut contact = Contact::Air;
        for _ in 0..(seconds / 0.002) as usize {
            // Around the ball, slowly, so the IMU hardly feels a push.
            contact = footing
                .step(
                    &Motion {
                        tilt,
                        rate,
                        push: [0.0; 2],
                        gap: None,
                    },
                    TICK,
                )
                .unwrap();
        }
        (contact, footing.ground())
    };
    run(0.0, 0.0, 1.0);
    for i in 0..200 {
        run(-0.0025 * i as f32, -1.25, 0.002);
    }
    let (contact, ground) = run(-0.5, 0.0, 1.0);
    assert!(
        contact == Contact::Ball && ground.abs() < 0.05,
        "{contact:?} on {ground}"
    );
}

#[test]
fn a_bounce_is_no_step() {
    // The foot lands, and 20 ms later it jumps up with 2 m/s, and gets slower until it stands again.
    let (mut footing, mut dice) = (Footing::new(sole(&LEG)), Dice(4));
    let bounces = 3.0 * ROLLS[3] + 0.02;
    let mut missed = 0;
    for i in 0..(3.6 * ROLLS[3] / 0.002) as usize {
        let time = 0.25 + i as f64 * 0.002;
        let mut motion = motion(&LEG, time, &mut dice);
        let since = time - bounces;
        if (0.0..0.01).contains(&since) {
            motion.push[1] += 200.0;
        } else if (0.01..0.067).contains(&since) {
            motion.push[1] -= 35.0;
        }
        let contact = footing.step(&motion, TICK).unwrap();
        // From 30 ms after it has landed until the heel comes up.
        missed += usize::from(since > 0.01 && since < 0.3 && contact == Contact::Air);
    }
    assert!(missed < 10, "{missed}");
}

#[test]
fn a_foot_that_slides_teaches_nothing() {
    // While the heel comes up, the whole foot also slides forward. So it does not turn around the ball.
    let (mut footing, mut dice) = (Footing::new(sole(&LEG)), Dice(4));
    for i in 0..(10.0 * ROLLS[3] / 0.002) as usize {
        let time = 0.25 + i as f64 * 0.002;
        let mut motion = motion(&LEG, time, &mut dice);
        if LEG.foot(time).2 == Touch::Ball {
            motion.push[0] += 6.0;
        }
        footing.step(&motion, TICK).unwrap();
    }
    assert!(
        (footing.sole().ball - 0.135).abs() < 0.01,
        "{:?}",
        footing.sole()
    );
}

#[test]
fn feels_a_hard_landing_even_if_the_speed_has_drifted() {
    let (mut footing, mut dice) = (Footing::new(sole(&LEG)), Dice(4));
    let mut late = Vec::new();
    for i in 0..(8.0 * ROLLS[3] / 0.002) as usize {
        let time = 0.25 + i as f64 * 0.002;
        let mut motion = motion(&LEG, time, &mut dice);
        let since = time.rem_euclid(ROLLS[3]);
        if LEG.foot(time).2 == Touch::Air {
            // The tilt is a bit wrong, so a part of gravity adds up to 0.9 m/s.
            motion.push[0] += 2.0;
        } else if (0.01..0.016).contains(&since) {
            // The toes go down by now.
            motion.push[1] += 100.0;
        }
        let contact = footing.step(&motion, TICK).unwrap();
        if i > 1000 && (0.04..0.08).contains(&since) {
            late.push(contact == Contact::Air);
        }
    }
    assert!(!late.is_empty() && late.iter().all(|late| !late));
}

#[test]
fn starts_anew_after_a_gap() {
    let mut footing = Footing::new(sole(&LEG));
    walk(&LEG, &mut footing, 2);
    // It may be anywhere by now, so it first has to land again.
    let still = Motion {
        tilt: 0.0,
        rate: 0.0,
        push: [0.0; 2],
        gap: None,
    };
    assert_eq!(
        footing.step(&still, Elapsed::seconds(0.3)),
        Some(Contact::Air)
    );
}

#[test]
fn a_heel_may_land_before_the_ball_does() {
    // With the sensor, landing is noticed as soon as without it.
    let landed = |sees: bool| {
        let (mut footing, mut dice) = (Footing::new(sole(&LEG)), Dice(4));
        let mut on = 0;
        for i in 0..(6.0 * ROLLS[3] / 0.002) as usize {
            let time = 0.25 + i as f64 * 0.002;
            let mut motion = motion(&LEG, time, &mut dice);
            // A real heel is round, so the ball is further up than with a sharp one, if the toes are up.
            let round = 0.1 * LEG.foot(time).1.max(0.0);
            motion.gap = sees.then_some((LEG.gap(time, LEG.ball) + round) as f32);
            let contact = footing.step(&motion, TICK).unwrap();
            on +=
                usize::from(i > 1000 && LEG.foot(time).2 == Touch::Heel && contact != Contact::Air);
        }
        on
    };
    assert!(
        landed(false) > 150 && landed(true) >= landed(false),
        "{} and {}",
        landed(false),
        landed(true)
    );
}

#[test]
fn a_foot_that_is_put_down_gently_counts_if_the_sensor_sees_the_floor() {
    let put_down = |sees: bool| {
        let mut footing = Footing::new(sole(&LEG));
        let mut contact = Contact::Air;
        for i in 0..2000 {
            // After a gap, it does not know where it is. Then it is lowered to the floor within a second, without a jolt.
            let gap = (0.05 * (1.0 - i as f32 / 500.0)).max(0.0);
            let time = if i == 0 { Elapsed::seconds(1.0) } else { TICK };
            let still = Motion {
                tilt: 0.0,
                rate: 0.0,
                push: [0.0; 2],
                gap: sees.then_some(gap),
            };
            contact = footing.step(&still, time).unwrap();
        }
        contact
    };
    assert_eq!(
        (put_down(false), put_down(true)),
        (Contact::Air, Contact::Flat)
    );
}

#[test]
fn a_blind_sensor_is_forgotten() {
    // It has seen a foot in the air, and then sees nothing anymore. A single miss does not matter.
    let mut footing = Footing::new(sole(&LEG));
    let mut run = |gap: Option<f32>, count: usize| {
        let still = Motion {
            tilt: 0.0,
            rate: 0.0,
            push: [0.0; 2],
            gap,
        };
        (0..count)
            .map(|_| footing.step(&still, TICK).unwrap())
            .last()
            .unwrap()
    };
    assert_eq!(run(Some(0.1), 100), Contact::Air);
    assert_eq!(run(None, 5), Contact::Air);
    assert_eq!(run(Some(0.1), 5), Contact::Air);
    run(None, 200);
    let push = Motion {
        tilt: 0.0,
        rate: 0.0,
        push: [0.0, 20.0],
        gap: None,
    };
    footing.step(&push, TICK).unwrap();
    let still = Motion {
        tilt: 0.0,
        rate: 0.0,
        push: [0.0; 2],
        gap: None,
    };
    let last = (0..100).map(|_| footing.step(&still, TICK).unwrap()).last();
    assert_eq!(last, Some(Contact::Flat));
}

#[test]
fn a_late_sensor_does_not_hide_a_hard_landing() {
    let (mut footing, mut dice) = (Footing::new(sole(&LEG)), Dice(4));
    for i in 0..(8.0 * ROLLS[3] / 0.002) as usize {
        let time = 0.25 + i as f64 * 0.002;
        let mut motion = motion(&LEG, time, &mut dice);
        let since = time.rem_euclid(ROLLS[3]);
        if (0.01..0.016).contains(&since) {
            motion.push[1] += 100.0;
        }
        // The foot has come down fast. For 30 ms, the sensor still says that it is 10 cm higher.
        let late = if (0.03..1.0).contains(&since) {
            0.0
        } else {
            0.1
        };
        motion.gap = Some((LEG.gap(time, LEG.ball) + late) as f32);
        let contact = footing.step(&motion, TICK).unwrap();
        if i > 1000 && (0.018..0.1).contains(&since) {
            assert_ne!(contact, Contact::Air, "{since} s after it has landed");
        }
    }
}

#[test]
fn finds_a_foot_that_shakes_on_the_floor() {
    // The speed has drifted by 0.9 m/s in the air, and the floor shakes, so that the foot is never calm.
    let found = |sees: bool| {
        let (mut footing, mut dice) = (Footing::new(sole(&LEG)), Dice(4));
        let mut on = 0;
        for i in 0..(8.0 * ROLLS[3] / 0.002) as usize {
            let time = 0.25 + i as f64 * 0.002;
            let mut motion = motion(&LEG, time, &mut dice);
            match LEG.foot(time).2 {
                Touch::Air => motion.push[0] += 2.0,
                _ => motion.push[0] += if i % 2 == 0 { 8.0 } else { -8.0 },
            }
            motion.gap = sees.then_some(LEG.gap(time, LEG.ball) as f32);
            let contact = footing.step(&motion, TICK).unwrap();
            on +=
                usize::from(i > 1000 && LEG.foot(time).2 == Touch::Flat && contact != Contact::Air);
        }
        on
    };
    assert!(
        found(true) > 2 * found(false) + 300,
        "{} and {}",
        found(false),
        found(true)
    );
}
