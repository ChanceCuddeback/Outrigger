//! The cuff, compared with formulas, and with the course in Python.

use std::f64::consts::PI;

use outrigger::fit::{FitCheck, Sweep};
use outrigger_sim::cuff::{Cuff, Worn};

const STEP: f64 = 0.002;

/// Only a spring with slack: nothing gets lost, and nothing changes with time.
fn spring() -> Cuff {
    Cuff {
        stiffening: 0.0,
        creep: 0.0,
        damping: 0.0,
        drag: 0.0,
        ..Cuff::default()
    }
}

/// A frame that does not turn, because the drag holds it.
fn held(cuff: Cuff) -> Cuff {
    Cuff { drag: 1e6, ..cuff }
}

/// Numbers from -1 to 1 that look random. (xorshift)
fn noise() -> impl FnMut() -> f64 {
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 52) as f64 - 1.0
    }
}

fn assert_near(is: f64, should: f64, by: f64) {
    assert!((is - should).abs() <= by, "{is} instead of {should}");
}

#[test]
fn a_steady_torque_reaches_the_ankle_but_for_the_drag() {
    for (motor, drag) in [(20.0, 0.0), (-20.0, 0.0), (20.0, 0.75), (-20.0, 0.75)] {
        let mut worn = Worn::new(
            Cuff {
                drag,
                ..Cuff::default()
            },
            0.1,
        );
        let last = (0..10_000)
            .map(|_| worn.step(motor, 0.1, 0.0, STEP))
            .last()
            .unwrap();
        // Without drag it creeps to the end. With drag, it gets stuck a bit earlier.
        assert_near(last.abs(), 20.0 - drag, 0.01);
        assert!(last * motor > 0.0);
    }
    // Too weak for the drag, so nothing moves.
    let mut worn = Worn::new(Cuff::default(), 0.1);
    for _ in 0..1000 {
        assert_near(worn.step(0.74, 0.1, 0.0, STEP), 0.0, 0.0);
    }
    assert_near(worn.angle(), 0.1, 0.0);
}

#[test]
fn the_drag_works_against_the_motion() {
    // The toes go up at 0.2 rad/s, and push the frame back against the motor. And then down.
    for (rate, torque) in [(0.2, 20.75), (-0.2, 19.25)] {
        let cuff = Cuff {
            creep: 0.0,
            ..Cuff::default()
        };
        let mut worn = Worn::new(cuff, 0.0);
        let last = (0..1000)
            .map(|i| worn.step(20.0, rate * STEP * f64::from(i), rate, STEP))
            .last();
        assert_near(last.unwrap(), torque, 1e-6);
        assert_near(worn.rate(), rate, 1e-6);
    }
}

#[test]
fn nothing_comes_through_within_the_slack_and_all_of_it_after_that() {
    let cuff = held(Cuff {
        stiffening: 6.0,
        ..spring()
    });
    let mut worn = Worn::new(cuff, 0.0);
    for i in -2000..=2000 {
        let ankle = f64::from(i) * 1e-4;
        worn.step(0.0, ankle, 0.0, STEP);
        // The second step holds the ankle still.
        let torque = worn.step(0.0, ankle, 0.0, STEP);
        let squeeze = (ankle.abs() - cuff.slack).max(0.0);
        let law = 300.0 / 6.0 * ((6.0 * squeeze).exp() - 1.0);
        assert_near(torque, law.copysign(ankle), 1e-9);
        assert_near(worn.squeeze(), squeeze, 1e-12);
        if ankle.abs() < 1.5_f64.to_radians() {
            assert_near(torque, 0.0, 0.0);
        }
    }
}

#[test]
fn far_beyond_it_goes_on_in_a_straight_line() {
    let cuff = held(Cuff {
        stiffening: 60.0,
        ..spring()
    });
    let mut torques = [0.0; 3];
    for (torque, ankle) in torques.iter_mut().zip([1.0, 2.0, 3.0]) {
        let mut worn = Worn::new(cuff, 0.0);
        worn.step(0.0, ankle, 0.0, STEP);
        *torque = worn.step(0.0, ankle, 0.0, STEP);
    }
    assert_near(torques[1] - torques[0], 300.0 * Cuff::STIFFEST, 1e-6);
    assert_near(torques[2] - torques[1], 300.0 * Cuff::STIFFEST, 1e-6);
}

/// Shakes it, and gives the largest error of the energy and all the energy that went in or out, both in J.
fn balance(cuff: Cuff, seconds: f64) -> (f64, f64) {
    let mut random = noise();
    let mut worn = Worn::new(cuff, 0.0);
    let (mut ankle, mut rate, mut motor) = (0.0, 0.0, 0.0);
    let (mut work, mut all, mut worst, mut lost) = (0.0, 0.0, 0.0_f64, 0.0);
    for i in 0..5000 {
        if i % 20 == 0 {
            // It goes back when it is far away.
            rate = 4.0 * random() - 5.0 * ankle;
            motor = 30.0 * random();
        }
        let before = worn.angle();
        let torque = worn.step(motor, ankle, rate, seconds);
        ankle += rate * seconds;
        // The motor turns the frame the other way than the encoder counts. The ankle works when it goes against the cuff.
        let put_in = -motor * (worn.angle() - before) + torque * rate * seconds;
        work += put_in;
        all += put_in.abs();
        let kinetic = cuff.rotor * worn.rate().powi(2) / 2.0;
        worst = worst.max((work - worn.stored() - kinetic - worn.lost()).abs());
        assert!(worn.stored() >= -1e-12);
        assert!(worn.lost() >= lost - 1e-9, "{} after {lost}", worn.lost());
        lost = worn.lost();
    }
    (worst, all)
}

#[test]
fn no_energy_appears_or_disappears() {
    let default = Cuff::default();
    let cuffs = [
        default,
        spring(),
        Cuff {
            creep: 2.0,
            relaxation: 0.02,
            damping: 0.0,
            ..default
        },
        Cuff {
            stiffness: 3000.0,
            stiffening: 30.0,
            ..default
        },
        Cuff {
            stiffness: 1e6,
            damping: 0.0,
            drag: 0.0,
            ..default
        },
        Cuff {
            slack: 0.0,
            damping: 30.0,
            ..default
        },
    ];
    // A heavier rotor hits the flesh harder.
    let heavy = cuffs.map(|cuff| Cuff {
        rotor: 0.01,
        ..cuff
    });
    for cuff in cuffs.into_iter().chain(heavy) {
        for seconds in [0.0005, STEP, 0.01] {
            let (worst, all) = balance(cuff, seconds);
            assert!(all > 1.0, "{all}");
            assert!(
                worst < 1e-6 * all,
                "{worst} J of {all} J with {cuff:?} at {seconds}"
            );
        }
    }
    // Nothing takes energy away here, so there must not be heat either.
    let mut worn = Worn::new(spring(), 0.0);
    for _ in 0..5000 {
        worn.step(10.0, 0.0, 0.0, STEP);
    }
    assert_near(worn.lost(), 0.0, 1e-7);
}

#[test]
fn an_ankle_that_speeds_up_keeps_the_balance_nearly() {
    // The step only knows how fast the ankle is at its start.
    let errors = [STEP, STEP / 4.0].map(|step| {
        let mut worn = Worn::new(Cuff::default(), 0.0);
        let (mut work, mut all, mut worst) = (0.0, 0.0, 0.0_f64);
        for i in 0..(1.0 / step).round() as usize {
            let time = i as f64 * step;
            let ankle = |time: f64| 0.2 * (12.0 * time).sin();
            let before = worn.angle();
            let torque = worn.step(
                20.0 * (15.0 * time).sin(),
                ankle(time),
                2.4 * (12.0 * time).cos(),
                step,
            );
            let put_in = -20.0 * (15.0 * time).sin() * (worn.angle() - before)
                + torque * (ankle(time + step) - ankle(time));
            work += put_in;
            all += put_in.abs();
            let kinetic = Cuff::default().rotor * worn.rate().powi(2) / 2.0;
            worst = worst.max((work - worn.stored() - kinetic - worn.lost()).abs());
        }
        worst / all
    });
    println!("{errors:?}");
    assert!(
        errors[0] < 0.01 && errors[1] < 0.4 * errors[0],
        "{errors:?}"
    );
}

/// Squeezes a held frame and lets go again, at an even speed. Gives the energy that did not come back, in J.
fn lost_in_a_loop(cuff: Cuff, seconds: f64) -> f64 {
    let mut worn = Worn::new(held(cuff), 0.0);
    let (steps, most) = (2000, 0.1);
    let step = seconds / f64::from(steps);
    let mut work = 0.0;
    for i in 0..steps {
        let there = i < steps / 2;
        let rate = if there { 2.0 } else { -2.0 } * most / seconds;
        let ankle = rate * step * f64::from(if there { i } else { i - steps });
        work += worn.step(0.0, ankle, rate, step) * rate * step;
    }
    assert_near(work, worn.stored() + worn.lost(), 1e-6);
    work
}

#[test]
fn it_gives_back_less_than_it_took() {
    let creeps = Cuff {
        damping: 0.0,
        slack: 0.0,
        ..Cuff::default()
    };
    let springs = Cuff {
        creep: 0.0,
        ..creeps
    };
    assert_near(lost_in_a_loop(springs, 2.0), 0.0, 1e-9);
    // Energy of the curve, k/a²·(exp(a·x) - 1 - a·x), of which a part gets lost.
    let taken = 300.0 / 36.0 * (0.6_f64.exp() - 1.6);
    let lost = lost_in_a_loop(creeps, 2.0);
    assert!(
        lost > 0.05 * taken && lost < 0.3 * taken,
        "{lost} J of {taken} J"
    );
    // Very slowly, or so quickly that it has no time to creep, it comes back.
    assert!(lost_in_a_loop(creeps, 200.0) < 0.1 * lost);
    assert!(lost_in_a_loop(creeps, 0.005) < 0.1 * lost);
}

#[test]
fn it_creeps_like_the_standard_linear_solid() {
    // With hardly any rotor, and so little torque that the curve is straight.
    let cuff = Cuff {
        slack: 0.0,
        damping: 0.1,
        rotor: 1e-5,
        drag: 0.0,
        ..Cuff::default()
    };
    let (motor, share) = (0.1, cuff.creep / (1.0 + cuff.creep));
    let mut worn = Worn::new(cuff, 0.0);
    for i in 1..=1500 {
        worn.step(motor, 0.0, 0.0, STEP);
        let time = STEP * f64::from(i);
        let law =
            motor / 300.0 * (1.0 - share * (-time / (cuff.relaxation * (1.0 + cuff.creep))).exp());
        if i > 10 {
            assert_near(worn.squeeze() / law, 1.0, 2e-3);
        }
    }
}

#[test]
fn a_dent_comes_back_slowly_and_holds_nothing() {
    let mut worn = Worn::new(held(Cuff::default()), 0.0);
    for _ in 0..1000 {
        worn.step(0.0, 0.1, 0.0, STEP);
    }
    // Out of the way within 10 ms.
    for i in 0..5 {
        worn.step(0.0, 0.1 - 0.02 * f64::from(i), -10.0, STEP);
    }
    let mut dent = worn.squeeze();
    assert!(dent > 0.0);
    for _ in 0..3000 {
        assert_near(worn.step(0.0, 0.0, 0.0, STEP), 0.0, 0.0);
        assert!(worn.squeeze() <= dent);
        dent = worn.squeeze();
    }
    assert!(dent < 1e-4, "{dent}");
    assert_near(worn.stored(), 0.0, 1e-4);
}

#[test]
fn the_rotor_swings_on_the_spring_as_fast_as_it_should() {
    let cuff = Cuff {
        slack: 0.0,
        ..spring()
    };
    let mut worn = Worn::new(cuff, 0.0);
    let mut turns = Vec::new();
    // A sudden torque of 1 N·m swings between 0 and twice the squeeze it needs.
    let (mut least, mut most) = (0.0_f64, 0.0_f64);
    let mut before = 0.0;
    for i in 0..50_000 {
        worn.step(1.0, 0.0, 0.0, 1e-4);
        let around = -worn.angle() - 1.0 / 300.0;
        if before < 0.0 && around >= 0.0 {
            turns.push(f64::from(i) * 1e-4 - 1e-4 * around / (around - before));
        }
        before = around;
        least = least.min(-worn.angle());
        most = most.max(-worn.angle());
    }
    let period = (turns.last().unwrap() - turns[0]) / (turns.len() - 1) as f64;
    assert_near(2.0 * PI / period / (300.0 / cuff.rotor).sqrt(), 1.0, 1e-3);
    assert_near(least, 0.0, 1e-6);
    assert_near(most, 2.0 / 300.0, 1e-5);
}

/// Half a second of a smooth push while the ankle moves. Gives what the encoder reads at some moments.
fn pushed(cuff: Cuff, step: f64) -> Vec<f64> {
    let mut worn = Worn::new(cuff, 0.0);
    let ankle = |time: f64| 0.15 * (1.0 - (2.0 * PI * 2.0 * time).cos()) / 2.0;
    let steps = (0.5 / step).round() as usize;
    (0..steps)
        .map(|i| {
            let time = i as f64 * step;
            let rate = (ankle(time + step) - ankle(time)) / step;
            // What the motor does in the middle of the step.
            let motor = 25.0 * (PI * 2.0 * (time + step / 2.0)).sin();
            worn.step(motor, ankle(time), rate, step);
            worn.angle()
        })
        .skip(steps / 50 - 1)
        .step_by(steps / 50)
        .collect()
}

/// How far the encoder is off at most, in rad, if the steps have these lengths in s.
fn errors<const N: usize>(cuff: Cuff, steps: [f64; N]) -> [f64; N] {
    let exact = pushed(cuff, 2e-6);
    steps.map(|step| {
        let far = pushed(cuff, step);
        assert_eq!(far.len(), exact.len());
        far.iter()
            .zip(&exact)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max)
    })
}

#[test]
fn smaller_steps_come_closer() {
    // A step has small ones inside, whose number changes. So look where there is only one, and at the usual step.
    let [usual, large, half] = errors(
        Cuff {
            slack: 0.0,
            drag: 0.0,
            ..Cuff::default()
        },
        [STEP, 2.5e-4, 1.25e-4],
    );
    assert!(usual < 1e-5, "{usual}");
    // Half the step, a quarter of the error. (Second order)
    assert!(half < 0.3 * large, "{half} after {large}");
    // The moment when the rotor hits the flesh is only known to a small step. (First order)
    let [usual, large, small] = errors(Cuff::default(), [STEP, 2.5e-4, 2.5e-5]);
    assert!(usual < 4e-4, "{usual}");
    assert!(small < 0.3 * large, "{small} after {large}");
}

#[test]
fn with_no_give_at_all_it_is_the_motor_on_the_ankle() {
    let cuff = Cuff {
        slack: 0.0,
        stiffness: 1e8,
        stiffening: 0.0,
        creep: 0.0,
        ..Cuff::default()
    };
    // The toes go down, and later up.
    for (rate, drag) in [(-0.5, 0.75), (0.5, -0.75)] {
        let mut worn = Worn::new(cuff, 0.0);
        for i in 0..500 {
            let time = STEP * f64::from(i);
            let motor = 15.0 + 10.0 * (2.0 * PI * time).sin();
            let torque = worn.step(motor, rate * time, rate, STEP);
            // It starts from standing still.
            if i > 5 {
                assert_near(torque, motor - drag, 0.01);
                assert_near(worn.angle(), rate * (time + STEP), 1e-6);
            }
        }
    }
}

#[test]
fn it_stays_calm_when_stiff_and_shaken() {
    for stiffness in [300.0, 3000.0, 1e5, 1e9] {
        for damping in [0.0, 3.0, 300.0] {
            let cuff = Cuff {
                stiffness,
                damping,
                stiffening: 20.0,
                drag: 0.0,
                ..Cuff::default()
            };
            let mut random = noise();
            let mut worn = Worn::new(cuff, 0.0);
            // Shaken for a second, and then left alone with a steady push.
            let mut last = 0.0;
            for i in 0..4000 {
                let (motor, rate) = if i < 500 {
                    (25.0 * random(), random())
                } else {
                    (25.0, 0.0)
                };
                last = worn.step(motor, 0.0, rate, STEP);
                assert!(last.is_finite() && worn.angle().abs() < 1.0);
            }
            if damping > 0.0 {
                assert_near(last, 25.0, 0.1);
            }
        }
    }
}

#[test]
fn a_foot_at_the_other_end_does_not_shake_either() {
    for (stiffness, damping) in [(300.0, 3.0), (3000.0, 3.0), (2000.0, 0.0)] {
        let mut worn = Worn::new(
            Cuff {
                stiffness,
                damping,
                ..Cuff::default()
            },
            0.0,
        );
        // The foot turns as MuJoCo would do it: first the speed, then the place. The calf holds against it, like a spring.
        let (mut ankle, mut rate) = (0.0, 0.0);
        for _ in 0..4000 {
            let torque = worn.step(25.0, ankle, rate, STEP) + 200.0 * ankle;
            rate -= torque / 0.015 * STEP;
            ankle += rate * STEP;
        }
        // The drag holds the last bit, one way or the other.
        assert_near(ankle, -25.0 / 200.0, 0.75 / 200.0 + 1e-6);
        assert_near(rate, 0.0, 1e-3);
    }
}

#[test]
fn it_never_pulls() {
    let mut random = noise();
    for slack in [0.0, 0.026] {
        let mut worn = Worn::new(
            Cuff {
                slack,
                ..Cuff::default()
            },
            0.0,
        );
        let (mut ankle, mut rate, mut free) = (0.0, 0.0, 0);
        for i in 0..50_000 {
            if i % 10 == 0 {
                rate = 8.0 * random() - 10.0 * ankle;
            }
            let before = ankle - worn.angle();
            let torque = worn.step(10.0 * random(), ankle, rate, STEP);
            ankle += rate * STEP;
            let after = ankle - worn.angle();
            // The rotor may touch in the middle of a step, but not if both ends are far from it.
            if before.abs().max(after.abs()) < slack - 0.02 {
                assert_near(torque, 0.0, 0.0);
                free += 1;
            }
            if before.min(after) > 0.02 {
                assert!(torque >= 0.0, "{torque}");
            }
            if before.max(after) < -0.02 {
                assert!(torque <= 0.0, "{torque}");
            }
        }
        assert!(slack < 0.02 || free > 100, "{free}");
    }
}

#[test]
fn what_is_not_a_number_changes_nothing() {
    let mut worn = Worn::new(Cuff::default(), 0.0);
    for _ in 0..100 {
        worn.step(20.0, 0.0, 0.1, STEP);
    }
    let before = format!("{worn:?}");
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_near(worn.step(bad, 0.0, 0.0, STEP), 0.0, 0.0);
        assert_near(worn.step(0.0, bad, 0.0, STEP), 0.0, 0.0);
        assert_near(worn.step(0.0, 0.0, bad, STEP), 0.0, 0.0);
        assert_near(worn.step(0.0, 0.0, 0.0, bad), 0.0, 0.0);
    }
    assert_near(worn.step(0.0, 0.0, 0.0, 0.0), 0.0, 0.0);
    assert_near(worn.step(0.0, 0.0, 0.0, -1.0), 0.0, 0.0);
    assert_near(worn.step(0.0, 1e300, 0.0, STEP), 0.0, 0.0);
    assert_near(worn.step(1e300, 0.0, 1e300, STEP), 0.0, 0.0);
    assert_eq!(format!("{worn:?}"), before);

    // It takes the first good angle.
    let mut worn = Worn::new(Cuff::default(), f64::NAN);
    assert_near(worn.angle(), 0.0, 0.0);
    assert_near(worn.step(0.0, 0.3, 0.0, STEP), 0.0, 0.0);
    assert_near(worn.angle(), 0.3, 0.0);

    // A cuff that cannot be.
    for cuff in [
        Cuff {
            rotor: 0.0,
            ..Cuff::default()
        },
        Cuff {
            slack: -0.1,
            ..Cuff::default()
        },
        Cuff::on_flesh(f64::NAN, 3000.0),
    ] {
        let mut worn = Worn::new(cuff, 0.0);
        assert_near(worn.step(20.0, 0.3, 0.0, STEP), 0.0, 0.0);
        assert_near(worn.angle(), 0.0, 0.0);
    }
}

/// The equations of `python/course/walk.py` in tiny steps. Gives the torque of the cuff and the encoder every `STEP`.
fn course(motor: impl Fn(f64) -> f64, ankle: impl Fn(f64) -> f64, seconds: f64) -> Vec<(f64, f64)> {
    let (slack, stiffness, damping, drag) = (1.5_f64.to_radians(), 300.0, 3.0, 0.75);
    // 1232.6 g·cm² behind gears of 8:1.
    let rotor = 1232.6e-7 * 64.0;
    let (tiny, each) = (1e-6, 2000);
    // Of the frame against the foot, so the other way round than the encoder.
    let (mut angle, mut rate) = (-ankle(0.0), 0.0_f64);
    let mut out = Vec::new();
    let mut sum = 0.0;
    for i in 0..(seconds / tiny).round() as usize {
        let time = i as f64 * tiny;
        let over = ankle(time) + angle;
        let over_rate = (ankle(time + tiny) - ankle(time)) / tiny + rate;
        let beyond = over.signum() * (over.abs() - slack).max(0.0);
        let cuff = if beyond == 0.0 {
            0.0
        } else {
            stiffness * beyond + damping * over_rate
        };
        let pushed = rate + (motor(time) - cuff) / rotor * tiny;
        // The drag brings it to a stop, but does not turn it around.
        rate = pushed.signum() * (pushed.abs() - drag / rotor * tiny).max(0.0);
        angle += rate * tiny;
        sum += cuff;
        if (i + 1) % each == 0 {
            out.push((sum / each as f64, -angle));
            sum = 0.0;
        }
    }
    out
}

#[test]
fn without_stiffening_and_creep_it_is_the_cuff_of_the_course() {
    // Averages over a step, because the course's motor changes only between steps.
    let motor = |time: f64| {
        25.0 * (PI * (time / STEP + 1e-6).floor() * STEP / 0.3)
            .sin()
            .max(0.0)
    };
    let ankle = |time: f64| 0.1 * (2.0 * PI * time).sin();
    let cuff = Cuff {
        stiffening: 0.0,
        creep: 0.0,
        ..Cuff::default()
    };
    let reference = course(motor, ankle, 0.25);
    // With so many steps for each of the course's, it may be off by so much, in N·m and rad.
    for (parts, torque_off, angle_off) in [(1, 1.0, 1e-3), (100, 0.03, 3e-5)] {
        let mut worn = Worn::new(cuff, 0.0);
        let step = STEP / f64::from(parts);
        let mut worst = (0.0_f64, 0.0_f64);
        for (i, (torque, angle)) in reference.iter().enumerate() {
            let begin = i as f64 * STEP;
            let mut sum = 0.0;
            for part in 0..parts {
                let time = begin + step * f64::from(part);
                let rate = (ankle(time + step) - ankle(time)) / step;
                sum += worn.step(motor(begin), ankle(time), rate, step);
            }
            worst.0 = worst.0.max((sum / f64::from(parts) - torque).abs());
            worst.1 = worst.1.max((worn.angle() - angle).abs());
        }
        println!("{parts}: {worst:?}");
        assert!(worst.0 < torque_off && worst.1 < angle_off, "{worst:?}");
    }
}

#[test]
fn the_check_of_the_fit_finds_what_is_there() {
    let sweep = Sweep {
        strongest: 6.0,
        seconds: 8.0,
    };
    let cuff = Cuff {
        stiffening: 0.0,
        creep: 0.0,
        ..Cuff::default()
    };
    let find = |cuff: Cuff| {
        let (mut worn, mut check) = (Worn::new(cuff, 0.0), FitCheck::new(sweep));
        for i in 0..8000 {
            let motor = sweep.torque(i as f32 * STEP as f32);
            worn.step(f64::from(motor), 0.0, 0.0, STEP);
            check.add(motor, worn.angle() as f32, 0.0);
        }
        check.fit().unwrap()
    };
    let fit = find(cuff);
    assert_near(
        f64::from(fit.slack),
        2.0 * cuff.slack,
        0.05 * 2.0 * cuff.slack,
    );
    assert_near(f64::from(fit.stiffness), 300.0, 15.0);
    assert_near(f64::from(fit.friction), 0.75, 0.08);
    // The default cuff looks a bit stiffer, because the flesh does not stay as soft as at the first touch.
    let fit = find(Cuff::default());
    println!("{fit:?}");
    assert!(fit.stiffness > 300.0 && fit.stiffness < 400.0, "{fit:?}");
}

/// What became of a push.
#[derive(Debug)]
struct Arrival {
    /// When the first bit of it reaches the ankle, in s.
    first: f64,
    /// The largest torque in the 5 ms after that, in N·m. The rotor hits the flesh at speed.
    jolt: f64,
    /// The largest torque at the ankle, in N·m.
    peak: f64,
    /// How much later than the motor the ankle gets to 18 N·m, and back down to 12.5 N·m, in s.
    late: (f64, f64),
    /// How far the encoder is off, in rad, at most.
    off: f64,
}

/// A half wave of 25 N·m that lasts 0.3 s, while the ankle turns.
fn bump(cuff: Cuff, ankle: impl Fn(f64) -> f64) -> Arrival {
    let step = 0.0005;
    let mut worn = Worn::new(cuff, ankle(0.0));
    let (mut motors, mut torques, mut off) = (Vec::new(), Vec::new(), 0.0_f64);
    for i in 0..1000 {
        let time = step * f64::from(i);
        let motor = if time < 0.3 {
            25.0 * (PI * time / 0.3).sin()
        } else {
            0.0
        };
        let rate = (ankle(time + step) - ankle(time)) / step;
        motors.push(motor);
        torques.push(worn.step(motor, ankle(time), rate, step));
        off = off.max((ankle(time + step) - worn.angle()).abs());
    }
    let most = |values: &[f64]| values.iter().copied().fold(0.0, f64::max);
    let up = |values: &[f64]| step * values.iter().position(|value| *value >= 18.0).unwrap() as f64;
    let down =
        |values: &[f64]| step * values.iter().rposition(|value| *value >= 12.5).unwrap() as f64;
    let first = torques.iter().position(|torque| *torque > 0.0).unwrap();
    Arrival {
        first: step * first as f64,
        jolt: most(&torques[first..first + 10]),
        peak: most(&torques),
        late: (up(&torques) - up(&motors), down(&torques) - down(&motors)),
        off,
    }
}

/// `cargo test --test cuff bump -- --nocapture` prints the numbers.
#[test]
fn a_bump_arrives_later_and_smaller() {
    // The toes go down by 25° in the same time, slowly at first and at last, as at the end of a step.
    let push_off =
        |time: f64| -25_f64.to_radians() * (1.0 - (PI * (time / 0.3).min(1.0)).cos()) / 2.0;
    let still = bump(Cuff::default(), |_| 0.0);
    let moving = bump(Cuff::default(), push_off);
    let touching = bump(
        Cuff {
            slack: 0.0,
            ..Cuff::default()
        },
        |_| 0.0,
    );
    let direct = bump(
        Cuff {
            slack: 0.0,
            stiffness: 1e8,
            damping: 0.0,
            ..Cuff::default()
        },
        |_| 0.0,
    );
    println!(
        "ankle still: {still:?}\npush-off: {moving:?}\nno slack: {touching:?}\nno give: {direct:?}"
    );
    for arrival in [&still, &moving] {
        // At the top only the drag is missing, because there the frame hardly moves.
        assert_near(arrival.peak, 24.25, 0.1);
        assert!(arrival.first > 0.01 && arrival.first < 0.03);
        // From then on, it follows the motor.
        assert!(arrival.late.0 > 0.0 && arrival.late.0 < 0.006 && arrival.late.1.abs() < 0.006);
        assert!(arrival.off > 0.05 && arrival.off < 0.12);
    }
    // Without slack, the rotor cannot get fast before it touches.
    assert!(touching.jolt < still.jolt / 3.0);
    assert!(direct.off < 1e-6);
    // At first the drag holds, until the motor makes 0.75 N·m.
    assert_near(direct.first, 0.3 / PI * (0.75_f64 / 25.0).asin(), 0.001);
}
