//! Somebody who adapts, on a leg that is simple enough to know what has to come out.

use outrigger_sim::{
    PerSide, Side,
    adapt::{Adapting, Factors, Moments, Rates, Stride},
};

/// What the calf does at first, in N·m.
const CALF: f64 = 120.0;

/// Learns from errors, and does nothing else. Then the numbers can be worked out on paper.
const PLAIN: Rates = Rates {
    strides: 15.0,
    about_right: 0.0,
    slack: 0.0,
    least: 0.4,
    most: 1.3,
    change: 1.0,
    irregular: 0.15,
    answers: 1.0,
    together: false,
    to_learn: 10,
};

fn ankle(own: f64, helped: f64) -> Stride {
    Stride {
        own: Moments::at_ankle(own),
        helped: Moments::at_ankle(helped),
        load: 1.1,
        seconds: 1.1,
        effort: 0.0,
    }
}

/// Walks with the right leg. `help` gets the torque of the calf and gives that of the motor. Gives the total torque of each stride.
fn walk(person: &mut Adapting, strides: usize, help: impl Fn(f64) -> f64) -> Vec<f64> {
    (0..strides)
        .map(|_| {
            let own = CALF * person.factors(Side::Right).calf;
            person.stride(Side::Right, &ankle(own, help(own)));
            own + help(own)
        })
        .collect()
}

/// Somebody who has learned what is usual without help.
fn ready(rates: Rates) -> Adapting {
    let mut person = Adapting::new(rates);
    walk(&mut person, 13, |_| 0.0);
    assert!((person.usual(Side::Right).unwrap().ankle - CALF).abs() < 1e-9);
    person
}

/// Evenly spread from -1 to 1, and always the same.
fn noise(state: &mut u32) -> f64 {
    *state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
    f64::from(*state) / f64::from(u32::MAX) * 2.0 - 1.0
}

#[test]
fn the_total_comes_back_as_fast_as_it_should() {
    // The motor always pushes with 24 N·m, which is 20 % too much at first.
    let mut person = ready(PLAIN);
    for (stride, total) in walk(&mut person, 100, |_| 24.0).iter().enumerate() {
        let left = 0.2 * (-(stride as f64) / 15.0).exp();
        assert!(
            (total / CALF - 1.0 - left).abs() < 1e-9,
            "{stride}: {total}"
        );
    }
    assert!((person.factors(Side::Right).calf - 0.8).abs() < 1e-3);
}

#[test]
fn it_also_comes_back_if_the_motor_does_a_share() {
    // The motor adds a quarter of what the calf does. So the total changes 1.25 times as fast, and the calf ends at 1 / 1.25.
    let mut person = ready(PLAIN);
    let kept = 1.0 - 1.25 * (1.0 - (-1.0_f64 / 15.0).exp());
    for (stride, total) in walk(&mut person, 100, |own| own / 4.0).iter().enumerate() {
        let left = 0.25 * kept.powf(stride as f64);
        assert!(
            (total / CALF - 1.0 - left).abs() < 1e-9,
            "{stride}: {total}"
        );
    }
    assert!((person.factors(Side::Right).calf - 0.8).abs() < 1e-3);
}

#[test]
fn a_calf_that_cannot_do_more_is_no_problem() {
    // It gets weaker less than the factor says, as a muscle does that is nearly at its limit.
    let calf = |factor: f64| CALF * (2.0 * factor).tanh() / 2.0_f64.tanh();
    let mut person = Adapting::new(PLAIN);
    let mut total = 0.0;
    for stride in 0..400 {
        let own = calf(person.factors(Side::Right).calf);
        let motor = if stride < 20 { 0.0 } else { 24.0 };
        total = own + motor;
        person.stride(Side::Right, &ankle(own, motor));
    }
    assert!((total / CALF - 1.0).abs() < 1e-6, "{total}");
}

#[test]
fn with_the_defaults_it_ends_a_little_below_because_that_saves_effort() {
    let mut person = ready(Rates::default());
    let totals = walk(&mut person, 400, |_| 24.0);
    // Within 3 time constants, it is about right. It never goes much below that.
    assert!(totals[60] / CALF < 1.04, "{}", totals[60]);
    assert!(totals.iter().all(|total| total / CALF > 0.96));
    let last = totals[399] / CALF;
    assert!((0.96..0.975).contains(&last), "{last}");
}

#[test]
fn it_stops_saving_if_the_other_muscles_work_harder() {
    let run = |effort: f64| {
        let mut person = Adapting::new(Rates::default());
        for stride in 0..400 {
            let own = CALF * person.factors(Side::Right).calf;
            let motor = if stride < 20 { 0.0 } else { 24.0 };
            let effort = if stride < 20 { 10.0 } else { effort };
            let stride = Stride {
                effort,
                ..ankle(own, motor)
            };
            person.stride(Side::Right, &stride);
        }
        person.factors(Side::Right).calf + 0.2
    };
    assert!(run(9.0) < 0.975);
    assert!(run(11.0) > 1.02);
}

#[test]
fn without_help_nothing_drifts() {
    let mut person = ready(Rates::default());
    walk(&mut person, 1000, |_| 0.0);
    assert_eq!(person.factors(Side::Right), Factors::default());

    // Real strides differ, here by up to 10 % in torque and 5 % in time and load.
    let mut state = 1;
    let mut person = Adapting::new(Rates::default());
    let mut sum = 0.0;
    for _ in 0..5000 {
        let factor = person.factors(Side::Right).calf;
        assert!((factor - 1.0).abs() < 0.08, "{factor}");
        sum += factor;
        let own = CALF * factor * (1.0 + 0.1 * noise(&mut state));
        let stride = Stride {
            load: 1.1 * (1.0 + 0.05 * noise(&mut state)),
            seconds: 1.1 * (1.0 + 0.05 * noise(&mut state)),
            ..ankle(own, 0.0)
        };
        person.stride(Side::Right, &stride);
    }
    // What it is used to is the average of ten noisy strides, and off by 1.8 % typically.
    assert!((sum / 5000.0 - 1.0).abs() < 0.04, "{}", sum / 5000.0);
}

#[test]
fn when_the_help_stops_the_push_is_too_weak_at_first() {
    let mut person = ready(Rates::default());
    walk(&mut person, 200, |_| 24.0);
    let after = walk(&mut person, 600, |_| 0.0);
    assert!(after[0] / CALF < 0.8, "{}", after[0]);
    assert!(after.windows(2).all(|two| two[1] >= two[0]));
    assert!(after[60] / CALF > 0.95, "{}", after[60]);
    assert!((after[599] / CALF - 1.0).abs() < 1e-3, "{}", after[599]);
}

#[test]
fn it_stays_within_its_limits() {
    let rates = Rates::default();
    for (help, end) in [(200.0, rates.least), (-100.0, rates.most)] {
        let mut person = ready(rates);
        let mut before = 1.0;
        for _ in 0..300 {
            walk(&mut person, 1, |_| help);
            let factor = person.factors(Side::Right).calf;
            assert!((rates.least..=rates.most).contains(&factor));
            assert!((factor - before).abs() <= rates.change + 1e-12);
            before = factor;
        }
        assert_eq!(before, end);
    }
}

#[test]
fn strides_that_make_no_sense_change_nothing() {
    let mut person = ready(PLAIN);
    walk(&mut person, 5, |_| 24.0);
    let mut other = person.clone();
    let good = ankle(CALF, 24.0);
    for bad in [
        ankle(f64::NAN, 24.0),
        ankle(CALF, f64::NAN),
        ankle(CALF, f64::INFINITY),
        ankle(f64::MAX, f64::MAX),
        Stride {
            load: f64::NAN,
            ..good
        },
        Stride { load: 0.0, ..good },
        Stride {
            seconds: f64::NAN,
            ..good
        },
        Stride {
            seconds: 0.0,
            ..good
        },
        Stride {
            seconds: -1.0,
            ..good
        },
        Stride {
            effort: f64::NAN,
            ..good
        },
        Stride {
            own: Moments {
                hip: f64::NAN,
                ..good.own
            },
            ..good
        },
    ] {
        assert_eq!(person.stride(Side::Right, &bad), other.factors(Side::Right));
    }
    // It goes on as if they had never been there.
    assert_eq!(
        walk(&mut person, 20, |_| 24.0),
        walk(&mut other, 20, |_| 24.0)
    );
}

#[test]
fn huge_torques_do_not_break_it() {
    let mut person = Adapting::new(Rates::default());
    for stride in 0..100 {
        let own = if stride % 2 == 0 { f64::MAX } else { -f64::MAX };
        let stride = Stride {
            effort: own,
            ..ankle(own, 0.0)
        };
        let factors = person.stride(Side::Right, &stride);
        assert!((0.4..=1.3).contains(&factors.calf), "{}", factors.calf);
    }
}

#[test]
fn rates_that_make_no_sense_are_replaced() {
    let nan = f64::NAN;
    let nonsense = Rates {
        strides: nan,
        about_right: nan,
        slack: -1.0,
        least: 2.0,
        most: 0.5,
        change: nan,
        irregular: nan,
        answers: nan,
        together: false,
        to_learn: 10,
    };
    let (mut odd, mut normal) = (Adapting::new(nonsense), Adapting::new(Rates::default()));
    walk(&mut odd, 13, |_| 0.0);
    walk(&mut normal, 13, |_| 0.0);
    assert_eq!(
        walk(&mut odd, 50, |_| 24.0),
        walk(&mut normal, 50, |_| 24.0)
    );
}

#[test]
fn after_an_irregular_stride_it_goes_back() {
    for odd in [
        Stride {
            seconds: 0.8,
            ..ankle(CALF, 24.0)
        },
        Stride {
            load: 1.5,
            ..ankle(CALF, 24.0)
        },
    ] {
        let mut person = ready(Rates::default());
        let mut history = Vec::new();
        for _ in 0..20 {
            history.push(person.factors(Side::Right).calf);
            walk(&mut person, 1, |_| 24.0);
        }
        let before = person.factors(Side::Right).calf;
        // Five strides came after this one, and all were regular.
        let worked = history[14];
        assert!(before < worked);
        for _ in 0..3 {
            person.stride(Side::Right, &odd);
        }
        let factor = person.factors(Side::Right).calf;
        assert!(
            (factor - worked).abs() < 1e-12,
            "{before}, {factor}, {worked}"
        );
        // When the walk is regular again, it goes on learning.
        walk(&mut person, 100, |_| 24.0);
        assert!(person.factors(Side::Right).calf < 0.83);
    }
}

#[test]
fn another_pace_becomes_usual() {
    let mut person = ready(Rates::default());
    let slower = |person: &mut Adapting| {
        let own = CALF * person.factors(Side::Right).calf;
        let stride = Stride {
            seconds: 1.6,
            ..ankle(own, 24.0)
        };
        person.stride(Side::Right, &stride).calf
    };
    // At first, it does not trust it.
    assert_eq!(slower(&mut person), 1.0);
    for _ in 0..100 {
        slower(&mut person);
    }
    assert!(slower(&mut person) < 0.83);
}

#[test]
fn it_only_learns_what_is_usual_without_help() {
    let mut person = Adapting::new(Rates::default());
    walk(&mut person, 50, |_| 24.0);
    assert!(person.usual(Side::Right).is_none());
    assert_eq!(person.factors(Side::Right), Factors::default());
    // The friction of a motor that is off is not help.
    walk(&mut person, 10, |_| -2.0);
    assert!((person.usual(Side::Right).unwrap().ankle - 118.0).abs() < 1e-9);

    let known = PerSide::new(|_| Moments::at_ankle(CALF));
    let mut told = Adapting::new(PLAIN).used_to(known);
    walk(&mut told, 100, |_| 24.0);
    assert!((told.factors(Side::Right).calf - 0.8).abs() < 1e-3);
    let limps = PerSide {
        right: Moments::at_ankle(100.0),
        left: Moments::at_ankle(140.0),
    };
    let told = Adapting::new(PLAIN).used_to(limps);
    assert_eq!(told.usual(Side::Right), Some(limps.right));
    assert_eq!(told.usual(Side::Left), Some(limps.left));
    let nobody_knows = PerSide::new(|_| Moments::at_ankle(f64::NAN));
    assert!(
        Adapting::new(PLAIN)
            .used_to(nobody_knows)
            .usual(Side::Left)
            .is_none()
    );
}

#[test]
fn the_legs_learn_on_their_own() {
    let mut both = ready(PLAIN);
    let mut alone = both.clone();
    for stride in 0..40 {
        let own = CALF * both.factors(Side::Left).calf;
        both.stride(
            Side::Left,
            &ankle(own, if stride < 20 { 0.0 } else { -12.0 }),
        );
        assert_eq!(walk(&mut both, 1, |_| 24.0), walk(&mut alone, 1, |_| 24.0));
    }
    assert!(both.factors(Side::Right).calf < 0.85);
    assert!(both.factors(Side::Left).calf > 1.05);
    assert_eq!(alone.factors(Side::Left), Factors::default());
}

#[test]
fn help_at_the_hip_or_the_knee_changes_the_reflexes_there() {
    let usual = Moments {
        hip: 60.0,
        knee: 50.0,
        ankle: CALF,
    };
    for helped in [
        Moments {
            hip: 12.0,
            ..Moments::default()
        },
        Moments {
            knee: 10.0,
            ..Moments::default()
        },
        Moments::at_ankle(24.0),
    ] {
        let mut person = Adapting::new(PLAIN).used_to(PerSide::new(|_| usual));
        for _ in 0..200 {
            let factors = person.factors(Side::Left);
            let own = Moments {
                hip: usual.hip * factors.glutes,
                knee: usual.knee * factors.vasti,
                ankle: usual.ankle * factors.calf,
            };
            let stride = Stride {
                own,
                helped,
                ..ankle(0.0, 0.0)
            };
            person.stride(Side::Left, &stride);
        }
        let expected = |helped: f64| if helped > 0.0 { 0.8 } else { 1.0 };
        let factors = person.factors(Side::Left);
        assert!((factors.glutes - expected(helped.hip)).abs() < 1e-4);
        assert!((factors.vasti - expected(helped.knee)).abs() < 1e-4);
        assert!((factors.calf - expected(helped.ankle)).abs() < 1e-4);
    }
}

#[test]
fn a_calf_that_answers_five_times_as_much_comes_back_as_fast() {
    // As in the walker: 1 % more of the factor is 5 % more torque.
    let calf = |factor: f64| CALF * (1.0 + 5.0 * (factor - 1.0));
    let mut person = Adapting::new(Rates {
        answers: 5.0,
        ..PLAIN
    });
    for stride in 0..120 {
        let own = calf(person.factors(Side::Right).calf);
        let motor = if stride < 13 { 0.0 } else { 24.0 };
        if stride >= 13 {
            let left = 0.2 * (-f64::from(stride - 13) / 15.0).exp();
            assert!(((own + motor) / CALF - 1.0 - left).abs() < 1e-9, "{stride}");
        }
        person.stride(Side::Right, &ankle(own, motor));
    }
    assert!((person.factors(Side::Right).calf - 0.96).abs() < 1e-3);
}

#[test]
fn legs_that_learn_together_do_not_become_lame() {
    let end = |together: bool| {
        let mut person = Adapting::new(Rates { together, ..PLAIN });
        for stride in 0..200 {
            // The motors do the same, but one leg always seems to push harder than usual, and the other one less.
            for (side, odd) in [(Side::Right, 6.0), (Side::Left, -6.0)] {
                let own = CALF * person.factors(side).calf;
                let (motor, odd) = if stride < 13 { (0.0, 0.0) } else { (24.0, odd) };
                person.stride(side, &ankle(own + odd, motor));
            }
        }
        PerSide::new(|side| person.factors(side).calf)
    };
    let apart = end(false);
    assert!((apart.right - 0.75).abs() < 1e-3 && (apart.left - 0.85).abs() < 1e-3);
    let together = end(true);
    assert_eq!(together.right, together.left);
    // Within the step of a single stride.
    assert!((together.right - 0.8).abs() < 5e-3, "{together:?}");
}

#[test]
fn without_help_it_never_leaves_the_first_reflexes() {
    let mut person = ready(Rates::REFLEXES);
    let mut state = 1;
    for _ in 0..500 {
        let own = CALF * (1.0 + 0.1 * noise(&mut state));
        person.stride(Side::Right, &ankle(own, 0.0));
        assert_eq!(person.factors(Side::Right), Factors::default());
    }
    // And after help, it goes back to them and not beyond, even if the calf is still too weak then.
    walk(&mut person, 100, |_| 24.0);
    assert!(person.factors(Side::Right).calf < 0.95);
    for _ in 0..500 {
        person.stride(Side::Right, &ankle(0.9 * CALF, 0.0));
        assert!(person.factors(Side::Right).calf <= 1.0);
    }
    assert_eq!(person.factors(Side::Right), Factors::default());
}
