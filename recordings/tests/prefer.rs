//! Tuning while somebody walks: a made-up cost with a best value that is known, and a made-up swing.

use outrigger::prefer::{Meter, Phase, Prefer, Price, Range, Reading, Stride};
use recordings::made_up::Dice;
use trimline::{nalgebra::Vector3, skeg::Elapsed};

const RANGE: Range = Range {
    from: 0.12,
    to: 0.20,
    start: 0.15,
    toes: 0.01,
    trust: 0.5,
};
/// Only the slap costs something, so that the test can set the cost.
const PRICE: Price = Price {
    slap: 1.0,
    warmth: 0.0,
    close: 0.0,
    clear: 0.0,
};
const FINE: Stride = Stride {
    toes: 0.05,
    slap: 1.0,
    warmth: 0.0,
    trust: 1.0,
};

/// Walks until it is done, with this cost for each value and step number, and so much luck in it. Gives the device and the number of steps.
fn walk(range: Range, cost: impl Fn(f32, u32) -> f32, noise: f32, seed: u64) -> (Prefer, u32) {
    let (mut prefer, mut dice) = (Prefer::new(range, PRICE), Dice(seed));
    let mut last = prefer.value();
    for step in 0..1000 {
        let done = matches!(prefer.phase(), Phase::Keeps | Phase::Leaves);
        if done && (last - prefer.value()).abs() < 1e-6 {
            return (prefer, step);
        }
        let slap = cost(prefer.value(), step) + noise * dice.noise() as f32;
        let value = prefer.step(&Stride { slap, ..FINE });
        assert!((range.from..=range.to).contains(&value));
        // It never jumps, but for going back.
        assert!((value - last).abs() <= 0.0201 || (value - range.start).abs() < 1e-6);
        last = value;
    }
    panic!("it never ends");
}

#[test]
fn finds_the_cheapest_value_and_keeps_it() {
    for best in [0.13_f32, 0.18] {
        let cost = |value: f32, _| 1.0 + ((value - best) / 0.02).powi(2) * 0.3;
        let (mut kept, mut off) = (0, 0.0);
        for seed in 1..=40 {
            let (prefer, steps) = walk(RANGE, cost, 0.15, seed);
            assert!(steps < 330, "{steps}");
            if prefer.phase() == Phase::Keeps {
                kept += 1;
                off += (prefer.value() - best).abs() / 40.0;
                let (gain, times) = prefer.sure().unwrap();
                let truth = cost(0.15, 0) - cost(prefer.value(), 0);
                assert!(
                    (gain - truth).abs() < 0.2 && times > 3.0,
                    "{gain} for {truth}"
                );
            }
        }
        assert!(kept >= 30, "{kept} of 40 for {best}");
        assert!(off < 0.012, "{off} for {best}");
    }
}

#[test]
fn changes_nothing_if_nothing_is_better() {
    // Every value costs the same, or the first one is the best.
    let costs: [fn(f32, u32) -> f32; 2] = [
        |_, _| 1.0,
        |value, _| 1.0 + ((value - 0.15) / 0.02).powi(2) * 0.3,
    ];
    for cost in costs {
        let kept = (1..=400)
            .filter(|seed| walk(RANGE, cost, 0.2, *seed).0.phase() == Phase::Keeps)
            .count();
        // Luck alone fools it in 1 of 40 cases.
        assert!(kept <= 20, "{kept} of 400");
    }
}

#[test]
fn does_not_take_a_change_of_the_ground_for_its_own_work() {
    // Everything becomes cheaper from step to step, whatever the value is.
    let kept = (1..=200)
        .filter(|seed| {
            let (prefer, _) = walk(RANGE, |_, step| 3.0 - 0.01 * step as f32, 0.1, *seed);
            prefer.phase() == Phase::Keeps
        })
        .count();
    assert!(kept <= 12, "{kept} of 200");
}

#[test]
fn leaves_a_bad_value_at_once_and_never_goes_there_again() {
    // Beyond 0.175, the toes touch the floor, or the foot slaps.
    let bad: [fn(&mut Stride); 2] = [|stride| stride.toes = 0.002, |stride| stride.slap = 5.0];
    for bad in bad {
        for seed in 1..=20 {
            // Softer looks better and better, so it wants to go there.
            let (mut prefer, mut dice, mut there) = (Prefer::new(RANGE, PRICE), Dice(seed), 0);
            for _ in 0..300 {
                let value = prefer.value();
                let mut stride = Stride {
                    slap: 2.0 - 5.0 * value + 0.02 * dice.noise() as f32,
                    ..FINE
                };
                if value > 0.175 {
                    bad(&mut stride);
                }
                let next = prefer.step(&stride);
                if value > 0.175 {
                    there += 1;
                    assert_eq!(next, RANGE.start);
                }
            }
            assert!((1..=3).contains(&there), "{there} times");
            assert!(prefer.value() < 0.175);
        }
    }
}

#[test]
fn a_bad_step_with_the_old_value_is_not_the_fault_of_the_value() {
    let mut prefer = Prefer::new(RANGE, PRICE);
    for _ in 0..100 {
        assert_eq!(prefer.step(&Stride { toes: 0.0, ..FINE }), RANGE.start);
    }
    assert_eq!(prefer.phase(), Phase::Tries);
}

#[test]
fn nonsense_changes_nothing() {
    for range in [
        Range {
            from: f32::NAN,
            ..RANGE
        },
        Range { to: 0.1, ..RANGE },
        Range {
            start: 0.3,
            ..RANGE
        },
    ] {
        assert_eq!(Prefer::new(range, PRICE).phase(), Phase::Leaves);
    }
    let mut prefer = Prefer::new(RANGE, PRICE);
    let before = prefer;
    assert_eq!(
        prefer.step(&Stride {
            slap: f32::NAN,
            ..FINE
        }),
        RANGE.start
    );
    assert_eq!(format!("{prefer:?}"), format!("{before:?}"));
}

#[test]
fn a_price_adds_up() {
    let price = Price {
        slap: 2.0,
        warmth: 0.1,
        close: 100.0,
        clear: 0.03,
    };
    let stride = Stride {
        toes: 0.02,
        slap: 0.5,
        warmth: 4.0,
        trust: 1.0,
    };
    assert!((stride.cost(&price) - (1.0 + 0.4 + 1.0)).abs() < 1e-5);
    // Toes that are far enough away cost nothing.
    assert!(
        (Stride {
            toes: 0.2,
            ..stride
        }
        .cost(&price)
            - 1.4)
            .abs()
            < 1e-5
    );
}

/// A foot that stands for 0.6 s and swings for 0.4 s. In the middle, the ball is `toes` above the floor, and it lands with the toes coming down
/// with `rate`, in rad/s. The motor lifts with 3 N·m in the air, and pushes with 9 N·m on the floor.
fn reading(time: f64, toes: f32, rate: f32) -> Reading {
    let (phase, floor) = ((time % 1.0) as f32, 0.05);
    let air = phase > 0.6;
    let through = (phase - 0.6) / 0.4;
    // Lowest in the middle, and higher before and after it.
    let gap = if air {
        toes + 0.4 * (through - 0.5).powi(2)
    } else {
        0.0
    };
    Reading {
        // The heel lands 0.1 s earlier, harder and with a faster turn. Once the ball has landed, the foot does not turn, but it takes the
        // distance sensor 10 ms to notice.
        gyro: Vector3::new(
            0.3,
            match phase {
                p if (0.88..0.90).contains(&p) => -2.0 * rate,
                p if (0.92..0.95).contains(&p) => -1.5 * rate,
                p if (0.95..0.99).contains(&p) => -rate,
                p if p >= 0.99 => 0.0,
                _ => 1.0,
            },
            -0.2,
        ),
        accel: Vector3::z()
            * match phase {
                p if (0.888..0.892).contains(&p) => 150.0,
                p if (0.988..0.992).contains(&p) => 100.0,
                _ => 9.81,
            },
        // One reading for every 5 of the others, and some are missing.
        distance: (!((time * 100.0) as u32).is_multiple_of(7)).then_some(floor + gap),
        hold: Some(if air { 0.0 } else { 1.0 }),
        trust: 1.0,
        torque: if air { -3.0 } else { 9.0 },
    }
}

fn measure(change: impl Fn(&mut Reading, f64)) -> Vec<Stride> {
    let mut meter = Meter::new(Vector3::y(), 0.2);
    (0..2500)
        .filter_map(|i| {
            let time = f64::from(i) * 0.002;
            let mut reading = reading(time, 0.03, 4.0);
            change(&mut reading, time);
            meter.step(&reading, Elapsed::seconds(0.002))
        })
        .collect()
}

#[test]
fn measures_a_step_right() {
    let strides = measure(|_, _| {});
    // Of 5 landings, one is needed to know where a step begins.
    assert_eq!(strides.len(), 3);
    for stride in strides {
        assert!((stride.toes - 0.03).abs() < 0.002, "{stride:?}");
        assert!((stride.slap - 0.8).abs() < 0.01, "{stride:?}");
        // 3 N·m for 0.4 s.
        assert!((stride.warmth - 3.6).abs() < 0.1, "{stride:?}");
        assert!(stride.trust > 0.99);
    }
}

#[test]
fn leaves_out_steps_that_it_has_not_seen() {
    let count = |change: fn(&mut Reading, f64)| measure(change).len();
    let whole = count(|_, _| {});
    // Without good readings for a moment.
    assert_eq!(
        count(|r, t| if (2.1..2.11).contains(&t) {
            r.hold = None;
        }),
        whole - 1
    );
    assert_eq!(
        count(|r, t| if (2.1..2.11).contains(&t) {
            r.gyro.y = f32::NAN;
        }),
        whole - 1
    );
    // A foot that hangs in the air for 1.4 s, as somebody who waits. That joins two swings.
    assert_eq!(
        count(|r, t| if (2.0..2.7).contains(&t) {
            r.hold = Some(0.0);
        }),
        whole - 2
    );
    // A distance sensor that sees nothing in the middle of all swings.
    assert_eq!(
        count(|r, _| if r.hold == Some(0.0) {
            r.distance = None;
        }),
        0
    );
    // Less trust for a moment is not left out, but it shows.
    let doubts = measure(|r, t| {
        if (2.8..2.81).contains(&t) {
            r.trust = 0.3;
        }
    });
    assert_eq!(
        doubts.iter().filter(|stride| stride.trust < 0.31).count(),
        1
    );
}

#[test]
fn waits_with_the_old_value_while_the_sensors_do_not_agree() {
    let (mut prefer, mut dice) = (Prefer::new(RANGE, PRICE), Dice(3));
    let mut needed = 0;
    for step in 0..2000 {
        let doubts = step % 40 > 30;
        // Softer is better, and doubt says nothing about that.
        let slap = 2.0 - 5.0 * prefer.value() + 0.02 * dice.noise() as f32;
        let going = prefer.phase() != Phase::Keeps;
        let value = prefer.step(&Stride {
            slap: if doubts { 9.0 } else { slap },
            trust: if doubts { 0.2 } else { 1.0 },
            ..FINE
        });
        if doubts {
            assert_eq!(value, RANGE.start);
        }
        needed += u32::from(going);
    }
    assert_eq!(prefer.phase(), Phase::Keeps);
    assert!(needed < 500, "{needed}");
    let value = (0..5).map(|_| prefer.step(&FINE)).last().unwrap();
    assert!(value > 0.175);
}

#[test]
fn finds_the_slap_even_if_the_foot_counts_as_landed_before_it_hits() {
    let strides = measure(|r, t| {
        if t % 1.0 > 0.98 {
            r.hold = Some(1.0);
        }
    });
    assert_eq!(strides.len(), 3);
    assert!(
        strides
            .iter()
            .all(|stride| (stride.slap - 0.8).abs() < 0.01)
    );
}

#[test]
fn follows_a_distance_sensor_that_has_moved() {
    let strides = measure(|r, t| {
        if t > 1.3 {
            r.distance = r.distance.map(|distance| distance + 0.01);
        }
    });
    assert!((strides[2].toes - 0.03).abs() < 0.002, "{strides:?}");
}

#[test]
fn does_not_mix_up_two_swings() {
    // The toes nearly touch at first, and later not any more. Then the sensor misses just the moment when they are closest.
    let strides = measure(|r, t| {
        let through = (t % 1.0 - 0.6) / 0.4;
        if (0.4..0.6).contains(&through) {
            r.distance = (t < 3.0).then_some(0.051);
        }
    });
    assert!(
        strides[0].toes < 0.002 && strides[2].toes > 0.03,
        "{strides:?}"
    );
}

#[test]
fn finds_the_best_value_while_the_ground_changes() {
    // Everything gets dearer all the time. That must not make the first values look better than the later ones.
    let cost = |value: f32, step: u32| {
        1.0 + ((value - 0.18) / 0.02).powi(2) * 0.2 + 0.03 * step.min(60) as f32
    };
    let good = (1..=200)
        .filter(|seed| (walk(RANGE, cost, 0.1, *seed).0.value() - 0.18).abs() < 0.0101)
        .count();
    assert!(good >= 180, "{good} of 200");
}

#[test]
fn toes_that_come_close_with_the_old_value_do_not_end_the_proof() {
    let (mut prefer, mut dice, mut hits) = (Prefer::new(RANGE, PRICE), Dice(5), 0);
    for _ in 0..600 {
        let old = (prefer.value() - RANGE.start).abs() < 1e-6;
        let slap = 2.0 - 5.0 * prefer.value() + 0.02 * dice.noise() as f32;
        // Every second step with the old value.
        let close = old && prefer.phase() == Phase::Proves && dice.noise() > 0.0;
        hits += u32::from(close);
        let toes = if close { 0.0 } else { FINE.toes };
        let _ = prefer.step(&Stride { slap, toes, ..FINE });
    }
    assert!(hits > 5);
    assert_eq!(prefer.phase(), Phase::Keeps);
}
