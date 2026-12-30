//! Finding out how hard a foot is to turn, on feet where that is known.

use outrigger::feel::{Feel, Found, Reading, Settings};
use recordings::made_up::Dice;
use trimline::skeg::Elapsed;

const DT: f64 = 0.002;
/// Half a second in the air, and half a second on the floor.
const STEP: usize = 500;
const SETTINGS: Settings = Settings {
    size: 2.0,
    table: 0.02,
    least: 0.01,
    most: 0.08,
    seed: 5,
};

/// A foot that a motor and an unknown muscle turn while it is in the air.
#[derive(Clone, Copy)]
struct Foot {
    /// kg·m²
    turns: f64,
    /// How the motor answers to angle and rate, in N·m/rad and N·m·s/rad.
    gains: [f64; 2],
    /// How hard the muscle pushes, in N·m.
    muscle: f64,
}

const FOOT: Foot = Foot {
    turns: 0.03,
    gains: [20.0, 1.3],
    muscle: 1.5,
};

/// What the device did in one moment: the test torque, whether the foot was in the air, and what it had found by then.
type Moment = (f32, bool, Found);

/// Walks so many steps. `foot` may change with the step, and `change` may break a reading.
fn walk(
    settings: Settings,
    steps: usize,
    foot: impl Fn(usize) -> Foot,
    change: impl Fn(&mut Reading, usize),
) -> (Feel, Vec<Moment>) {
    let (mut feel, mut dice) = (Feel::new(settings), Dice(3));
    let (mut angle, mut rate, mut test, mut push) = (0.0, 0.0, 0.0_f64, 0.0);
    // The motor is 4 ms late.
    let mut waiting = [0.0; 2];
    let moments = (0..steps * STEP)
        .map(|i| {
            let (foot, air) = (foot(i / STEP), i % STEP < STEP / 2);
            if i % 17 == 0 {
                push = foot.muscle * dice.noise();
            }
            let lift = foot.gains[0].mul_add(-angle, -foot.gains[1] * rate) - test;
            waiting.rotate_left(1);
            let gives = core::mem::replace(&mut waiting[1], lift);
            let gives = if waiting[0] == 0.0 { gives } else { waiting[0] };
            let mut reading = Reading {
                rate: (rate + 0.002 * dice.noise() + 0.01) as f32,
                motor: Some(-gives as f32),
                hold: Some(if air { 0.0 } else { 1.0 }),
                trust: 1.0,
            };
            change(&mut reading, i);
            if air {
                rate += (gives + push) / foot.turns * DT;
                angle += rate * DT;
            } else {
                rate *= 0.9;
                angle *= 0.99;
            }
            test = f64::from(feel.step(&reading, Elapsed::seconds(DT as f32)).unwrap());
            (test as f32, air, feel.found())
        })
        .collect();
    (feel, moments)
}

#[test]
fn finds_how_hard_a_foot_is_to_turn_although_the_motor_answers() {
    for turns in [0.015, 0.03, 0.06] {
        for gains in [[0.0; 2], [20.0, 1.3]] {
            let foot = Foot {
                turns,
                gains,
                ..FOOT
            };
            let (feel, _) = walk(SETTINGS, 60, |_| foot, |_, _| {});
            let found = feel.found();
            let (value, unsure) = (f64::from(found.turns), f64::from(found.unsure));
            assert!((value / turns - 1.0).abs() < 0.2, "{value} for {turns}");
            assert!((value - turns).abs() < 3.5 * unsure, "{value} ± {unsure}");
            assert!(found.believed);
            // It uses the careful end.
            assert!((feel.turns() - (found.turns - found.unsure)).abs() < 1e-6);
        }
    }
}

#[test]
fn says_nothing_without_a_test() {
    let settings = Settings {
        size: 0.0,
        ..SETTINGS
    };
    let (feel, moments) = walk(settings, 40, |_| FOOT, |_, _| {});
    assert!(moments.iter().all(|(test, ..)| *test == 0.0));
    assert!(!feel.found().believed);
    assert_eq!(feel.turns(), SETTINGS.table);
}

#[test]
fn only_tests_a_foot_in_the_air_softly_and_not_for_ever() {
    let (feel, moments) = walk(SETTINGS, 120, |_| FOOT, |_, _| {});
    for (i, pair) in moments.windows(2).enumerate() {
        assert!(pair[1].0.abs() <= SETTINGS.size);
        // The motor may change by 1500 N·m/s.
        assert!((pair[1].0 - pair[0].0).abs() <= 1500.0 * DT as f32, "{i}");
        // It begins within 40 ms, and not at once.
        let flies = ((i + 1) % STEP) as f32 * DT as f32;
        if flies < 0.03 {
            assert!(
                pair[1].0.abs() <= SETTINGS.size * (flies + 2.0 * DT as f32) / 0.04,
                "{i}"
            );
        }
        // It fades within 30 ms after the landing.
        if (i + 1) % STEP > STEP / 2 + 15 {
            assert_eq!(pair[1].0, 0.0, "{i}");
        }
    }
    assert!(
        moments[..10 * STEP]
            .iter()
            .any(|(test, ..)| test.abs() > 1.0)
    );
    // It is sure at some time, and leaves the foot alone from then on.
    assert!(feel.found().believed);
    assert!(moments[100 * STEP..].iter().all(|(test, ..)| *test == 0.0));
    // If it never gets sure, it gives up.
    let hard = Foot {
        muscle: 60.0,
        ..FOOT
    };
    let (feel, moments) = walk(SETTINGS, 120, |_| hard, |_, _| {});
    assert!(!feel.found().believed);
    assert!(moments[110 * STEP..].iter().all(|(test, ..)| *test == 0.0));
}

#[test]
fn does_not_test_without_trust_or_readings() {
    let changes: [fn(&mut Reading, usize); 4] = [
        |reading, _| reading.trust = 0.5,
        |reading, _| reading.hold = None,
        |reading, _| reading.rate = f32::NAN,
        |reading, _| reading.trust = f32::NAN,
    ];
    for change in changes {
        let (feel, moments) = walk(SETTINGS, 10, |_| FOOT, change);
        assert!(moments.iter().all(|(test, ..)| *test == 0.0));
        assert_eq!(feel.found().swings, 0);
    }
    // It does not learn from a motor that does not say what it does.
    let (feel, _) = walk(SETTINGS, 20, |_| FOOT, |reading, _| reading.motor = None);
    assert_eq!(feel.found().swings, 0);
}

#[test]
fn forgets_a_swing_with_a_bad_reading_and_nothing_else() {
    let bad = |reading: &mut Reading, i: usize| {
        if i / STEP % 3 == 1 && i % STEP == 200 {
            reading.rate = f32::NAN;
        }
    };
    let (feel, _) = walk(SETTINGS, 90, |_| FOOT, bad);
    let found = feel.found();
    assert!((found.turns / 0.03 - 1.0).abs() < 0.2, "{}", found.turns);
    let (feel, _) = walk(SETTINGS, 9, |_| FOOT, bad);
    assert_eq!(feel.found().swings, 6);
}

#[test]
fn does_not_believe_what_does_not_foretell_the_next_swings() {
    // The motor says something that has nothing to do with the foot: the current sensor is broken, or its sign is wrong.
    let changes: [fn(&mut Reading, usize); 3] = [
        |reading, i| reading.motor = Some((i as f32 * 0.7).sin() * 3.0),
        |reading, _| reading.motor = Some(0.0),
        |reading, _| reading.motor = reading.motor.map(|motor| -motor),
    ];
    for (k, change) in changes.into_iter().enumerate() {
        let (feel, moments) = walk(SETTINGS, 120, |_| FOOT, change);
        assert!(moments.iter().all(|(.., found)| !found.believed), "{k}");
        assert_eq!(feel.turns(), SETTINGS.table);
    }
}

#[test]
fn keeps_a_table_that_is_right() {
    let settings = Settings {
        table: 0.03,
        ..SETTINGS
    };
    let (feel, _) = walk(settings, 120, |_| FOOT, |_, _| {});
    assert!(!feel.found().believed);
    assert_eq!(feel.turns(), 0.03);
}

#[test]
fn stays_within_its_limits() {
    let settings = Settings {
        most: 0.025,
        ..SETTINGS
    };
    let (feel, _) = walk(settings, 120, |_| FOOT, |_, _| {});
    assert!(feel.found().turns > 0.025 && !feel.found().believed);
    assert_eq!(feel.turns(), SETTINGS.table);
}

#[test]
fn notices_a_heavy_boot() {
    // The person changes the shoe in the middle, before it was sure.
    let foot = |step| Foot {
        turns: if step < 7 { 0.015 } else { 0.06 },
        ..FOOT
    };
    let (_, moments) = walk(SETTINGS, 60, foot, |_, _| {});
    for (_, _, found) in moments {
        // Whatever it believes must be close to the foot of that time.
        assert!(
            !found.believed || (found.turns / 0.06 - 1.0).abs() < 0.3,
            "{found:?}"
        );
    }
}

#[test]
fn makes_no_sense_of_bad_settings() {
    for bad in [f32::NAN, f32::INFINITY, -1.0] {
        for settings in [
            Settings {
                size: bad,
                ..SETTINGS
            },
            Settings {
                least: bad,
                ..SETTINGS
            },
            Settings {
                most: bad,
                ..SETTINGS
            },
        ] {
            let (feel, moments) = walk(settings, 5, |_| FOOT, |_, _| {});
            assert!(moments.iter().all(|(test, ..)| *test == 0.0));
            assert_eq!(feel.turns(), SETTINGS.table);
        }
    }
    let mut feel = Feel::new(SETTINGS);
    let reading = Reading {
        rate: 0.0,
        motor: Some(0.0),
        hold: Some(0.0),
        trust: 1.0,
    };
    assert!(feel.step(&reading, Elapsed::seconds(f32::NAN)).is_none());
}

#[test]
fn is_seldom_wrong_about_itself() {
    // Many walks with other chances. The table is too low by half, or right.
    let (mut far, mut unsure, mut fooled) = (0, 0, 0);
    for seed in 0..60 {
        let settings = |table| Settings {
            table,
            seed,
            ..SETTINGS
        };
        let (feel, _) = walk(settings(0.015), 60, |_| FOOT, |_, _| {});
        let found = feel.found();
        unsure += u32::from(!found.believed);
        far += u32::from(found.believed && (found.turns - 0.03).abs() > 2.5 * found.unsure);
        let (feel, _) = walk(settings(0.03), 60, |_| FOOT, |_, _| {});
        fooled += u32::from(feel.found().believed);
    }
    // 2.5 standard deviations are 1 of 80. A right table looks wrong once in 370 looks, but it looks after every swing.
    assert!(
        far <= 5 && unsure <= 3 && fooled <= 5,
        "{far} {unsure} {fooled}"
    );
}

#[test]
fn does_not_learn_from_the_landing() {
    // The controller knows about a landing 20 ms late. Until then, the floor shakes the foot, together with the test.
    let last = core::cell::Cell::new(0.0);
    let floor = |reading: &mut Reading, i: usize| {
        if (STEP / 2 - 10..STEP / 2).contains(&(i % STEP)) {
            last.set(last.get() * -0.7 + 1.0);
            reading.rate += last.get() * 4.0;
            reading.motor = Some(last.get() * 20.0);
        } else {
            last.set(0.0);
        }
    };
    let (clean, _) = walk(SETTINGS, 12, |_| FOOT, |_, _| {});
    let (shaken, _) = walk(SETTINGS, 12, |_| FOOT, floor);
    // The motor and the gyroscope only tell something else in the last moments, so nothing may be different.
    assert_eq!(clean.found(), shaken.found());
}

#[test]
fn only_believes_what_is_sure() {
    for seed in 0..20 {
        let settings = Settings {
            table: 0.008,
            least: 0.004,
            seed,
            ..SETTINGS
        };
        // A strong muscle, so that it takes longer to be sure.
        let strong = Foot {
            muscle: 4.0,
            ..FOOT
        };
        let (_, moments) = walk(settings, 60, |_| strong, |_, _| {});
        assert!(
            moments
                .iter()
                .all(|(.., found)| !found.believed || found.unsure <= 0.12 * found.turns)
        );
    }
}

#[test]
fn does_not_believe_a_mixture_of_two_shoes() {
    // Somebody puts on boots after 8 steps. All swings together say about 0.033, which is wrong for both.
    for seed in 0..30 {
        let settings = Settings {
            table: 0.008,
            least: 0.004,
            seed,
            ..SETTINGS
        };
        let boots = |step| Foot {
            turns: if step < 8 { 0.02 } else { 0.05 },
            ..FOOT
        };
        let (feel, _) = walk(settings, 60, boots, |_, _| {});
        let found = feel.found();
        assert!(
            !found.believed || (found.turns / 0.05 - 1.0).abs() < 0.2,
            "{found:?}"
        );
    }
}
