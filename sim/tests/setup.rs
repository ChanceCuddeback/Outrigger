//! What the programs can be told.

use std::path::Path;

use outrigger_sim::exo::Off;
use outrigger_sim::setup::{Place, Setup};
use outrigger_sim::walker::{Muscles, Numbers, Person, Settings, Walker};

fn read(words: &str) -> Result<Setup, String> {
    Setup::read(words.split_whitespace().map(str::to_owned), |_, _| {
        Ok(false)
    })
    .map_err(|e| e.to_string())
}

fn numbers(name: &str) -> Numbers {
    Numbers::read(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("walkers")
            .join(name),
    )
    .unwrap()
}

#[test]
fn nonsense_is_refused() {
    for words in [
        "--cuff maybe",
        "--balance 0.5",
        "--plumb 1",
        "--traits wings",
        "--traits damping:nan",
        "--traits hill:2",
        "--exo shaping:nan",
        "--exo pjmc:-1",
        "--exo magic:1",
        "--learn 0",
        "--ramp nan",
        "--after -1",
        "--seconds inf",
        "--tilt nan",
        "--ground moon",
        "--ground step:inf",
        "--device",
        "--wings yes",
    ] {
        assert!(read(words).is_err(), "{words}");
    }
    assert!(
        read("--exo shaping:0.1 --until inf --ground step:-0.05 --tilt -2 --cuff no file.txt")
            .is_ok()
    );
}

/// The order of the options does not matter, and the muscles of MuJoCo stay what they are.
#[test]
fn traits_only_change_our_own_muscles() {
    assert_eq!(read("--muscles elastic").unwrap().muscles, Muscles::ELASTIC);
    let changed = read("--traits hill,damping:0.1 --muscles elastic").unwrap();
    let made = changed.muscles.made().unwrap();
    assert_eq!(made.traits, changed.traits);
    assert!((made.traits.damping - 0.1).abs() < 1e-12);
    assert_eq!(made.strain, Muscles::ELASTIC.made().unwrap().strain);
    assert_eq!(read("--traits hill").unwrap().muscles, Muscles::MuJoCo);
}

/// A search makes grounds harder step by step, and every one of them has to exist.
#[test]
fn any_share_of_a_ground_can_be_made() {
    for place in [
        Place::Stairs(0.15),
        Place::Stairs(-0.15),
        Place::Step(0.05),
        Place::Step(-0.002),
        Place::Uneven(0.003, 1),
        Place::Slope(0.1),
    ] {
        for share in [0.0, 1e-6, 0.06, 0.5, 1.0] {
            assert!(place.scaled(share).ground().is_ok(), "{share} of {place:?}");
        }
    }
}

/// The pelvis is over the edge of a high step before any foot is up there. That is no fall.
#[test]
fn nobody_falls_by_looking_down_from_a_step() {
    let person = Person::new(Place::Step(0.3).ground().unwrap(), Muscles::default()).unwrap();
    let mut walker = Walker::new(&person, &numbers("level.txt"), &Settings::default()).unwrap();
    let mut over = 0;
    for _ in 0..300 {
        let moment = walker.step(&mut Off).unwrap();
        let senses = walker.senses();
        if senses.pelvis > 5.0 {
            over += 1;
            let height = walker.world().place(walker.world().body("pelvis").unwrap())[2];
            assert!(
                !moment.fell || height < 0.65 || senses.lean.abs() > 1.0,
                "{height} m and {} rad",
                senses.lean
            );
        }
        if moment.fell {
            break;
        }
    }
    assert!(over > 1, "it has to get there");
}

/// The readings of somebody who falls would give a wrong fit.
#[test]
fn only_somebody_who_walks_can_find_out_how_the_sensors_sit() {
    let setup = Setup::default();
    assert!(setup.fit(&numbers("level.txt")).is_ok());
    assert!(
        setup
            .fit(&numbers("up.txt"))
            .unwrap_err()
            .to_string()
            .contains("fell")
    );
}

/// Without a push, nothing changes, and a push moves the person by what physics says at first.
#[test]
fn a_push_moves_the_person() {
    let person = Person::new(Place::Level.ground().unwrap(), Muscles::MuJoCo).unwrap();
    let speed = |force: f64| {
        let push = Some(outrigger_sim::walker::Push {
            time: 0.1,
            force,
            seconds: 0.1,
        });
        let settings = Settings {
            push,
            ..Settings::default()
        };
        let mut walker = Walker::new(&person, &numbers("level.txt"), &settings).unwrap();
        let rows = walker.walk(&mut Off, 0.3).unwrap().rows;
        (rows[49].speed, rows[100].speed)
    };
    let ((before, after), (same, faster)) = (speed(0.0), speed(100.0));
    assert!((before - same).abs() < 1e-15);
    // 10 N·s against 81 kg are 0.12 m/s, if all of the body moved along.
    assert!(
        (0.08..0.35).contains(&(faster - after)),
        "{}",
        faster - after
    );
}

/// The same number gives the same trials, and another one gives others.
#[test]
fn trials_can_be_repeated() {
    use outrigger_sim::trial::{Kind, exam, lesson};
    assert_eq!(exam(7, 2), exam(7, 2));
    assert_ne!(exam(7, 2), exam(8, 2));
    assert_eq!(exam(7, 2).len(), 40);
    assert_eq!(lesson(&Kind::ALL, 3, 9, |_| 0.5).len(), 9);
    assert!(
        lesson(&Kind::ALL, 3, 100, |_| 0.5)
            .iter()
            .all(|trial| trial.size.abs() <= 15.0 && trial.time > 2.0)
    );
}

/// Shaking changes every number by no more than it says, the same way for the same seed, and not at all for 0.
#[test]
fn shaken_walkers_are_nearly_the_same() {
    use outrigger_sim::trial::shaken;
    let level = numbers("level.txt");
    assert_eq!(shaken(&level, 0.0, 3), level);
    let other = shaken(&level, 0.01, 3);
    assert_eq!(other, shaken(&level, 0.01, 3));
    assert_ne!(other, shaken(&level, 0.01, 4));
    let furthest = level
        .0
        .iter()
        .zip(&other.0)
        .map(|(a, b)| (a - b).abs() / a.abs().max(1e-300))
        .fold(0.0, f64::max);
    assert!(furthest > 0.005 && furthest <= 0.010_000_1, "{furthest}");
}

/// The short option is the same as the four long ones.
#[test]
fn like_sturdy_says_it_all() {
    let all = "--muscles elastic --nerves 2:10 --plumb yes";
    let (short, long) = (read("--like sturdy").unwrap(), read(all).unwrap());
    assert_eq!(
        (short.muscles, short.traits, short.settings),
        (long.muscles, long.traits, long.settings)
    );
    assert!(read("--like nobody").is_err());
}

/// What the README claims about the sturdy walker, on trials that no search has seen. Those before it passed about 1 of 20.
#[test]
fn the_sturdy_walker_is_sturdy() {
    use outrigger_sim::trial::{exam, shaken};
    let setup = read("--like sturdy").unwrap();
    let (numbers, level) = (numbers("sturdy.txt"), setup.person().unwrap());
    let trials = exam(4000, 2);
    let which: Vec<Vec<f64>> = (0..trials.len()).map(|i| vec![i as f64]).collect();
    let passed: f64 = outrigger_sim::tune::in_parallel(&which, |i| {
        let numbers = shaken(&numbers, 0.01, i[0] as u64 + 1);
        let walk = trials[i[0] as usize]
            .walk(&setup, &numbers, &level)
            .unwrap();
        f64::from(u8::from(walk.fell.is_none()))
    })
    .iter()
    .sum();
    assert!(
        passed >= 0.4 * trials.len() as f64,
        "{passed} of {}",
        trials.len()
    );
}

#[test]
fn stairs_are_as_deep_as_asked() {
    let read =
        |line: &str| Setup::read(line.split(' ').map(String::from), |_, _| Ok(false)).unwrap();
    let edges = |line: &str| {
        let setup = read(line);
        setup.last_edge() - setup.run_up
    };
    assert!((edges("--ground stairs-up:0.05") - 7.0 * 0.3).abs() < 1e-9);
    assert!((edges("--ground stairs-down:0.05 --tread 0.7") - 7.0 * 0.7).abs() < 1e-9);
}

/// The easiest trials of a search have to exist, too.
#[test]
fn the_easiest_grounds_can_be_made() {
    use outrigger_sim::trial::{Kind, lesson};
    for hard in [0.0, 0.05, 1.0] {
        for trial in lesson(&Kind::GROUND, 1, 20, |_| hard) {
            assert!(trial.person(&Setup::default()).is_ok(), "{trial:?}");
        }
    }
}

#[test]
fn a_strap_can_be_as_tight_as_asked() {
    let cuff = |line: &str| {
        Setup::read(line.split(' ').map(String::from), |_, _| Ok(false))
            .map(|setup| setup.settings.cuff)
    };
    let snug = cuff("--strap snug").unwrap().unwrap();
    assert_eq!(cuff("--strap 30").unwrap(), Some(snug));
    assert!(snug.tight > 0.0 && snug.slack == 0.0);
    // Half as high, each N presses at half the lever, and moves the cuff twice as far for the same angle.
    let low = cuff("--strap snug:0.15").unwrap().unwrap();
    assert!((low.stiffness - snug.stiffness / 4.0).abs() < 1e-9);
    assert!((low.tight - snug.tight / 2.0).abs() < 1e-9);
    assert_eq!(cuff("--strap snug:0.3").unwrap(), Some(snug));
    let loose = cuff("--strap loose").unwrap().unwrap();
    assert!(loose.tight == 0.0 && loose.slack > 0.0);
    let plain = cuff("--strap snug --flesh firmer:0,bulge:0,soft:2,frame:0")
        .unwrap()
        .unwrap();
    assert_eq!([plain.front.firmer, plain.back.bulge], [0.0; 2]);
    assert!((plain.stiffness - 2.0 * snug.stiffness).abs() < 1e-9 && !plain.carries_imu);
    for odd in [
        "--flesh soft:1",
        "--strap 900",
        "--strap snug --flesh hard:1",
        "--strap -3",
        "--strap snug:3",
    ] {
        assert!(cuff(odd).is_err(), "{odd}");
    }
}
