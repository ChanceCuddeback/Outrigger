//! People who get used to a motor in a real walk.

use std::path::Path;

use outrigger_sim::Side;
use outrigger_sim::adapt::Factors;
use outrigger_sim::setup::Setup;
use outrigger_sim::walker::{Numbers, Strode, Walk};

/// Lets the walker `tutorial` walk with these options.
fn walk(options: &str) -> Walk {
    let words = "--device tutorial ".to_owned() + options;
    let setup = Setup::read(words.split_whitespace().map(str::to_owned), |_, _| {
        Ok(false)
    })
    .unwrap();
    let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("walkers/tutorial.txt");
    let numbers = Numbers::read(file).unwrap();
    setup
        .walk(&setup.person().unwrap(), &numbers, None)
        .unwrap()
        .0
}

/// The average over all strides of both legs that ended in this time.
fn average(walk: &Walk, from: f64, to: f64, what: impl Fn(&Strode) -> f64) -> f64 {
    let all: Vec<f64> = Side::BOTH
        .iter()
        .flat_map(|side| &walk.strides[*side])
        .filter(|one| (from..to).contains(&one.time))
        .map(what)
        .collect();
    assert!(all.len() > 10);
    all.iter().sum::<f64>() / all.len() as f64
}

fn total(one: &Strode) -> f64 {
    one.stride.own.ankle + one.stride.helped.ankle
}

#[test]
fn without_a_motor_nobody_learns_anything() {
    let (learns, does_not) = (walk("--seconds 40 --learn 10"), walk("--seconds 40"));
    assert_eq!(learns.fell, None);
    // Not only nearly the same. `assert_eq` would print all of both walks.
    let same = learns == does_not;
    assert!(same);
    let strides = &learns.strides.right;
    assert!((35..42).contains(&strides.len()), "{}", strides.len());
    assert!(strides.iter().all(|one| one.factors == Factors::default()));
}

/// A single walk says little, because chance decides much. In 10 walks of 120 s, 10 fell without learning, and 2 with it.
#[test]
fn whoever_learns_falls_less_and_the_calf_does_less() {
    let walks = |learns: &str| {
        std::thread::scope(|scope| {
            let started: Vec<_> = (0..6)
                .map(|seed| {
                    let after = 20.0 + 0.23 * f64::from(seed);
                    let options = format!("--exo shaping:0.15 --after {after} --ramp 40 --seconds 100 --seed {seed} {learns}");
                    scope.spawn(move || walk(&options))
                })
                .collect();
            started
                .into_iter()
                .map(|one| one.join().unwrap())
                .collect::<Vec<_>>()
        })
    };
    let fell = |walks: &[Walk]| walks.iter().filter(|walk| walk.fell.is_some()).count();
    let (does_not, learns) = (walks(""), walks("--learn 10"));
    assert!(fell(&does_not) >= 5, "{} of 6", fell(&does_not));
    assert!(fell(&learns) <= 4, "{} of 6", fell(&learns));

    for learns in learns.iter().filter(|walk| walk.fell.is_none()) {
        let compared = |what: fn(&Strode) -> f64| {
            average(learns, 75.0, 100.0, what) / average(learns, 8.0, 20.0, what)
        };
        // The ankle pushes as much as before, and the muscles do less of it.
        let total = compared(total);
        assert!((total - 1.0).abs() < 0.06, "{total}");
        let own = compared(|one| one.stride.own.ankle);
        assert!(own < 0.88, "{own}");
        let calf = compared(|one| one.calf);
        assert!(calf < 0.8, "{calf}");
    }
}

#[test]
fn a_motor_starts_slowly_and_stops_at_once() {
    let walk = walk("--exo timed:4 --after 5 --ramp 6 --until 14 --seconds 16");
    let highest = |from: f64, to: f64| {
        walk.rows
            .iter()
            .filter(|row| (from..to).contains(&row.time))
            .map(|row| row.legs.right.torque.max(row.legs.left.torque))
            .fold(0.0, f64::max)
    };
    assert_eq!(highest(0.0, 5.0), 0.0);
    // It gets less than half of 4 N·m in the first half of the ramp.
    assert!(highest(5.0, 8.0) > 0.5 && highest(5.0, 8.0) < 2.01);
    assert!(highest(11.1, 14.0) > 3.5);
    assert_eq!(highest(14.02, 16.0), 0.0);
}
