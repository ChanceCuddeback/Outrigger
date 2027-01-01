//! How often the reflexes answer, and how late.

use std::path::Path;

use outrigger_sim::exo::{Exo, Off, Readings};
use outrigger_sim::ground::Ground;
use outrigger_sim::nerves::{Lines, Nerves};
use outrigger_sim::reflex::{Gains, LegSenses, Muscle, Reflexes, Senses};
use outrigger_sim::setup::Setup;
use outrigger_sim::walker::{Device, Muscles, Numbers, Person, STEP, Settings, Walk, Walker};
use outrigger_sim::{PerSide, Side};

const TURN: f64 = 0.002;

fn numbers(name: &str) -> Numbers {
    let home = Path::new(env!("CARGO_MANIFEST_DIR"));
    Numbers::read(home.join("walkers").join(name)).unwrap()
}

/// These walkers learned to walk before the motor had a rotor, and the tests here are about muscles and nerves. So they wear it without one.
fn learned_with() -> Device {
    Device {
        rotor: 0.0,
        ..Device::default()
    }
}

fn settings(every: usize, late: f64, people: f64) -> Settings {
    Settings {
        device: learned_with(),
        nerves: Nerves {
            every,
            late,
            people,
        },
        ..Settings::default()
    }
}

fn walk(settings: &Settings, exo: &mut impl Exo, seconds: f64) -> Walk {
    let person = Person::new(Ground::level(), Muscles::MuJoCo).unwrap();
    Walker::new(&person, &numbers("level.txt"), settings)
        .unwrap()
        .walk(exo, seconds)
        .unwrap()
}

/// Without a change, the reflexes answer once in 20 ms to what there is right then. Here somebody does that by hand.
#[test]
fn at_first_they_answer_every_20_ms() {
    for (name, muscles) in [
        ("level.txt", Muscles::MuJoCo),
        ("elastic.txt", Muscles::ELASTIC),
    ] {
        let person = Person::new(Ground::level(), muscles).unwrap();
        let numbers = numbers(name);
        let make = || Walker::new(&person, &numbers, &Settings::default()).unwrap();
        let (mut usual, mut by_hand) = (make(), make());
        let gains = Gains::from_numbers(&numbers.reflexes());
        let mut reflexes = Reflexes::new(PerSide::new(|_| gains), Side::Right);
        for _ in 0..(3.0 / STEP) as usize {
            let drive = reflexes.step(&by_hand.senses(), &PerSide::default());
            let other = by_hand.step_with(&drive, &mut Off).unwrap();
            assert_eq!(usual.step(&mut Off).unwrap(), other);
        }
    }
}

/// If everything grows by 1 each second, what arrives is as much smaller as it is late.
#[test]
fn signals_arrive_as_late_as_they_should() {
    let felt = |x: f64| Senses {
        lean: x,
        lean_rate: x,
        pelvis: x,
        pelvis_speed: x,
        legs: PerSide::new(|_| LegSenses {
            other_ankle: x,
            other_ankle_speed: x,
            load: x,
            other_load: x,
            hip: x,
            knee: x,
            ankle: x,
            toes: x,
            hip_rate: x,
            knee_rate: x,
            force: [x; 11],
        }),
    };
    for (every, late, people) in [
        (1, 0.012, 0.0),
        (1, 0.0, 1.0),
        (2, 0.003, 0.5),
        (5, 0.0, 2.0),
    ] {
        let nerves = Nerves {
            every,
            late,
            people,
        };
        let mut lines = Lines::new(nerves).unwrap();
        // Before the start, all was as in the first moment.
        assert_eq!(lines.feel(felt(0.0)), felt(0.0));
        let mut now = 0.0;
        let mut arrived = Senses::default();
        for i in 1..=200 {
            now = f64::from(i) * every as f64 * TURN;
            arrived = lines.feel(felt(now));
        }
        let near = |x: f64, seconds: f64| {
            let should = now - late - seconds * people;
            assert!((x - should).abs() < 1e-9, "{x} and not {should}");
        };
        // Forces and loads are 2 ms old when they come in.
        let near_force = |x: f64, seconds: f64| near(x - TURN, seconds);
        near(arrived.lean, 0.018);
        near(arrived.lean_rate, 0.018);
        near(arrived.pelvis, 0.018);
        near(arrived.pelvis_speed, 0.018);
        for side in Side::BOTH {
            let leg = arrived.legs[side];
            near(leg.other_ankle, 0.040);
            near(leg.other_ankle_speed, 0.040);
            near_force(leg.load, 0.005);
            near_force(leg.other_load, 0.005);
            near(leg.hip, 0.003);
            near(leg.hip_rate, 0.003);
            near(leg.knee, 0.005);
            near(leg.knee_rate, 0.005);
            near(leg.ankle, 0.010);
            near(leg.toes, 0.010);
            near_force(leg.force[Muscle::Glu as usize], 0.003);
            near_force(leg.force[Muscle::Vas as usize], 0.005);
            near_force(leg.force[Muscle::Sol as usize], 0.010);
        }

        // On the way back, only the delays of people count.
        let mut lines = Lines::new(nerves).unwrap();
        let mut told = PerSide::default();
        for i in 0..=200 {
            told = lines.tell(PerSide::new(|_| [f64::from(i) * TURN; 11]));
        }
        for (muscle, seconds) in [
            (Muscle::Hfl, 0.003),
            (Muscle::Bfsh, 0.005),
            (Muscle::Gas, 0.010),
        ] {
            let should = 0.4 - seconds * people;
            assert!((told.left[muscle as usize] - should).abs() < 1e-9);
        }
    }
    assert!(Lines::new(Nerves::default()).is_none());
}

/// Who gets called ten times as often has to wait for ten times as many calls until a leg lets go.
#[test]
fn a_leg_lets_go_after_the_same_time() {
    let leg = LegSenses {
        load: 0.5,
        other_load: 0.5,
        hip: 3.0,
        knee: 3.0,
        ankle: 1.5,
        toes: 1.5,
        force: [0.2; 11],
        ..LegSenses::default()
    };
    let mut senses = Senses {
        legs: PerSide::new(|_| leg),
        ..Senses::default()
    };
    let gains = Gains::from_numbers(&numbers("level.txt").reflexes());
    // First both stand, and the right one is the next to swing. Then it is the left one, which is further from its target.
    senses.legs.right.hip = 3.3;
    for lag in [1, 10, 15] {
        let mut reflexes = Reflexes::new(PerSide::new(|_| gains), Side::Right).with_lag(lag);
        let mut senses = senses;
        for _ in 0..40 {
            reflexes.step(&senses, &PerSide::default());
        }
        senses.legs.right.hip = 3.0;
        senses.legs.left.hip = 3.3;
        let drives: Vec<_> = (0..40)
            .map(|_| reflexes.step(&senses, &PerSide::default()))
            .collect();
        let changed = drives.iter().position(|drive| *drive != drives[0]);
        assert_eq!(changed, Some(lag));
    }
}

/// With answers every 20 ms, the tiniest change makes another walk after some steps. With quick ones that are 12 ms late, the same walker finds
/// back to its way.
#[test]
fn quick_nerves_forget_a_tiny_change() {
    let apart = |mut settings: Settings| {
        let one = walk(&settings, &mut Off, 10.0);
        settings.faster = 1e-6;
        let other = walk(&settings, &mut Off, 10.0);
        assert!(one.fell.is_none() && other.fell.is_none());
        one.rows[4500..]
            .iter()
            .zip(&other.rows[4500..])
            .map(|(one, other)| (one.speed - other.speed).abs())
            .fold(0.0, f64::max)
    };
    let (slow, quick) = (
        apart(settings(10, 0.0, 0.0)),
        apart(settings(1, 0.012, 0.0)),
    );
    assert!(slow > 1e-3, "{slow}");
    assert!(quick < 1e-5, "{quick}");
}

/// Someone who feels everything and does nothing.
struct Feels;

impl Exo for Feels {
    fn torque(&mut self, _: Side, _: &Readings) -> f64 {
        0.0
    }
}

/// Reading the sensors works out forces anew in each step. The nerves must not feel those earlier than without it.
#[test]
fn a_controller_that_feels_does_not_change_the_nerves() {
    for every in [1, 2, 5] {
        let settings = settings(every, 0.012, 0.0);
        let (with, without) = (
            walk(&settings, &mut Feels, 2.0),
            walk(&settings, &mut Off, 2.0),
        );
        for (with, without) in with.rows.iter().zip(&without.rows) {
            assert!((with.speed - without.speed).abs() < 1e-6);
        }
    }
}

/// Everything that counts time still has steps of 20 ms, and the strides are as long as the time between them.
#[test]
fn time_goes_on_as_before() {
    let walk = walk(&settings(1, 0.012, 0.0), &mut Off, 10.0);
    assert_eq!(walk.rows.len(), 5000);
    for side in Side::BOTH {
        let strides = &walk.strides[side];
        assert!((8..=10).contains(&strides.len()));
        for pair in strides.windows(2) {
            assert!((pair[1].time - pair[0].time - pair[1].stride.seconds).abs() < 0.021);
        }
    }
}

#[test]
fn options_and_nonsense() {
    let read = |words: &str| {
        Setup::read(words.split_whitespace().map(str::to_owned), |_, _| {
            Ok(false)
        })
        .map(|setup| setup.settings.nerves)
    };
    let nerves = |every, late, people| settings(every, late, people).nerves;
    assert_eq!(read("").unwrap(), nerves(10, 0.0, 0.0));
    assert_eq!(read("--nerves 20").unwrap(), nerves(10, 0.0, 0.0));
    assert_eq!(read("--nerves 4").unwrap(), nerves(2, 0.0, 0.0));
    assert_eq!(read("--nerves 2:12").unwrap(), nerves(1, 0.012, 0.0));
    assert_eq!(read("--nerves 2:0:1").unwrap(), nerves(1, 0.0, 1.0));
    for bad in ["3", "0", "2:x", "2:-1", "2:0:nan", "2:1:2:3"] {
        assert!(read(&format!("--nerves {bad}")).is_err(), "{bad}");
    }
    let person = Person::new(Ground::level(), Muscles::MuJoCo).unwrap();
    for bad in [
        settings(0, 0.0, 0.0),
        settings(3, 0.0, 0.0),
        settings(20, 0.0, 0.0),
        settings(1, 1.0, 0.0),
        settings(1, f64::NAN, 0.0),
        settings(1, 0.0, -1.0),
    ] {
        assert!(Walker::new(&person, &numbers("level.txt"), &bad).is_err());
    }
}
