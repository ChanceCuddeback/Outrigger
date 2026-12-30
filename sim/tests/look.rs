//! Looking where to step: what must be true for any numbers, and what the walker `looks` manages.

use std::path::Path;

use outrigger_sim::exo::Off;
use outrigger_sim::ground::Ground;
use outrigger_sim::look::{Look, Looking, Seen};
use outrigger_sim::reflex::{Gains, LegSenses, Muscle, Reflexes, Senses};
use outrigger_sim::setup::{Place, Setup};
use outrigger_sim::tune::in_parallel;
use outrigger_sim::walker::{Muscles, Numbers, Person, Settings, Walk, Walker};
use outrigger_sim::{PerSide, Side};

fn numbers(name: &str) -> Numbers {
    let home = Path::new(env!("CARGO_MANIFEST_DIR"));
    Numbers::read(home.join(format!("walkers/{name}.txt"))).unwrap()
}

/// Walks for 8 s on level ground, or whatever this ground is.
fn walk(ground: Ground, numbers: &Numbers) -> Walk {
    let person = Person::new(ground, Muscles::MuJoCo).unwrap();
    let mut walker = Walker::new(&person, numbers, &Settings::default()).unwrap();
    walker.walk(&mut Off, 8.0).unwrap()
}

/// The right leg swings, and the left one stands. All that matters here is where the ankles are, in m.
fn senses(right: f64, left: f64) -> Senses {
    let leg = |other_ankle| LegSenses {
        other_ankle,
        ..LegSenses::default()
    };
    Senses {
        legs: PerSide {
            right: leg(left),
            left: leg(right),
        },
        ..Senses::default()
    }
}

const RIGHT_SWINGS: PerSide<bool> = PerSide {
    right: true,
    left: false,
};

/// Both feet stand 0.7 m apart, and then the right one leaves the floor.
fn seen(ground: &Ground, left: f64) -> PerSide<Seen> {
    let mut looking = Looking::new(Look::default());
    looking.see(&senses(left - 0.7, left), PerSide::default(), ground);
    looking.see(&senses(left - 0.7, left), RIGHT_SWINGS, ground)
}

#[test]
fn without_edges_looking_changes_nothing_at_all() {
    let (blind, looks) = (numbers("level"), numbers("looks"));
    assert_eq!(blind.0, looks.0);
    assert!(blind.1.is_blind() && !looks.1.is_blind());
    let blind_walk = walk(Ground::level(), &blind);
    assert_eq!(blind_walk.fell, None);
    assert_eq!(blind_walk, walk(Ground::level(), &looks));
    // With an edge, it does.
    let step = || Ground::single_step(0.05).unwrap();
    assert_ne!(walk(step(), &blind), walk(step(), &looks));
}

#[test]
fn a_look_survives_numbers_and_files() {
    let all: [f64; Look::COUNT] = std::array::from_fn(|i| i as f64 + 0.1);
    let look = Look::from_numbers(&all);
    assert_eq!(look.numbers(), all);
    let looks = Numbers(numbers("level").0, look);
    let path = std::env::temp_dir().join(format!("outrigger_look_{}.txt", std::process::id()));
    looks.write(&path).unwrap();
    let back = Numbers::read(&path).unwrap();
    std::fs::remove_file(&path).unwrap();
    assert_eq!(back, looks);
}

#[test]
fn it_sees_how_high_the_step_is() {
    // The edge is at 5 m. The left foot stands 0.35 m in front of it, and the right one will land 0.35 m behind it.
    let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} {b}");
    let up = seen(&Ground::single_step(0.1).unwrap(), 4.65);
    close(up.right.over, 0.1);
    close(up.right.rise, 0.1);
    close(up.right.shift, 0.0);
    close(up.left.over, 0.0);
    close(up.left.rise, 0.0);
    // Nothing has to be lifted on the way down.
    let down = seen(&Ground::single_step(-0.1).unwrap(), 4.65);
    close(down.right.over, 0.0);
    close(down.right.rise, -0.1);
    // One foot is up already, so the other one has to get over the edge, but not higher than that foot.
    let second = seen(&Ground::single_step(0.1).unwrap(), 5.2);
    close(second.right.over, 0.1);
    close(second.right.rise, 0.0);
    close(second.left.rise, 0.1);
}

#[test]
fn a_foot_never_aims_for_an_edge() {
    let ground = Ground::single_step(0.1).unwrap();
    for i in 0..100 {
        let left = 4.0 + 0.01 * f64::from(i);
        let shift = seen(&ground, left).right.shift;
        let lands = left + 0.7 + shift;
        // The foot of the model goes from 5 cm behind the ankle to 20 cm in front of it.
        let on_edge = lands - 0.05 < 5.0 && lands + 0.20 > 5.0;
        assert!(!on_edge, "from {left} it would land at {lands}");
        assert!(shift.abs() < 0.14, "{shift}");
    }
}

#[test]
fn aims_and_gains_have_limits() {
    let gains = PerSide::new(|_| Gains::from_numbers(&numbers("level").reflexes()));
    let heights = [
        0.0,
        0.05,
        -0.05,
        0.5,
        -0.5,
        1e9,
        -1e9,
        f64::NAN,
        f64::INFINITY,
    ];
    for size in [0.1, -0.1, 1e3, -1e3, f64::MAX, f64::NAN] {
        let looking = Looking::new(Look::from_numbers(&[size; Look::COUNT]));
        for over in heights {
            for rise in heights {
                let seen = PerSide::new(|_| Seen {
                    over,
                    rise,
                    shift: rise,
                });
                let (aims, changed) = looking.answer(&seen, RIGHT_SWINGS, &gains);
                assert_eq!(aims.left, outrigger_sim::reflex::Aim::default());
                let aim = aims.right;
                assert!(aim.leg.abs() <= 0.5, "{aim:?}");
                assert!(aim.knee.abs() <= 0.9, "{aim:?}");
                assert!(aim.ankle.abs() <= 0.6, "{aim:?}");
                let (was, is) = (&gains.left, &changed.left);
                for (was, is) in [
                    (was.glu_force, is.glu_force),
                    (was.vas_force, is.vas_force),
                    (was.sol_force, is.sol_force),
                    (was.gas_force, is.gas_force),
                ] {
                    assert!(is >= 0.0 && is <= 3.0 * was, "{was} {is}");
                }
                assert!((is.lean - was.lean).abs() <= 0.5);
            }
        }
    }
}

#[test]
fn bad_places_are_not_remembered() {
    let ground = Ground::single_step(0.1).unwrap();
    let mut looking = Looking::new(Look::default());
    looking.see(&senses(3.95, 4.65), PerSide::default(), &ground);
    let bad = looking.see(&senses(f64::NAN, 4.65), RIGHT_SWINGS, &ground);
    assert_eq!(bad, PerSide::default());
    let after = looking.see(&senses(3.95, 4.65), RIGHT_SWINGS, &ground);
    assert_eq!(after, seen(&ground, 4.65));
}

/// How many of 40 run-ups a walker manages. The search never saw any of these.
fn managed(name: &str, height: f64) -> usize {
    let numbers = numbers(name);
    let setup = Setup {
        place: Place::Step(height),
        ..Setup::default()
    };
    let run_ups: Vec<_> = setup
        .with_run_ups(40)
        .iter()
        .map(|one| vec![one.run_up])
        .collect();
    let managed = in_parallel(&run_ups, |run_up| {
        let setup = Setup {
            run_up: run_up[0],
            ..setup.clone()
        };
        let person = setup.person().unwrap();
        let (walk, walker) = setup.walk(&person, &numbers, None).unwrap();
        f64::from(u8::from(setup.manages(&walk, &walker)))
    });
    managed.iter().sum::<f64>() as usize
}

/// It was 29 of 40, and 31 of 40 for 2 cm down. Another computer may round differently, and a walk that only just works then ends in another
/// way. So this asks for half.
#[test]
fn looking_gets_most_walks_over_5_cm_up_and_2_cm_down() {
    for height in [0.05, -0.02] {
        let (blind, looks) = (managed("level", height), managed("looks", height));
        println!("{height} m: {blind} of 40 blind, {looks} of 40 looking");
        assert!(looks >= 20, "{height} m: {looks}");
        assert!(blind <= 10, "{height} m: {blind}");
    }
}

#[test]
fn manages_means_beyond_the_last_edge() {
    let setup = Setup {
        place: Place::Stairs(0.15),
        run_up: 4.6,
        ..Setup::default()
    };
    assert!((setup.last_edge() - (4.6 + 7.0 * Ground::TREAD)).abs() < 1e-9);
    // Somebody who did not fall, but has not got there yet either.
    let short = Setup {
        seconds: 2.0,
        ..setup
    };
    let person = short.person().unwrap();
    let (walk, walker) = short.walk(&person, &numbers("level"), None).unwrap();
    assert_eq!(walk.fell, None);
    assert!(!short.manages(&walk, &walker));
    assert!(walker.senses().legs[Side::Right].other_ankle < 4.6);
}

/// Somebody who looks, but was made before there was climbing.
#[test]
fn a_walker_with_the_old_look_can_still_be_read() {
    let looks = numbers("looks").1.numbers();
    assert!(looks[..Look::OLD].iter().any(|x| *x != 0.0));
    assert_eq!(looks[Look::OLD..], [0.0; Look::COUNT - Look::OLD]);
}

#[test]
fn climbing_straightens_only_the_leg_that_stands_higher() {
    let gains = PerSide::new(|_| Gains::from_numbers(&numbers("level").reflexes()));
    // Both feet stand, the right one 10 cm higher, with a bent knee and hip.
    let ground = Ground::single_step(0.1).unwrap();
    let mut both = senses(5.35, 4.65);
    for side in Side::BOTH {
        let leg = &mut both.legs[side];
        (leg.load, leg.other_load, leg.knee, leg.hip) = (0.5, 0.5, 2.6, 2.6);
    }
    let drive = |look: Look| {
        let mut reflexes = Reflexes::new(gains, Side::Right);
        let mut looking = Looking::new(look);
        let mut step = || looking.step(&mut reflexes, &both, &PerSide::default(), &ground);
        // At first, one leg is taken to be in the air.
        step();
        step()
    };
    let off = drive(Look::default());
    let climbs = drive(Look {
        climb_knee: 0.5,
        climb_hip: 0.5,
        ..Look::default()
    });
    let muscle =
        |drive: &outrigger_sim::reflex::Drive, muscle: Muscle| drive.right[muscle as usize];
    for one in [Muscle::Vas, Muscle::Glu] {
        assert!(muscle(&climbs, one) > muscle(&off, one) + 0.1, "{one:?}");
    }
    assert_eq!(climbs.left, off.left);
    // Muscles are never excited more than fully, or less than at rest, whatever the numbers are.
    for strength in [1e9, -1e9, f64::NAN] {
        let wild = drive(Look {
            climb_knee: strength,
            climb_hip: strength,
            ..Look::default()
        });
        assert!(
            wild.right.iter().all(|x| (0.01..=1.0).contains(x)),
            "{wild:?}"
        );
    }
}
