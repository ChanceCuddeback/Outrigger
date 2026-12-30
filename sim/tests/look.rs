//! Looking where to step: what must be true for any numbers, and what the walker `looks` manages.

use std::path::Path;

use outrigger_sim::exo::Off;
use outrigger_sim::ground::Ground;
use outrigger_sim::look::{Look, Looking, Seen};
use outrigger_sim::reflex::{Gains, LegSenses, Senses};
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

/// Files with only the numbers for edges.
#[test]
fn a_walker_who_only_sees_edges_can_be_read() {
    let looks = numbers("looks").1.numbers();
    assert!(looks[..Look::EDGES].iter().any(|x| *x != 0.0));
    assert!(looks[Look::EDGES..].iter().all(|x| *x == 0.0));
}

#[test]
fn it_sees_how_steep_it_is() {
    let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} {b}");
    close(Looking::grade(20.0, &Ground::level()), 0.0);
    // The ramp goes from 5 to 15 m.
    let ramp = |angle| Ground::slope(angle).unwrap();
    close(Looking::grade(10.0, &ramp(0.1)), 0.1_f64.tan());
    close(Looking::grade(10.0, &ramp(-0.1)), -0.1_f64.tan());
    close(Looking::grade(2.0, &ramp(0.1)), 0.0);
    assert!(Looking::grade(f64::NAN, &ramp(0.1)).is_finite());
}

#[test]
fn the_gait_shifts_with_the_grade() {
    let all = numbers("level").reflexes();
    let level = Gains::from_numbers(&all);
    let more: [f64; 51] = std::array::from_fn(|i| 0.01 * i as f64);
    let looking = Looking::new(Look {
        uphill: more,
        ..Look::default()
    });
    let at = |grade| {
        let mut gains = level;
        looking.climb(&mut gains, grade);
        gains
    };
    // Level and downhill stay as they were, to the last bit.
    assert_eq!(at(0.0), level);
    assert_eq!(at(-0.2), level);
    // 20 % is twice as much as 10 %.
    let there = Gains::from_numbers(&std::array::from_fn(|i| all[i] + 2.0 * more[i]));
    let up = at(0.2);
    for (a, b) in [
        (up.lean, there.lean),
        (up.leg, there.leg),
        (up.sol_force, there.sol_force),
        (up.vas_landing, there.vas_landing),
    ] {
        assert!((a - b).abs() < 1e-9, "{a} {b}");
    }
}

/// The setup that `sturdy` and `ground` were tuned with.
fn sturdy_setup(more: &str) -> Setup {
    let line = format!("--like sturdy {more}");
    Setup::read(line.split_whitespace().map(String::from), |_, _| Ok(false)).unwrap()
}

/// So `ground` keeps all that `sturdy` can do there.
#[test]
fn on_level_ground_the_walker_for_ramps_is_the_sturdy_one() {
    let setup = sturdy_setup("--seconds 8");
    let person = setup.person().unwrap();
    let walk = |name| setup.walk(&person, &numbers(name), None).unwrap().0;
    assert_eq!(walk("sturdy"), walk("ground"));
}

/// Of 8 ramps of 2.4° each, it was 6 up and 8 down, and 3 and 2 for `sturdy`. Another computer may round differently, so this asks for less.
#[test]
fn the_walker_for_ramps_gets_up_and_down_low_ones() {
    use outrigger_sim::trial::{Kind, exam_of};
    let setup = sturdy_setup("");
    let mut all = (0, 0);
    for kind in [Kind::RampUp, Kind::RampDown] {
        // The first grade.
        let ramps = &exam_of(&[kind], 5000, 8)[..8];
        let managed = |name| {
            let tries: Vec<Vec<f64>> = (0..8).map(|i| vec![f64::from(i)]).collect();
            let passed = in_parallel(&tries, |i| {
                let trial = &ramps[i[0] as usize];
                let person = trial.person(&setup).unwrap().unwrap();
                let went = trial.outcome(&setup, &numbers(name), &person).unwrap();
                f64::from(u8::from(went.passed))
            });
            passed.iter().sum::<f64>() as usize
        };
        let (sturdy, ground) = (managed("sturdy"), managed("ground"));
        println!("{}: {sturdy} and {ground} of 8", kind.name());
        all = (all.0 + sturdy, all.1 + ground);
    }
    assert!(all.1 >= 10 && all.1 > all.0 + 3, "{all:?} of 16");
}
