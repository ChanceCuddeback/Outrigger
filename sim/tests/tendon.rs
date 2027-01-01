//! People whose muscles are changed one by one, and the rule for tendons that stretch.

use std::path::Path;

use outrigger_sim::Side;
use outrigger_sim::exo::Off;
use outrigger_sim::ground::Ground;
use outrigger_sim::muscle::{Fiber, Shape, Tendon, Traits};
use outrigger_sim::reflex::{Gains, Muscle};
use outrigger_sim::setup::Setup;
use outrigger_sim::trial::{MODELS, exam};
use outrigger_sim::walker::{Device, Made, Muscles, Numbers, Person, Settings, Walker, model};
use outrigger_sim::world::{Blueprint, World};

fn numbers(name: &str) -> Numbers {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("walkers");
    Numbers::read(folder.join(name)).unwrap()
}

/// These walkers learned to walk before the motor had a rotor, and the tests here are about muscles and nerves. So they wear it without one.
fn learned_with() -> Device {
    Device {
        rotor: 0.0,
        ..Device::default()
    }
}

fn worn() -> Settings {
    Settings {
        device: learned_with(),
        ..Settings::default()
    }
}

fn walker(muscles: Muscles, name: &str) -> Walker {
    let person = Person::new(Ground::level(), muscles).unwrap();
    Walker::new(&person, &numbers(name), &worn()).unwrap()
}

#[test]
fn choosing_everything_as_it_was_changes_no_bit() {
    let made = Muscles::Made(Muscles::ELASTIC.made().unwrap());
    assert_eq!(Muscles::MuJoCo.with(Traits::default()), Muscles::MuJoCo);
    let [old, new] = [Muscles::ELASTIC, made]
        .map(|muscles| walker(muscles, "elastic.txt").walk(&mut Off, 5.0).unwrap());
    assert_eq!(old, new);
}

/// Ours and those of MuJoCo are the same muscle, but MuJoCo's force is worked out in the middle of a step together with everything else.
#[test]
fn our_own_stiff_muscles_walk_like_those_of_mujoco() {
    let stiff = Muscles::Made(Made {
        strain: [0.0; 11],
        felt: [0.0; 11],
        traits: Traits::MUJOCO,
    });
    let [theirs, ours] = [Muscles::MuJoCo, stiff]
        .map(|muscles| walker(muscles, "level.txt").walk(&mut Off, 0.5).unwrap());
    assert!(theirs.fell.is_none() && ours.fell.is_none());
    // Later on, a small difference makes the foot land in another step of 20 ms.
    let mut worst: f64 = 0.0;
    for (theirs, ours) in theirs.rows.iter().zip(&ours.rows) {
        for side in Side::BOTH {
            worst = worst.max((theirs.legs[side].ankle - ours.legs[side].ankle).abs());
        }
    }
    println!("the ankles are off by {worst:.1e} rad at most");
    assert!(worst < 0.01, "{worst}");
}

#[test]
fn the_nerves_feel_one_muscle_and_the_bones_another() {
    let elastic = Muscles::ELASTIC.made().unwrap();
    let mut walker = walker(
        Muscles::Made(Made {
            strain: [0.0; 11],
            ..elastic
        }),
        "level.txt",
    );
    let world = World::new(&Blueprint::from_file(model()).unwrap());
    let mut most: f64 = 0.0;
    for _ in 0..50 {
        walker.step(&mut Off).unwrap();
        let senses = walker.senses();
        for side in Side::BOTH {
            for muscle in Muscle::ALL {
                let name = format!("{}_{}", muscle.name(), side.letter());
                let place = world.actuator(&name).unwrap();
                let strongest = Shape::of(&world, place).unwrap().strongest();
                let bones = walker.fiber(side, muscle).unwrap().force();
                let nerves = walker.felt(side, muscle).unwrap().force();
                assert!((walker.world().force(place) + bones).abs() < 1e-9 * strongest);
                let felt = senses.legs[side].force[muscle as usize];
                assert!((felt - nerves / strongest).abs() < 1e-12);
                most = most.max((bones - nerves).abs() / strongest);
            }
        }
    }
    assert!(most > 0.02, "they are the same: {most}");
}

#[test]
fn impossible_tendons_are_refused() {
    let elastic = Muscles::ELASTIC.made().unwrap();
    for wrong in [-0.1, 1.5, f64::NAN] {
        let mut made = elastic;
        made.strain[3] = wrong;
        assert!(Person::new(Ground::level(), Muscles::Made(made)).is_err());
        let mut made = elastic;
        made.felt[3] = wrong;
        assert!(Person::new(Ground::level(), Muscles::Made(made)).is_err());
        assert!(numbers("level.txt").for_tendons(wrong, 0.049).is_err());
        assert!(numbers("level.txt").for_tendons(0.1, wrong).is_err());
    }
    let none = Muscles::Elastic {
        achilles: 0.0,
        others: 0.049,
    };
    assert!(Person::new(Ground::level(), none).is_err());
}

#[test]
fn stiff_tendons_need_no_rule_and_others_only_change_two_gains() {
    let level = numbers("level.txt");
    assert_eq!(level.for_tendons(0.0, 0.0).unwrap(), level);
    let gains = |numbers: &Numbers| Gains::from_numbers(&numbers.reflexes());
    let (old, new) = (
        gains(&level),
        gains(&level.for_tendons(0.1, 0.049).unwrap()),
    );
    assert!((new.sol_force / old.sol_force - 0.921).abs() < 1e-3);
    assert!((new.fdl_force / old.fdl_force - 1.336).abs() < 1e-3);
    let back = Gains {
        sol_force: old.sol_force,
        fdl_force: old.fdl_force,
        ..new
    };
    assert_eq!(back, old);
}

/// A calf that answers to its own force while the ankle bends slowly and then stretches fast, as in stance.
fn stance(tendon: Tendon, gain: f64) -> Vec<f64> {
    let world = World::new(&Blueprint::from_file(model()).unwrap());
    let shape = Shape::of(&world, world.actuator("soleus_r").unwrap()).unwrap();
    // In usual lengths of the fibers.
    let long = |time: f64| {
        if time < 0.45 {
            0.35 + 0.35 * time / 0.45
        } else {
            0.7 - 0.35 * (time - 0.45) / 0.15
        }
    };
    let length = |time| shape.tendon_length() + long(time) * shape.usual_length();
    let mut fiber = Fiber::new(shape, tendon, length(0.0), 0.01);
    let mut excitation = 0.01;
    (0..300_u32)
        .map(|i| {
            let (before, now) = (0.002 * f64::from(i), 0.002 * f64::from(i + 1));
            if i % 10 == 0 {
                excitation = (0.01 + gain * fiber.force() / shape.strongest()).min(1.0);
            }
            let speed = (length(now) - length(before)) / 0.002;
            fiber.step(excitation, length(now), speed, 0.002) / shape.strongest()
        })
        .collect()
}

#[test]
fn with_the_rule_an_elastic_calf_pulls_more_like_a_stiff_one() {
    let level = numbers("level.txt");
    let gain = |numbers: &Numbers| Gains::from_numbers(&numbers.reflexes()).sol_force;
    let stiff = stance(Tendon::Stiff, gain(&level));
    for strain in [0.08, 0.10, 0.12] {
        let off = |gain| {
            let elastic = stance(Tendon::Elastic { strain }, gain);
            let squares = stiff.iter().zip(&elastic).map(|(a, b)| (a - b).powi(2));
            (squares.sum::<f64>() / stiff.len() as f64).sqrt()
        };
        let (old, new) = (
            off(gain(&level)),
            off(gain(&level.for_tendons(strain, 0.049).unwrap())),
        );
        println!("{strain}: off by {old:.3} without the rule, and {new:.3} with it");
        assert!(new < 0.9 * old, "{strain}: {old} {new}");
    }
}

/// `walkers/soft.txt` is only the rule, and no search. With half the passive pull it stays up far more often, with each of the three tendons.
#[test]
fn half_the_passive_pull_makes_the_soft_walker_sturdier() {
    let soft = numbers("soft.txt");
    assert_eq!(soft, numbers("level.txt").for_tendons(0.1, 0.049).unwrap());
    // Trials of a search, not those that walkers are judged by.
    let trials = exam(900, 1);
    for (name, muscles) in &MODELS[1..] {
        let passed = |passive| {
            let traits = Traits {
                passive,
                ..Traits::default()
            };
            let setup = Setup {
                muscles: muscles.with(traits),
                settings: worn(),
                ..Setup::default()
            };
            let level = setup.person().unwrap();
            let walks = trials.iter().map(|trial| trial.walk(&setup, &soft, &level));
            walks
                .filter(|walk| walk.as_ref().is_ok_and(|walk| walk.fell.is_none()))
                .count()
        };
        let (usual, half) = (passed(1.0), passed(0.5));
        println!("{name}: {usual} of 20 trials, and {half} with half the passive pull");
        assert!(half >= usual + 3, "{name}");
    }
}

/// Half the passive pull is only for our own elastic muscles. Those that are read from the model stay as MuJoCo has them.
#[test]
fn elastic_muscles_pull_half_as_hard_at_rest() {
    assert_eq!(Muscles::ELASTIC.made().unwrap().traits.passive, 0.5);
    assert_eq!(Traits::MUJOCO.passive, 1.0);
    assert_eq!(
        Traits {
            passive: 1.0,
            ..Traits::default()
        },
        Traits::MUJOCO
    );
}
