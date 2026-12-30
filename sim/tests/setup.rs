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
