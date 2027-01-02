//! The insole of the muscle simulator, against forces whose center is known.

use outrigger_ankle::{INSOLE, row_sums};
use outrigger_sim::{
    setup::Setup,
    sheet::{Sheet, usual},
    walker::Numbers,
};

/// Three cells of a row cover so much of its width.
fn covered() -> f64 {
    3.0 * f64::from(INSOLE.cell[1] / INSOLE.size[1])
}

/// What the rows read on average over many readings, in N.
fn read(sheet: &mut Sheet, pushes: &[[f64; 2]], motor: f64) -> [f64; 4] {
    let mut sums = [0.0; 4];
    for _ in 0..500 {
        let cells = sheet.read(pushes, motor, 0.002).map(|cell| cell as f32);
        for (sum, row) in sums.iter_mut().zip(row_sums(&cells)) {
            *sum += f64::from(row) / 500.0;
        }
    }
    sums
}

#[test]
fn a_row_feels_what_is_over_it_and_no_more() {
    let places = usual();
    for (i, place) in places.into_iter().enumerate() {
        for seed in 0..20 {
            let rows = read(&mut Sheet::new(seed, usual()), &[[place, 400.0]], 0.0);
            // A cell of 2 cm gets 39 % of a force that is 2 cm wide. It may be off by 10 %, and creeps by up to 5 %.
            let right = 400.0 * covered() * 0.391;
            assert!((rows[i] / right - 1.0).abs() < 0.16, "{rows:?} {right}");
            assert!(
                rows.iter()
                    .enumerate()
                    .all(|(k, row)| k == i || *row < 0.1 * right)
            );
        }
    }
}

#[test]
fn the_motor_moves_the_force_on_the_insole_but_not_on_the_floor() {
    // With 15 N·m and 500 N, the foot pushes 3 cm further back on the plate than the plate on the floor.
    let places = usual();
    let moved = read(
        &mut Sheet::new(3, usual()),
        &[[places[2] + 0.03, 500.0]],
        15.0,
    );
    let still = read(&mut Sheet::new(3, usual()), &[[places[2], 500.0]], 0.0);
    for (moved, still) in moved.iter().zip(still) {
        assert!((moved - still).abs() < 1.0, "{moved} {still}");
    }
}

#[test]
fn nothing_on_it_reads_nothing_and_dead_cells_too() {
    let mut sheet = Sheet::new(1, usual());
    assert!(read(&mut sheet, &[], 10.0).iter().all(|row| *row < 0.1));
    let place = usual()[1];
    sheet.kill(3..6);
    assert_eq!(read(&mut sheet, &[[place, 800.0]], 0.0)[1], 0.0);
}

#[test]
fn the_rows_can_be_somewhere_else() {
    let read = |value: &str| {
        let words = ["--insole", value].map(String::from);
        Setup::read(words, |_, _| Ok(false)).map(|setup| setup.insole)
    };
    assert_eq!(read("no").unwrap(), None);
    assert_eq!(read("yes").unwrap(), Some(usual()));
    assert_eq!(
        read("-0.04:0.04:0.12:0.18").unwrap(),
        Some([-0.04, 0.04, 0.12, 0.18])
    );
    for nonsense in ["maybe", "-0.04:0.04:0.12", "0.1:0:0.2:0.3", "0:NaN:1:2"] {
        assert!(read(nonsense).is_err(), "{nonsense}");
    }
}

#[test]
fn in_a_walk_the_controller_feels_it_once_it_knows_its_scales() {
    let walk = |insole: &str| {
        let words = format!(
            "--like sturdy --seconds 20 --strap snug --after 1 --ramp 2 --exo lidar:0.15 --insole {insole}"
        );
        let setup = Setup::read(words.split(' ').map(String::from), |_, _| Ok(false)).unwrap();
        let file = concat!(env!("CARGO_MANIFEST_DIR"), "/walkers/sturdy.txt");
        let person = setup.person().unwrap();
        setup
            .walk(&person, &Numbers::read(file).unwrap(), None)
            .unwrap()
            .0
    };
    let (with, without) = (walk("-0.04:0.04:0.12:0.18"), walk("no"));
    let differ = |from: usize, to: usize| {
        with.rows[from..to]
            .iter()
            .zip(&without.rows[from..to])
            .map(|(with, without)| (with.legs.right.torque - without.legs.right.torque).abs())
            .fold(0.0, f64::max)
    };
    assert_eq!(differ(0, 1000), 0.0);
    assert!(differ(8000, 9500) > 1.0);
}
