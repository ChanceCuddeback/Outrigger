//! The reflexes, compared with those of MyoAssist, and by what they should do.

use std::{collections::HashMap, fs, path::Path};

use outrigger_sim::{
    PerSide, Side,
    reflex::{Aim, Drive, Gains, LegSenses, Muscle, Reflexes, Senses},
};

const WALKS: [(&str, &str); 4] = [
    ("tutorial", "walkers/tutorial.txt"),
    ("level", "../python/bench/walkers/level.txt"),
    ("slow", "../python/bench/walkers/slow.txt"),
    ("up", "../python/bench/walkers/up.txt"),
];

fn read(file: &str) -> String {
    fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join(file)).unwrap()
}

fn numbers(file: &str) -> [f64; 51] {
    let all: Vec<f64> = read(file)
        .split_whitespace()
        .map(|word| word.parse().unwrap())
        .collect();
    assert_eq!(all.len(), 81);
    all[..51].try_into().unwrap()
}

/// What was felt in Python, and what it did.
fn recording(name: &str) -> Vec<(Senses, Drive)> {
    let text = read(&format!("reference/reflexes_{name}.csv"));
    let mut lines = text.lines();
    let columns: HashMap<&str, usize> = lines.next().unwrap().split(',').zip(0..).collect();
    lines
        .map(|line| {
            let row: Vec<f64> = line.split(',').map(|word| word.parse().unwrap()).collect();
            let of = |key: &str| row[columns[key]];
            let senses = Senses {
                lean: of("theta"),
                lean_rate: of("dtheta"),
                pelvis: of("pelvis_x"),
                pelvis_speed: of("pelvis_vx"),
                legs: PerSide::new(|side| {
                    let of = |key: &str| of(&format!("{}_{key}", side.letter()));
                    let mut force = [0.0; 11];
                    for (muscle, key) in [
                        (Muscle::Glu, "F_GLU"),
                        (Muscle::Vas, "F_VAS"),
                        (Muscle::Sol, "F_SOL"),
                        (Muscle::Gas, "F_GAS"),
                        (Muscle::Ham, "F_HAM"),
                        (Muscle::Fdl, "F_FDL"),
                    ] {
                        force[muscle as usize] = of(key);
                    }
                    LegSenses {
                        other_ankle: of("talus_contra_x"),
                        other_ankle_speed: of("talus_contra_vx"),
                        load: of("load_ipsi"),
                        other_load: of("load_contra"),
                        hip: of("phi_hip"),
                        knee: of("phi_knee"),
                        ankle: of("phi_ankle"),
                        toes: of("phi_mtp"),
                        hip_rate: of("dphi_hip"),
                        knee_rate: of("dphi_knee"),
                        force,
                    }
                }),
            };
            let drive = PerSide::new(|side| {
                [
                    "GLU", "HAM", "BFSH", "GAS", "SOL", "HFL", "RF", "VAS", "TA", "FDL", "EDL",
                ]
                .map(|key| of(&format!("{}_stim_{key}", side.letter())))
            });
            (senses, drive)
        })
        .collect()
}

fn reflexes(file: &str, swings_first: Side) -> Reflexes {
    let gains = Gains::from_numbers(&numbers(file));
    Reflexes::new(PerSide::new(|_| gains), swings_first)
}

fn no_aim() -> PerSide<Aim> {
    PerSide::default()
}

/// The largest difference between two drives.
fn apart(one: &Drive, other: &Drive) -> f64 {
    Side::BOTH
        .iter()
        .flat_map(|&side| {
            one[side]
                .iter()
                .zip(&other[side])
                .map(|(a, b)| (a - b).abs())
        })
        .fold(0.0, |most, x| if x <= most { most } else { x })
}

fn swapped<T: Copy>(both: &PerSide<T>) -> PerSide<T> {
    PerSide::new(|side| both[side.other()])
}

/// All the numbers in there, one after the other.
fn sense(senses: &mut Senses, at: usize) -> Option<&mut f64> {
    match at {
        0 => return Some(&mut senses.lean),
        1 => return Some(&mut senses.lean_rate),
        2 => return Some(&mut senses.pelvis),
        3 => return Some(&mut senses.pelvis_speed),
        _ => (),
    }
    let leg = &mut senses.legs[*Side::BOTH.get((at - 4) / 21)?];
    Some(match (at - 4) % 21 {
        0 => &mut leg.other_ankle,
        1 => &mut leg.other_ankle_speed,
        2 => &mut leg.load,
        3 => &mut leg.other_load,
        4 => &mut leg.hip,
        5 => &mut leg.knee,
        6 => &mut leg.ankle,
        7 => &mut leg.toes,
        8 => &mut leg.hip_rate,
        9 => &mut leg.knee_rate,
        muscle => &mut leg.force[muscle - 10],
    })
}

#[test]
fn it_does_what_python_does() {
    for (name, file) in WALKS {
        let mut reflexes = reflexes(file, Side::Right);
        let rows = recording(name);
        assert!(rows.len() >= 70, "{name}");
        let mut worst: f64 = 0.0;
        for (at, (senses, expected)) in rows.iter().enumerate() {
            let drive = reflexes.step(senses, &no_aim());
            let error = apart(&drive, expected);
            assert!(
                error < 1e-9,
                "{name}, row {at}: {error}\n{drive:?}\n{expected:?}"
            );
            worst = worst.max(error);
            for side in Side::BOTH {
                assert_eq!(reflexes.swinging(side), senses.legs[side].load <= 0.1);
            }
        }
        println!("{name}: {} rows, at most {worst:e} apart", rows.len());
    }
}

/// The recordings all begin with the right leg in the air. In a mirror, it is the left one. While both are in the air, MyoAssist asks the right
/// one first, which is not the same in a mirror.
#[test]
fn a_mirrored_person_walks_the_same() {
    for (name, file) in WALKS {
        let mut reflexes = reflexes(file, Side::Left);
        for (senses, expected) in recording(name) {
            let mirrored = Senses {
                legs: swapped(&senses.legs),
                ..senses
            };
            let drive = reflexes.step(&mirrored, &no_aim());
            let flies = Side::BOTH.iter().all(|&side| reflexes.swinging(side));
            assert!(flies || apart(&swapped(&drive), &expected) < 1e-9, "{name}");
        }
    }
}

/// Late in the swing, with the leg a little behind its target.
fn swinging() -> (Reflexes, Senses) {
    let mut reflexes = reflexes(WALKS[1].1, Side::Right);
    let mut senses = recording("level")[0].0;
    senses.legs.right.knee = 1.0;
    reflexes.step(&senses, &no_aim());
    assert!(reflexes.swinging(Side::Right));
    (reflexes, senses)
}

#[test]
fn aim_moves_the_leg() {
    let hip = |leg| {
        let (mut reflexes, mut senses) = swinging();
        senses.legs.right.hip_rate = 0.0;
        senses.legs.right.knee_rate = 0.0;
        let mut aim = no_aim();
        aim.right.leg = leg;
        let right = reflexes.step(&senses, &aim).right;
        (right[Muscle::Hfl as usize], right[Muscle::Glu as usize])
    };
    // Put the leg exactly on its target: then only the aim is left.
    let gains = Gains::from_numbers(&numbers(WALKS[1].1));
    let (_, senses) = swinging();
    let leg = senses.legs.right;
    let target = gains.leg
        - gains.leg_by_distance * (senses.pelvis - leg.other_ankle)
        - gains.leg_by_speed * (senses.pelvis_speed - leg.other_ankle_speed)
        - senses.lean;
    let to_target = leg.hip - 0.5 * leg.knee - target;
    let hips = |more: f64| hip(to_target + more);
    let (still, forward, back) = (hips(0.0), hips(-0.1), hips(0.1));
    assert!(
        forward.0 > still.0 + 0.05 && forward.1 <= still.1 + 1e-12,
        "{forward:?} {still:?}"
    );
    assert!(
        back.1 > still.1 + 0.01 && back.0 <= still.0 + 1e-12,
        "{back:?} {still:?}"
    );
}

#[test]
fn aim_bends_the_knee_and_lifts_the_toes() {
    let mut senses = recording("level")[0].0;
    let gains = Gains::from_numbers(&numbers(WALKS[1].1));
    // The leg swings forward with a knee just bent enough.
    senses.legs.right.knee = gains.knee_swing - 0.01;
    senses.legs.right.hip_rate = -1.0;
    senses.legs.right.knee_rate = 0.0;
    senses.legs.right.ankle = gains.ankle + 0.1;
    let right = |aim| {
        reflexes(WALKS[1].1, Side::Right)
            .step(
                &senses,
                &PerSide {
                    right: aim,
                    left: Aim::default(),
                },
            )
            .right
    };
    let bends = |knee| {
        right(Aim {
            knee,
            ..Aim::default()
        })[Muscle::Bfsh as usize]
    };
    assert!(bends(0.0) <= 0.01 && bends(0.1) <= 0.01);
    assert!((bends(-0.1) - (0.01 + gains.bfsh_leg_rate).min(1.0)).abs() < 1e-9);
    let lifts = |ankle| {
        right(Aim {
            ankle,
            ..Aim::default()
        })[Muscle::Ta as usize]
    };
    for ankle in [-0.05, 0.0, 0.05] {
        assert!((lifts(ankle) - 0.01 - gains.ta_ankle * (0.1 - ankle)).abs() < 1e-9);
    }
}

#[test]
fn aim_of_one_leg_leaves_the_calf_of_the_other_alone() {
    let mut plain = reflexes(WALKS[1].1, Side::Right);
    let mut aimed = plain.clone();
    let mut aim = no_aim();
    aim.right.ankle = -0.2;
    for (senses, _) in recording("level") {
        let (one, other) = (plain.step(&senses, &no_aim()), aimed.step(&senses, &aim));
        assert_eq!(one.left, other.left);
        assert!(other.right[Muscle::Ta as usize] >= one.right[Muscle::Ta as usize]);
    }
}

#[test]
fn what_is_no_number_changes_nothing() {
    let rows = recording("level");
    let mut plain = reflexes(WALKS[1].1, Side::Right);
    let mut poisoned = plain.clone();
    let first = poisoned.step(
        &Senses {
            lean: f64::NAN,
            ..rows[0].0
        },
        &no_aim(),
    );
    assert_eq!(first, PerSide::new(|_| [0.01; 11]));
    for (at, (senses, _)) in rows.iter().enumerate() {
        let drive = plain.step(senses, &no_aim());
        assert_eq!(poisoned.step(senses, &no_aim()), drive);
        // What comes next, but with one number broken. All of them have their turn, at many moments of the step.
        let next = rows[(at + 1) % rows.len()].0;
        for wrong in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut count = 0;
            loop {
                let mut broken = next;
                let Some(number) = sense(&mut broken, count) else {
                    break;
                };
                *number = wrong;
                assert_eq!(poisoned.step(&broken, &no_aim()), drive, "sense {count}");
                count += 1;
            }
            assert_eq!(count, 46);
            for side in Side::BOTH {
                for aim in [
                    Aim {
                        leg: wrong,
                        ..Aim::default()
                    },
                    Aim {
                        knee: wrong,
                        ..Aim::default()
                    },
                    Aim {
                        ankle: wrong,
                        ..Aim::default()
                    },
                ] {
                    let mut aims = no_aim();
                    aims[side] = aim;
                    assert_eq!(poisoned.step(&next, &aims), drive);
                }
            }
        }
    }
}

/// Whatever the gains are, the muscles get numbers from 0.01 to 1, and good gains help again.
#[test]
fn gains_that_are_no_numbers_do_not_get_through() {
    let good = numbers(WALKS[1].1);
    let rows = recording("level");
    for at in 0..51 {
        for wrong in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e308, -1e308] {
            let mut bad = good;
            bad[at] = wrong;
            let mut reflexes = reflexes(WALKS[1].1, Side::Right);
            let gains = *reflexes.gains();
            for (row, (senses, _)) in rows.iter().enumerate() {
                *reflexes.gains_mut() = if (20..100).contains(&row) {
                    PerSide::new(|_| Gains::from_numbers(&bad))
                } else {
                    gains
                };
                let drive = reflexes.step(senses, &no_aim());
                for side in Side::BOTH {
                    assert!(
                        drive[side].iter().all(|x| (0.01..=1.0).contains(x)),
                        "gain {at}, {wrong}: {drive:?}"
                    );
                }
            }
            // The memory is as short as a step, so it is back to normal.
            let (senses, expected) = rows.last().unwrap();
            assert!(
                apart(&reflexes.step(senses, &no_aim()), expected) < 1e-9,
                "gain {at}, {wrong}"
            );
        }
    }
}

/// A mistake in one number must not hide behind the others.
#[test]
fn each_gain_matters_except_one() {
    let mut idle = Vec::new();
    for at in 0..51 {
        let mut most: f64 = 0.0;
        for (name, file) in WALKS {
            let mut numbers = numbers(file);
            // As tuned, the biceps would only help hamstrings that are excited by more than 1.
            numbers[45] = 0.2;
            let make = |numbers: &[f64; 51]| {
                Reflexes::new(PerSide::new(|_| Gains::from_numbers(numbers)), Side::Right)
            };
            let mut plain = make(&numbers);
            numbers[at] += 0.3;
            let mut changed = make(&numbers);
            for (row, (mut senses, _)) in (0_u32..).zip(recording(name)) {
                // In the recordings, the trunk never says how fast it leans, and the leg never swings too far.
                senses.lean_rate = (0.3 * f64::from(row)).sin();
                for side in Side::BOTH {
                    senses.legs[side].hip += 1.6 * (0.11 * f64::from(row)).sin();
                }
                let (one, other) = (
                    plain.step(&senses, &no_aim()),
                    changed.step(&senses, &no_aim()),
                );
                most = most.max(apart(&one, &other));
            }
        }
        if most < 1e-6 {
            idle.push(at);
        }
    }
    assert_eq!(idle, [39]);
}

/// The recordings never come to these answers, so here they are by hand. All other gains are 0.
#[test]
fn what_the_recordings_do_not_show() {
    let drive = |ones: &[usize], senses: &Senses| {
        let mut numbers = [0.0; 51];
        for &at in ones {
            numbers[at] = 1.0;
        }
        let gains = Gains::from_numbers(&numbers);
        let mut reflexes = Reflexes::new(PerSide::new(|_| gains), Side::Right);
        reflexes.step(senses, &no_aim());
        reflexes.step(senses, &no_aim())
    };
    let is = |drive: [f64; 11], muscle: Muscle, expected: f64| {
        let excited = drive[muscle as usize];
        assert!(
            (excited - expected).abs() < 1e-12,
            "{muscle:?}: {excited}, not {expected}"
        );
    };
    let mut senses = Senses::default();
    senses.legs.left.load = 0.8;
    // The trunk falls back, then forward.
    senses.lean_rate = -0.5;
    is(
        drive(&[21], &senses).left,
        Muscle::Hfl,
        0.01 + 0.8 * 0.3 * 0.5,
    );
    is(drive(&[23], &senses).left, Muscle::Glu, 0.01);
    senses.lean_rate = 0.5;
    is(drive(&[21], &senses).left, Muscle::Hfl, 0.01);
    is(
        drive(&[23], &senses).left,
        Muscle::Glu,
        0.01 + 0.8 * 0.1 * 0.5,
    );
    // The leg should land at 55°, and is 0.8 rad beyond.
    senses.legs.right.knee = 1.0;
    senses.legs.right.hip = 55_f64.to_radians() - 0.8 + 0.5;
    let right = drive(&[43, 44, 45, 46, 47], &senses).right;
    is(right, Muscle::Ham, 0.01 + 0.8);
    is(right, Muscle::Bfsh, 0.01 + 3.0 * (0.8 - 0.65));
    is(right, Muscle::Gas, 0.01 + 2.0 * (0.8 - 0.65));
    // The knee should land at 160°, so the hip at 55° + 80°.
    senses.legs.right.hip = 135_f64.to_radians() + 0.5;
    is(drive(&[48], &senses).right, Muscle::Hfl, 0.01 + 0.4 * 0.5);
}

/// Once the leg has moved back, it gets ready to land, and that does not stop if it moves forward again.
#[test]
fn it_lands_after_it_moved_back() {
    let mut numbers = [0.0; 51];
    numbers[48] = 1.0;
    let gains = Gains::from_numbers(&numbers);
    let mut reflexes = Reflexes::new(PerSide::new(|_| gains), Side::Right);
    let mut senses = Senses::default();
    senses.legs.left.load = 1.0;
    senses.legs.right.knee = 1.0;
    senses.legs.right.hip = 135_f64.to_radians() + 0.5;
    let excited = [-1.0, -1.0, 0.1, -1.0].map(|rate| {
        senses.legs.right.hip_rate = rate;
        reflexes.step(&senses, &no_aim()).right[Muscle::Hfl as usize]
    });
    for (excited, expected) in excited.iter().zip([0.01, 0.01, 0.21, 0.21]) {
        assert!((excited - expected).abs() < 1e-12, "{excited}");
    }
}

/// A broken gain of one muscle must not look like a muscle that rests.
#[test]
fn a_gain_that_is_no_number_keeps_the_last_drive() {
    let rows = recording("level");
    let mut reflexes = reflexes(WALKS[1].1, Side::Right);
    let last = reflexes.step(&rows[0].0, &no_aim());
    reflexes.gains_mut().left.sol_force = f64::NAN;
    assert_eq!(reflexes.step(&rows[1].0, &no_aim()), last);
}

#[test]
fn gains_can_change_while_walking() {
    let rows = recording("level");
    let mut reflexes = reflexes(WALKS[1].1, Side::Right);
    let sol = Muscle::Sol as usize;
    let mut changed = 0;
    for (at, (senses, expected)) in rows.iter().enumerate() {
        if at == 100 {
            reflexes.gains_mut().left.sol_force *= 0.5;
        }
        let drive = reflexes.step(senses, &no_aim());
        assert!((drive.right[sol] - expected.right[sol]).abs() < 1e-9);
        // The calf answers to its own force, so half of the gain is half of the answer.
        if at >= 100 && expected.left[sol] > 0.02 && expected.left[sol] < 1.0 {
            assert!((drive.left[sol] - 0.01 - 0.5 * (expected.left[sol] - 0.01)).abs() < 1e-9);
            changed += 1;
        }
    }
    assert!(changed > 10);
}
