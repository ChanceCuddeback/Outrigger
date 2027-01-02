//! An insole whose truth is known: a foot that rolls from heel to toes under a known weight.

use outrigger::calf::{Calf, Felt};
use recordings::made_up::Dice;
use trimline::skeg::{Controller, Elapsed};

/// In s. A cheap chip reads 12 cells so fast.
const DT: f32 = 0.005;
const G: f64 = 9.81;
const KG: f32 = 78.0;
/// The middle of four rows of cells, in m in front of the ankle.
const PLACES: [f32; 4] = [-0.04, 0.025, 0.09, 0.155];
/// A stride takes so many s, and the foot is on the floor for this share of it.
const STRIDE: f64 = 1.1;
const DOWN: f64 = 0.62;

/// The share of the weight on a foot, and where it pushes in m in front of the ankle.
fn floor(phase: f64) -> (f64, f64) {
    let phase = phase.rem_euclid(1.0);
    // Both feet carry the weight together, so one takes over what the other gives up.
    let over = DOWN - 0.5;
    let share = if phase < over {
        phase / over
    } else if phase < 0.5 {
        1.0
    } else if phase < DOWN {
        (DOWN - phase) / over
    } else {
        0.0
    };
    (share, -0.04 + 0.195 * (phase / DOWN).min(1.0))
}

/// People bob up and down with each step. So much harder or less hard the floor pushes than their weight, as a share, where `most` is the largest.
fn bobs(phase: f64, most: f64) -> f64 {
    // The floor pushes hardest while the weight goes over from one foot to the other.
    most * (2.0 * std::f64::consts::TAU * (phase - (DOWN - 0.5) / 2.0)).cos()
}

/// What the rows read. Each force goes to the two rows around it, and `gains` says how much each of them makes of it.
fn read(phase: f64, gains: [f64; 4], most: f64, dice: &mut Dice) -> [f32; 4] {
    let (share, place) = floor(phase);
    let force = share * f64::from(KG) * G * (1.0 + bobs(phase, most));
    let at = ((place - f64::from(PLACES[0])) / 0.065).clamp(0.0, 2.999);
    std::array::from_fn(|i| {
        let near = (1.0 - (at - i as f64).abs()).max(0.0);
        (gains[i] * force * near + 0.3 * dice.even()).max(0.0) as f32
    })
}

/// The calf of a foot with that on it, in N·m.
fn calf(phase: f64, most: f64) -> f64 {
    let (share, place) = floor(phase);
    (1.0 + bobs(phase, most)) * share * place * f64::from(KG) * G
}

/// Both legs walk, with insoles that know nothing. `spoils` may change what the first one reads. Gives what both say at each moment, and the phase of the first.
fn walk(
    gains: [[f64; 4]; 2],
    seconds: f32,
    spoils: impl FnMut(f32, &mut [f32; 4]),
) -> Vec<([Option<Felt>; 2], f64)> {
    walk_with(&mut [Calf::new(PLACES, KG); 2], gains, 0.0, seconds, spoils)
}

/// The same with these insoles, and somebody who bobs so much.
fn walk_with(
    calves: &mut [Calf<4>; 2],
    gains: [[f64; 4]; 2],
    most: f64,
    seconds: f32,
    mut spoils: impl FnMut(f32, &mut [f32; 4]),
) -> Vec<([Option<Felt>; 2], f64)> {
    let mut dice = Dice(5);
    let mut forces = [None; 2];
    (0..(seconds / DT) as usize)
        .map(|i| {
            let time = i as f32 * DT;
            let phase = f64::from(time) / STRIDE;
            let mut rows = [0, 1].map(|k| read(phase + 0.5 * k as f64, gains[k], most, &mut dice));
            spoils(time, &mut rows[0]);
            let felt = [0, 1].map(|k| {
                calves[k].hear(forces[1 - k]);
                calves[k].step(&rows[k], Elapsed::seconds(DT))
            });
            forces = felt.map(|felt| felt.and_then(|felt| felt.force));
            (felt, phase)
        })
        .collect()
}

/// How far off the calf is, in N·m, as a root mean square, and how sure the estimate is on average, between two times.
fn judge(walk: &[([Option<Felt>; 2], f64)], from: f32, to: f32) -> (f64, f64) {
    judge_foot(walk, 0, 0.0, from, to)
}

/// The same for one foot of somebody who bobs so much.
fn judge_foot(
    walk: &[([Option<Felt>; 2], f64)],
    foot: usize,
    most: f64,
    from: f32,
    to: f32,
) -> (f64, f64) {
    let part = &walk[(from / DT) as usize..(to / DT) as usize];
    let felt = part
        .iter()
        .map(|(felt, phase)| (felt[foot].unwrap(), phase + 0.5 * foot as f64));
    let count = part.len() as f64;
    let off = felt
        .clone()
        .map(|(felt, phase)| (f64::from(felt.calf) - calf(phase, most)).powi(2))
        .sum::<f64>();
    let sure = felt.map(|(felt, _)| f64::from(felt.sure)).sum::<f64>();
    ((off / count).sqrt(), sure / count)
}

/// The cells only feel a part of the force, and each row another one.
const GAINS: [[f64; 4]; 2] = [[0.22, 0.10, 0.17, 0.25], [0.18, 0.13, 0.24, 0.15]];

#[test]
fn finds_its_scales_and_then_the_torque_of_the_calf() {
    let walk = walk(GAINS, 40.0, |_, _| {});
    let (off, sure) = judge(&walk, 25.0, 40.0);
    // The calf holds up to 85 N·m here.
    println!("{off:.1} N·m, {sure:.2}");
    assert!(off < 5.0, "{off}");
    assert!(sure > 0.9, "{sure}");
}

#[test]
fn says_nothing_sure_before_it_knows_its_scales() {
    let walk = walk(GAINS, 2.0, |_, _| {});
    assert!(walk.iter().all(|(felt, _)| felt[0].unwrap().sure < 0.01));
}

#[test]
fn notices_dead_and_stuck_cells() {
    type Fault = (&'static str, fn(&mut [f32; 4]));
    let faults: [Fault; 4] = [
        ("no row at the ball", |rows| rows[2] = 0.0),
        ("the ball reads double", |rows| rows[2] *= 2.0),
        ("nothing at all", |rows| *rows = [0.0; 4]),
        ("everything stuck", |rows| *rows = [60.0; 4]),
    ];
    for (name, fault) in faults {
        let walk = walk(GAINS, 60.0, |time, rows| {
            if time > 30.0 {
                fault(rows);
            }
        });
        // It is sure until then. After that, it may only be sure if it is right.
        let (before, after) = (judge(&walk, 20.0, 30.0), judge(&walk, 33.0, 36.0));
        // Later, it may have learned new scales.
        let later = judge(&walk, 50.0, 60.0);
        println!("{name}: {before:.2?} {after:.2?} {later:.2?}");
        assert!(before.1 > 0.9, "{name}: {before:?}");
        assert!(after.1 * after.0 < 10.0, "{name}: {after:?}");
        assert!(later.1 * later.0 < 5.0, "{name}: {later:?}");
    }
}

#[test]
fn lets_go_at_once_if_a_reading_makes_no_sense() {
    for nonsense in [f32::NAN, f32::INFINITY, -50.0] {
        let walk = walk(GAINS, 40.0, |time, rows| {
            if (30.0..30.5).contains(&time) {
                rows[1] = nonsense;
            }
        });
        for (felt, _) in &walk[(30.0 / DT) as usize + 1..(30.5 / DT) as usize] {
            assert!(felt[0].is_none_or(|felt| felt.sure == 0.0), "{felt:?}");
        }
        // Nothing of that stays.
        let (off, sure) = judge(&walk, 35.0, 40.0);
        assert!(off < 5.0 && sure > 0.9, "{off} {sure}");
    }
}

#[test]
fn is_not_sure_without_the_other_device() {
    let mut calf_meter = Calf::new(PLACES, KG);
    let mut dice = Dice(5);
    let mut last = None;
    for i in 0..8000 {
        let phase = f64::from(i as f32 * DT) / STRIDE;
        last = calf_meter.step(&read(phase, GAINS[0], 0.0, &mut dice), Elapsed::seconds(DT));
    }
    assert!(last.unwrap().sure < 0.01, "{last:?}");
}

#[test]
fn settings_without_sense_are_never_sure() {
    for (places, kg) in [
        ([f32::NAN; 4], KG),
        (PLACES, f32::NAN),
        (PLACES, 0.0),
        (PLACES, -5.0),
    ] {
        let mut calf_meter = Calf::new(places, kg);
        let mut dice = Dice(5);
        for i in 0..4000 {
            let phase = f64::from(i as f32 * DT) / STRIDE;
            calf_meter.hear(Some(floor(phase + 0.5).0 as f32));
            let felt =
                calf_meter.step(&read(phase, GAINS[0], 0.0, &mut dice), Elapsed::seconds(DT));
            assert!(
                felt.is_none_or(|felt| felt.sure == 0.0 && felt.calf.is_finite()),
                "{felt:?}"
            );
        }
    }
}

#[test]
fn remembers_its_scales_but_has_to_prove_them() {
    let mut calves = [Calf::new(PLACES, KG); 2];
    walk_with(&mut calves, GAINS, 0.0, 40.0, |_, _| {});
    let known = calves.map(|calf| calf.scales().unwrap());
    let again = || known.map(|scales| Calf::new(PLACES, KG).knowing(scales));
    // The same insoles the next day.
    let walk = walk_with(&mut again(), GAINS, 0.0, 20.0, |_, _| {});
    assert!(
        walk[..100]
            .iter()
            .all(|(felt, _)| felt[0].unwrap().sure < 0.5)
    );
    let (off, sure) = judge(&walk, 4.0, 8.0);
    println!("{off:.1} N·m, {sure:.2}");
    assert!(off < 5.0 && sure > 0.8, "{off} {sure}");
    // New insoles, that read half as much. It must not believe the old scales.
    let others = GAINS.map(|gains| gains.map(|gain| 0.5 * gain));
    let walk = walk_with(&mut again(), others, 0.0, 60.0, |_, _| {});
    for from in 0..28 {
        let (off, sure) = judge(&walk, 2.0 * from as f32, 2.0 * from as f32 + 2.0);
        assert!(off * sure < 10.0, "{off} {sure} at {from}");
    }
    let (off, sure) = judge(&walk, 50.0, 60.0);
    assert!(off < 6.0 && sure > 0.9, "{off} {sure}");
    // Nonsense is the same as nothing.
    for nonsense in [[f32::NAN; 4], [0.0; 4], [1.0, 1.0, -1.0, 1.0]] {
        assert_eq!(Calf::new(PLACES, KG).knowing(nonsense).scales(), None);
    }
}

#[test]
fn bobbing_is_no_fault_and_a_fault_belongs_to_one_foot() {
    // At a brisk pace, the force goes up and down by about a quarter of the weight. The second one is more than anybody does while walking.
    for most in [0.25, 0.45] {
        let mut calves = [Calf::new(PLACES, KG); 2];
        let walk = walk_with(&mut calves, GAINS, most, 60.0, |time, rows| {
            if time > 30.0 {
                rows[2] = 0.0;
            }
        });
        for foot in [0, 1] {
            let (off, sure) = judge_foot(&walk, foot, most, 20.0, 30.0);
            println!("{most} foot {foot}: {off:.1} N·m, {sure:.2}");
            assert!(off < 15.0, "{off} {foot} {most}");
            assert!(most > 0.3 || sure > 0.9, "{sure} {foot} {most}");
        }
        // Only the first insole is broken.
        let [broken, fine] = [0, 1].map(|foot| judge_foot(&walk, foot, most, 35.0, 60.0));
        println!("{most} broken: {broken:.2?}, fine: {fine:.2?}");
        assert!(broken.1 < 0.25, "{broken:?} {most}");
        // The other one gets compared with it, so it may be less sure, but not by much.
        assert!(fine.0 < 15.0, "{fine:?} {most}");
        assert!(most > 0.3 || fine.1 > 0.5, "{fine:?} {most}");
    }
}

#[test]
fn two_insoles_that_come_off_are_noticed_within_seconds() {
    let mut calves = [Calf::new(PLACES, KG); 2];
    walk_with(&mut calves, GAINS, 0.0, 30.0, |_, _| {});
    let mut sure = [1.0; 2];
    for i in 0..(3.0 / DT) as usize {
        sure = [0, 1].map(|foot| {
            calves[foot].hear(Some(0.0));
            let felt = calves[foot].step(&[0.0; 4], Elapsed::seconds(DT)).unwrap();
            assert!(felt.calf.abs() < 1e-3, "{felt:?} at {i}");
            felt.sure
        });
    }
    assert!(sure.iter().all(|sure| *sure < 0.05), "{sure:?}");
}

#[test]
fn hard_landings_do_not_turn_a_scale_around() {
    // The row below the arch only gets a little. A filter that is free may use it to explain why somebody bobs, and give it a negative scale.
    let gains = [[0.22, 0.02, 0.17, 0.25], [0.18, 0.03, 0.24, 0.15]];
    for most in [0.0, 0.3] {
        let mut calves = [Calf::new(PLACES, KG); 2];
        let mut dice = Dice(9);
        let walk = walk_with(&mut calves, gains, most, 60.0, |time, rows| {
            // The heel lands with some times the weight, for a moment.
            let landed = (f64::from(time) / STRIDE).rem_euclid(1.0) * STRIDE;
            if landed < 0.03 {
                rows[0] = 0.22 * KG * 9.81 * (2.5 + 1.5 * dice.even() as f32);
            }
        });
        for calf in &calves {
            let scales = calf.scales().unwrap();
            println!("{most}: {scales:.5?}");
            let middle = scales.iter().sum::<f32>() / 4.0;
            assert!(
                scales.iter().all(|scale| *scale > 0.3 * middle),
                "{scales:?}"
            );
        }
        let (off, sure) = judge_foot(&walk, 1, most, 30.0, 60.0);
        println!("{off:.1} N·m, {sure:.2}");
        assert!(off < 12.0 && sure > 0.4, "{off} {sure}");
    }
}

#[test]
fn a_first_reading_without_any_time_does_no_harm() {
    // The first reading of a chip has no reading before it, so no time has passed.
    let mut calf = Calf::new([-0.04, 0.02, 0.08, 0.14], 75.0);
    calf.hear(Some(0.5));
    let mut last = None;
    for i in 0..1000 {
        let seconds = if i == 0 { 0.0 } else { 0.01 };
        last = calf.step(&[1.0; 4], Elapsed::seconds(seconds));
    }
    // Both feet carry the same all the time.
    let force = last.unwrap().force.expect("it had 10 s to find its scale");
    assert!((force - 0.5).abs() < 0.01, "{force}");
}
