//! The controller that changes how heavy and how springy the leg feels.

use outrigger::{
    ankle::Ankle,
    assist::Law,
    shaping::{SPRINGS, Shaping, TERMS, leaks, terms},
    steps::{Gait, Phase},
};
use recordings::made_up::Dice;

fn dot(a: &[f32], b: &[f32]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(a, b)| f64::from(*a) * f64::from(*b))
        .sum()
}

/// Random numbers for the terms that have an energy, so not for the last three.
fn some(dice: &mut Dice) -> [f32; TERMS] {
    core::array::from_fn(|i| {
        if i < TERMS - 3 {
            dice.even() as f32
        } else {
            0.0
        }
    })
}

/// Goes once around a closed path of ankle and shank. Gives the work of the torque, and what leaked in through the shank.
fn around(numbers: &[f32; TERMS]) -> (f64, f64) {
    let at = |i: u32| {
        let turn = f64::from(i) / 20_000.0 * std::f64::consts::TAU;
        (
            0.4 * turn.sin() + 0.1,
            0.5 * (turn + 1.0).sin() - 0.2 * (2.0 * turn).cos(),
        )
    };
    (0..20_000).fold((0.0, 0.0), |(work, leak), i| {
        let ((ankle, shank), (ankle_next, shank_next)) = (at(i), at(i + 1));
        let middle = (
            f64::midpoint(ankle, ankle_next) as f32,
            f64::midpoint(shank, shank_next) as f32,
        );
        (
            work + dot(numbers, &terms(middle.0, middle.1, 0.0)) * (ankle_next - ankle),
            leak + dot(numbers, &leaks(middle.0, middle.1)) * (shank_next - shank),
        )
    })
}

#[test]
fn a_spring_at_the_ankle_gives_back_what_it_took() {
    let mut dice = Dice(1);
    for _ in 0..5 {
        let mut numbers = some(&mut dice);
        numbers[SPRINGS..].fill(0.0);
        let (work, leak) = around(&numbers);
        assert!(work.abs() < 1e-4 && leak == 0.0, "{work} J");
    }
}

#[test]
fn all_other_energy_comes_through_the_shank() {
    // Torque and leak are the two slopes of one energy. So around a closed path, both together do no work.
    let mut dice = Dice(2);
    for _ in 0..20 {
        let numbers = some(&mut dice);
        let (work, leak) = around(&numbers);
        assert!((work + leak).abs() < 1e-3, "{work} J and {leak} J");
    }
    // And that is not because both are 0.
    let (work, _) = around(&some(&mut dice));
    assert!(work.abs() > 0.01, "{work} J");
}

fn at(phase: Phase, since_strike: Option<f32>) -> (Gait, Ankle) {
    let ankle = Ankle {
        angle: 0.2,
        rate: 0.0,
        shank_tilt: -0.3,
        turning: [0.0, -1.5],
    };
    (
        Gait {
            phase,
            since_strike,
            stance: None,
        },
        ankle,
    )
}

#[test]
fn uses_the_numbers_of_the_phase_and_the_right_signs() {
    let mut law = Shaping {
        stance: [0.0; TERMS],
        swing: [0.0; TERMS],
        scale: 10.0,
    };
    // A spring that pushes the toes down if the toes are up, and a constant pull in the air.
    law.stance[0] = -1.0;
    law.swing[SPRINGS] = -0.1;
    for phase in [Phase::HeelStrike, Phase::Flat, Phase::HeelOff] {
        let (gait, ankle) = at(phase, Some(0.3));
        assert!((law.torque(&gait, &ankle) - 2.0).abs() < 1e-5);
    }
    let (gait, ankle) = at(Phase::Swing, Some(0.8));
    assert!((law.torque(&gait, &ankle) + 1.0).abs() < 1e-5);
    // The shank angle is the second one, and leans forward here.
    law.stance = [0.0; TERMS];
    law.stance[SPRINGS + 1] = 1.0;
    let (gait, ankle) = at(Phase::Flat, Some(0.3));
    assert!((law.torque(&gait, &ankle) - 3.0).abs() < 1e-5);
    // The last terms go with how fast the shank turns.
    law.stance = [0.0; TERMS];
    law.stance[TERMS - 3] = 1.0;
    assert!((law.torque(&gait, &ankle) - 10.0 * 0.3 * 1.5).abs() < 1e-5);
}

#[test]
fn does_nothing_unless_somebody_walks() {
    let law = Shaping {
        stance: [1.0; TERMS],
        swing: [1.0; TERMS],
        scale: 1.0,
    };
    let (gait, ankle) = at(Phase::Unknown, Some(0.3));
    assert_eq!(law.torque(&gait, &ankle), 0.0);
    let (gait, ankle) = at(Phase::Flat, None);
    assert_eq!(law.torque(&gait, &ankle), 0.0);
}
