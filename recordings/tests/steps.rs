//! Finding steps in the readings of two gyroscopes.

use outrigger::steps::{Gait, Phase, Steps};
use recordings::{
    made_up::{Dice, TOE_OFF, Walker},
    score::{compare, run, run_feeling},
};
use trimline::{
    nalgebra::Vector3,
    skeg::{Controller, Elapsed},
};

const HZ: f64 = 200.0;

/// Rates of foot and shank over `seconds`, with the noise of a cheap sensor.
fn walk(walker: Walker, seconds: f64) -> Vec<(f64, [f32; 2])> {
    let mut dice = Dice(7);
    (0..(seconds * HZ) as u32)
        .map(|i| {
            let time = f64::from(i) / HZ;
            let leg = walker.leg(time);
            (
                time,
                [leg.foot_rate, leg.shank_rate].map(|rate| (rate + 0.02 * dice.noise()) as f32),
            )
        })
        .collect()
}

fn strikes(walker: Walker, seconds: f64) -> Vec<f64> {
    // Without the first one, because nothing came before it.
    let count = ((seconds - 0.1) / walker.stride) as u32;
    (1..=count).map(|i| f64::from(i) * walker.stride).collect()
}

const WALKERS: [Walker; 4] = [
    Walker {
        stride: 0.9,
        size: 1.2,
    },
    Walker {
        stride: 1.1,
        size: 1.0,
    },
    Walker {
        stride: 1.4,
        size: 0.7,
    },
    Walker {
        stride: 1.9,
        size: 0.5,
    },
];

#[test]
fn finds_every_step_at_every_speed() {
    for walker in WALKERS {
        let found = run(&mut Steps::new(), walk(walker, 60.0));
        let lab = strikes(walker, 60.0);
        let timing = compare(&lab, &found.strikes, 0.1);
        assert_eq!((timing.found, timing.made_up), (lab.len(), 0), "{walker:?}");
        // Who takes twice as long for a step also takes longer to lower the foot.
        assert!(
            timing.mean_error <= 0.04 && timing.late <= 0.05,
            "{walker:?} {timing:?}"
        );

        let lab: Vec<_> = lab
            .iter()
            .map(|t| t + (TOE_OFF - 1.0) * walker.stride)
            .collect();
        let timing = compare(&lab, &found.toe_offs, 0.1);
        assert_eq!(
            (timing.found, timing.made_up),
            (lab.len(), 0),
            "toe-off {walker:?} {timing:?}"
        );
    }
}

#[test]
fn goes_through_the_phases_in_order() {
    let mut steps = Steps::new();
    let mut seen = vec![];
    let mut last = 0.0;
    for (time, rates) in walk(WALKERS[1], 10.0) {
        let phase = steps
            .step(&rates, Elapsed::seconds((time - last) as f32))
            .unwrap()
            .phase;
        if seen.last() != Some(&phase) {
            seen.push(phase);
        }
        last = time;
    }
    let first = seen
        .iter()
        .position(|phase| *phase == Phase::HeelStrike)
        .unwrap();
    for phases in seen[first..].as_chunks::<4>().0 {
        assert_eq!(
            *phases,
            [Phase::HeelStrike, Phase::Flat, Phase::HeelOff, Phase::Swing]
        );
    }
    assert!(seen.len() > 30);
}

#[test]
fn stance_goes_from_0_to_1() {
    let walker = WALKERS[1];
    let mut steps = Steps::new();
    let mut last = 0.0;
    for (time, rates) in walk(walker, 20.0) {
        let gait = steps
            .step(&rates, Elapsed::seconds((time - last) as f32))
            .unwrap();
        last = time;
        let phase = (time / walker.stride).rem_euclid(1.0);
        if time > 4.0 * walker.stride && phase > 0.05 && phase < 0.55 {
            let stance = gait.stance.unwrap();
            assert!(
                (f64::from(stance) - phase / TOE_OFF).abs() < 0.1,
                "{stance} at {phase}"
            );
        }
        if gait.phase == Phase::Swing {
            assert_eq!(gait.stance, None);
        }
    }
}

#[test]
fn follows_somebody_who_slows_down_and_speeds_up() {
    // Strides of 10 different walkers, one after the other, from brisk to slow and back.
    let (mut readings, mut lab, mut start) = (vec![], vec![], 0.0);
    for i in 0..60 {
        let slow = (f64::from(i) / 60.0 * std::f64::consts::PI).sin();
        let walker = Walker {
            stride: 1.0 + 0.9 * slow,
            size: 1.1 - 0.6 * slow,
        };
        readings.extend(
            walk(walker, walker.stride)
                .into_iter()
                .map(|(t, rates)| (start + t, rates)),
        );
        lab.push(start);
        start += walker.stride;
    }
    let found = run(&mut Steps::new(), readings);
    let timing = compare(&lab[1..], &found.strikes, 0.1);
    assert_eq!((timing.found, timing.made_up), (59, 0), "{timing:?}");
}

#[test]
fn standing_makes_no_steps() {
    let mut dice = Dice(3);
    for sway in [0.0, 0.3] {
        let readings = (0..12_000).map(|i| {
            let time = f64::from(i) / HZ;
            let slow = sway * (time * 1.5).sin();
            (
                time,
                [0.1 * slow, slow].map(|rate| (rate + 0.05 * dice.noise()) as f32),
            )
        });
        let mut steps = Steps::new();
        let found = run(&mut steps, readings.collect::<Vec<_>>());
        assert!(
            found.strikes.is_empty() && found.toe_offs.is_empty(),
            "sway {sway}: {found:?}"
        );
        let gait = steps.step(&[0.0, 0.0], Elapsed::seconds(0.005)).unwrap();
        assert_eq!(
            (gait.phase, gait.since_strike, gait.stance),
            (Phase::Flat, None, None)
        );
    }
}

#[test]
fn a_gap_makes_no_step() {
    let walker = WALKERS[1];
    // 300 ms without readings, from the middle of the swing until after the strike, in every fifth stride.
    let mut readings = walk(walker, 30.0);
    for (time, rates) in &mut readings {
        let (stride, phase) = (
            (*time / walker.stride) as u32,
            (*time / walker.stride).fract(),
        );
        if stride % 5 == 4 && phase > 0.85 || stride % 5 == 0 && phase < 0.12 {
            *rates = [f32::NAN; 2];
        }
    }
    let lab: Vec<_> = (1..27)
        .filter(|i| i % 5 != 0)
        .map(|i| f64::from(i) * walker.stride)
        .collect();
    let timing = compare(&lab, &run(&mut Steps::new(), readings).strikes, 0.1);
    assert_eq!((timing.found, timing.made_up), (lab.len(), 0), "{timing:?}");
}

#[test]
fn bad_input_changes_nothing() {
    let mut steps = Steps::new();
    let readings = walk(WALKERS[1], 5.0);
    for (i, (_, rates)) in readings.iter().enumerate() {
        steps.step(rates, Elapsed::seconds(if i == 0 { 0.0 } else { 0.005 }));
    }
    let before = steps.state();
    for (rates, seconds) in [
        ([f32::NAN, 0.0], 0.005),
        ([0.0, f32::INFINITY], 0.005),
        ([0.0; 2], -1.0),
        ([0.0; 2], f32::NAN),
    ] {
        assert_eq!(steps.step(&rates, Elapsed::seconds(seconds)), None);
        assert_eq!(steps.state(), before);
    }
}

#[test]
fn saving_and_restoring_changes_nothing() {
    let readings = walk(WALKERS[2], 12.0);
    let tick = Elapsed::seconds(0.005);
    let mut steps = Steps::new();
    let mut other = Steps::new();
    for (i, (_, rates)) in readings.iter().enumerate() {
        if i % 37 == 0 {
            other = Steps::new();
            other.restore(steps.state());
        }
        let gait: Option<Gait> = steps.step(rates, tick);
        assert_eq!(gait, other.step(rates, tick));
    }
}

#[test]
fn says_when_the_strike_was_and_not_when_it_noticed() {
    let found = run(&mut Steps::new(), walk(WALKERS[2], 20.0));
    assert!(found.strikes.len() > 10);
    assert!(found.strikes.iter().all(|event| event.noticed > event.at));
}

#[test]
fn lifting_a_heel_while_standing_is_no_step() {
    // The heel goes up by 25° in half a second, and down again.
    let readings = (0..4000).map(|i| {
        let time = f64::from(i) / HZ;
        let up = (time * std::f64::consts::TAU).sin();
        (
            time,
            [if time < 1.0 { 0.0 } else { -0.95 * up as f32 }, 0.0],
        )
    });
    let found = run(&mut Steps::new(), readings.collect::<Vec<_>>());
    assert!(
        found.strikes.is_empty() && found.toe_offs.is_empty(),
        "{found:?}"
    );
}

/// What the accelerometer of a foot reads that only shakes when it lands, `strength` in m/s².
fn shaking(time: f64, walker: Walker, strength: f32) -> Vector3<f32> {
    let since = time.rem_euclid(walker.stride);
    let jolt = if since < 0.02 { strength } else { 0.0 };
    Vector3::new(0.0, jolt, 9.81)
}

#[test]
fn a_jolt_tells_when_the_foot_landed() {
    for walker in WALKERS {
        let readings = walk(walker, 60.0)
            .into_iter()
            .map(|(time, rates)| (time, rates, shaking(time, walker, 50.0)));
        let found = run_feeling(&mut Steps::new(), readings);
        let lab = strikes(walker, 60.0);
        let timing = compare(&lab, &found.strikes, 0.1);
        assert_eq!((timing.found, timing.made_up), (lab.len(), 0), "{walker:?}");
        // Better than the 40 ms without it, and it never says so before the foot is down.
        assert!(timing.mean_error < 0.015, "{walker:?} {timing:?}");
        assert!(timing.late >= 0.0, "{walker:?} {timing:?}");
    }
}

#[test]
fn without_jolts_it_goes_back_to_guessing() {
    // A soft sole, or an accelerometer that is broken.
    for accel in [Vector3::new(0.0, 0.0, 9.81), Vector3::repeat(f32::NAN)] {
        let walker = WALKERS[1];
        let readings = walk(walker, 60.0);
        let feeling = readings.iter().map(|(time, rates)| (*time, *rates, accel));
        let found = run_feeling(&mut Steps::new(), feeling).strikes;
        let guessed = run(&mut Steps::new(), readings).strikes;
        let lab = strikes(walker, 60.0);
        let timing = compare(&lab, &found, 0.1);
        assert_eq!((timing.found, timing.made_up), (lab.len(), 0), "{timing:?}");
        // After some steps, it is the same as without an accelerometer.
        assert_eq!(found[5..], guessed[5..]);
    }
}

#[test]
fn bumps_while_standing_are_no_steps() {
    let readings = (0..12_000).map(|i| {
        let accel = if i % 300 < 4 { 60.0 } else { 9.81 };
        (f64::from(i) / HZ, [0.0; 2], Vector3::new(0.0, 0.0, accel))
    });
    let found = run_feeling(&mut Steps::new(), readings);
    assert!(
        found.strikes.is_empty() && found.toe_offs.is_empty(),
        "{found:?}"
    );
}
