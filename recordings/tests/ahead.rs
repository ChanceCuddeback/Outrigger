//! Seeing a step up with a small lidar on the shank.

use outrigger::ahead::{Ahead, Look, step_up};
use recordings::made_up::Dice;

const LOOK: Look = Look {
    raise: 0.35,
    counts: [0.03, 0.08],
    keeps: 1.0,
    from: 0.2,
};
/// The lidar, forward and up from the ankle along the shank, in m.
const EYE: [f32; 2] = [0.07, 0.38];
const DT: f32 = 0.002;

/// Where a line from `eye` along `way` first meets a floor that is level at -8 cm, and beyond `edge` m higher by `rise`.
fn meets(eye: [f32; 2], way: f32, edge: f32, rise: f32, slope: f32) -> Option<[f32; 2]> {
    let floor = |x: f32| -0.08 + slope * x + if x > edge { rise } else { 0.0 };
    let (sin, cos) = way.sin_cos();
    (0..2000)
        .map(|k| {
            let far = 0.05 + k as f32 * 0.001;
            [eye[0] + far * cos, eye[1] + far * sin]
        })
        .find(|[x, z]| *z <= floor(*x))
}

/// What the lidar sees with the shank leaning back by `tilt`: 24 rows over 55°, 45° below straight ahead, and 6 columns.
fn picture(
    tilt: f32,
    edge: f32,
    rise: f32,
    slope: f32,
    noise: f32,
    dice: &mut Dice,
) -> Vec<[f32; 2]> {
    let turn = |[x, z]: [f32; 2], angle: f32| {
        let (sin, cos) = angle.sin_cos();
        [x * cos - z * sin, x * sin + z * cos]
    };
    let mut points = vec![];
    for row in 0..24 {
        let way = (-45.0 + 55.0 * ((row as f32 + 0.5) / 24.0 - 0.5)).to_radians();
        for _ in 0..6 {
            if let Some(hit) = meets(turn(EYE, tilt), way + tilt, edge, rise, slope) {
                let [x, z] = turn(hit, -tilt);
                let wrong = noise * dice.noise() as f32;
                points.push([x + wrong * way.cos(), z + wrong * way.sin()]);
            }
        }
    }
    points
}

#[test]
fn finds_the_height_of_a_step_from_any_tilt() {
    let mut dice = Dice(3);
    for tilt in [-0.3, -0.1, 0.0, 0.2] {
        for rise in [0.05, 0.10, 0.15] {
            let seen = step_up(&picture(tilt, 0.45, rise, 0.0, 0.008, &mut dice), tilt, 0.2);
            // Points on the front of the step make it look lower at times, but never much higher.
            assert!(
                seen < rise + 0.015 && seen > 0.75 * rise - 0.01,
                "{seen} for {rise} at {tilt}"
            );
        }
    }
}

#[test]
fn a_level_floor_and_a_slope_are_no_steps() {
    let mut dice = Dice(4);
    for slope in [0.0, 0.105, -0.105] {
        for k in 0..300 {
            let tilt = -0.4 + 0.002 * k as f32;
            let seen = step_up(&picture(tilt, 9.0, 0.0, slope, 0.008, &mut dice), tilt, 0.2);
            assert!(seen < LOOK.counts[0], "{seen} at {tilt} on {slope}");
        }
    }
    // Nor is the own knee, high above the floor with nothing between.
    let knee: Vec<_> = (0..60)
        .map(|k| 0.25 + 0.01 * k as f32)
        .map(|x| [x, if x > 0.5 { 0.4 } else { -0.08 }])
        .collect();
    assert_eq!(step_up(&knee, 0.0, 0.2), 0.0);
    // Nor is a step down.
    let seen = step_up(&picture(0.0, 0.4, -0.15, 0.0, 0.008, &mut dice), 0.0, 0.2);
    assert!(seen < LOOK.counts[0], "{seen}");
}

#[test]
fn uses_the_tilt_of_the_moment_when_the_light_came_back() {
    let mut dice = Dice(5);
    // The shank turns by 3 rad/s, as in the swing. A picture is 34 ms old, so 6° are between.
    let tilt = |n: i32| -0.3 + 3.0 * DT * n as f32;
    let mut seen = |old: usize| {
        let mut ahead = Ahead::new(LOOK);
        let mut most = 0.0_f32;
        for n in 0..150 {
            ahead.step(tilt(n), DT);
            if n > 40 && n % 16 == 0 {
                let points = picture(tilt(n - 17), 9.0, 0.0, 0.0, 0.0, &mut dice);
                ahead.see(&points, old);
                most = most.max(ahead.rise());
            }
        }
        most
    };
    assert!(seen(17) < 0.002);
    let wrong = seen(0);
    assert!(wrong > 0.004, "{wrong}");
}

#[test]
fn a_step_lifts_the_toes_softly_and_fades() {
    let (mut ahead, mut dice) = (Ahead::new(LOOK), Dice(6));
    let mut last = 0.0;
    for n in 0..1000 {
        ahead.step(0.0, DT);
        if n % 16 == 0 {
            ahead.see(&picture(0.0, 0.45, 0.15, 0.0, 0.008, &mut dice), 0);
        }
        // It cannot get there with one picture.
        assert!(n > 14 || ahead.rise() < 0.09);
        last = ahead.raise();
    }
    assert!((last - LOOK.raise).abs() < 1e-3);
    let before = ahead.rise();
    for _ in 0..500 {
        ahead.step(0.0, DT);
    }
    assert!((ahead.rise() / before - (-1.0_f32).exp()).abs() < 0.01);
}

#[test]
fn does_nothing_without_a_view() {
    let mut ahead = Ahead::new(LOOK);
    ahead.step(f32::NAN, DT);
    ahead.see(&[], 0);
    ahead.see(&[[f32::NAN, 0.0]; 50], 3);
    ahead.see(&[[0.3, f32::INFINITY]; 50], 500);
    assert_eq!((ahead.rise(), ahead.raise()), (0.0, 0.0));
    // The own foot is nearer than where it begins to look.
    ahead.see(&[[0.1, -0.08], [0.17, 0.1]].repeat(20), 0);
    assert_eq!(ahead.rise(), 0.0);
    // Whatever is nearer than that is not the floor in front of a step either.
    let mut points = vec![[0.1, -0.3]; 20];
    points.extend((0..60).map(|k| [0.2 + 0.01 * k as f32, -0.08]));
    ahead.see(&points, 0);
    assert!(ahead.rise() < 0.001);
    // A tilt that makes no sense is the last one that did.
    for _ in 0..200 {
        ahead.step(f32::NAN, DT);
    }
    ahead.see(&picture(0.0, 0.45, 0.15, 0.0, 0.0, &mut Dice(1)), 0);
    assert!(ahead.rise() > 0.05);
    let mut none = Ahead::new(Look::NONE);
    none.step(0.0, DT);
    none.see(&picture(0.0, 0.45, 0.15, 0.0, 0.0, &mut Dice(1)), 0);
    assert_eq!(none.raise(), 0.0);
}

#[test]
fn finds_out_how_it_sits_from_somebody_who_stands() {
    let mut dice = Dice(7);
    // The board believes that the shank is upright. It leans forward by 19°, and the lidar is strapped on another 4° off.
    let wrong = -0.4;
    let run = |stands: bool, dice: &mut Dice| {
        let (mut ahead, mut most) = (Ahead::new(LOOK), 0.0_f32);
        for n in 0..600 {
            let tilt = if n < 300 {
                0.0
            } else {
                0.3 * (0.02 * (n - 300) as f32).sin()
            };
            ahead.step(tilt, DT);
            if n % 16 == 0 {
                ahead.see(&picture(tilt + wrong, 9.0, 0.0, 0.0, 0.008, dice), 0);
            }
            if n == 299 && stands {
                ahead.stand(tilt);
            }
            if n >= 300 {
                most = most.max(ahead.rise());
            }
        }
        most
    };
    let (with, without) = (run(true, &mut dice), run(false, &mut dice));
    assert!(with < 0.015 && without > 0.03, "{with} {without}");
}
