//! Strides of a made-up leg, where it is known when the foot lands and how hard the ankle pushes.

use outrigger_sim::adapt::Stride;
use outrigger_sim::stride::Meter;
use outrigger_sim::walker::Leg;

const WEIGHT: f64 = 800.0;
const TURN: f64 = 0.002;

/// Steps of a stride of 1 s: the foot carries for 0.6 s, and is in the air for 0.4 s. `load` gets the step and the usual load, in shares of the
/// weight. The muscles push with 40 N·m and the motor with 10 N·m from 0.2 to 0.6 s, and otherwise the muscles pull the toes up with 5 N·m.
fn walk(meter: &mut Meter, strides: usize, load: impl Fn(usize, f64) -> f64) -> Vec<Stride> {
    let mut found = Vec::new();
    for _ in 0..strides {
        for step in 0..500 {
            let usual = if step < 300 { 1.0 } else { 0.0 };
            let pushes = (100..300).contains(&step);
            let leg = Leg {
                load: WEIGHT * load(step, usual),
                own: if pushes { 40.0 } else { -5.0 },
                helped: if pushes { 10.0 } else { 0.0 },
                ..Leg::default()
            };
            found.extend(meter.note(&leg, 0.25, TURN));
        }
    }
    found
}

fn is_right(strides: &[Stride]) {
    for stride in strides {
        assert!((stride.seconds - 1.0).abs() < 1e-9, "{stride:?}");
        // 0.4 s of 1 s, and nothing of the pull the other way.
        assert!((stride.own.ankle - 16.0).abs() < 1e-9, "{stride:?}");
        assert!((stride.helped.ankle - 4.0).abs() < 1e-9, "{stride:?}");
        assert!((stride.effort - 0.25).abs() < 1e-9, "{stride:?}");
    }
}

#[test]
fn it_measures_what_the_leg_did() {
    let mut meter = Meter::new(WEIGHT);
    let strides = walk(&mut meter, 6, |_, load| load);
    // The first landing is not seen, because the foot was not in the air before. From the second one on, each landing ends a stride.
    assert_eq!(strides.len(), 4);
    is_right(&strides);
    assert!(
        strides
            .iter()
            .all(|stride| (stride.load - 0.6).abs() < 1e-9)
    );
}

#[test]
fn a_foot_that_bounces_lands_once() {
    let mut meter = Meter::new(WEIGHT);
    // It is in the air again from 10 to 90 ms after it landed.
    let bounces = |step: usize, load: f64| if (5..45).contains(&step) { 0.0 } else { load };
    let strides = walk(&mut meter, 6, bounces);
    assert_eq!(strides.len(), 4);
    is_right(&strides);
}

#[test]
fn toes_that_brush_over_the_floor_do_not_land() {
    let mut meter = Meter::new(WEIGHT);
    // 40 ms after the foot left the floor, and again 0.12 s before it lands.
    let brushes = |step: usize, load: f64| {
        if (320..330).contains(&step) || (430..440).contains(&step) {
            0.05
        } else {
            load
        }
    };
    let strides = walk(&mut meter, 6, brushes);
    assert_eq!(strides.len(), 4);
    is_right(&strides);
}

#[test]
fn a_foot_that_stays_on_the_floor_makes_no_strides() {
    assert!(walk(&mut Meter::new(WEIGHT), 6, |_, _| 0.5).is_empty());
    assert!(walk(&mut Meter::new(WEIGHT), 6, |_, _| 0.0).is_empty());
    assert!(walk(&mut Meter::new(WEIGHT), 6, |_, _| f64::NAN).is_empty());
}
