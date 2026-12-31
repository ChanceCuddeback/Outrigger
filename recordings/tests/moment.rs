//! The torque of the ankle from what the floor does to the foot.

use outrigger::{
    insole::Load,
    moment::{CORRECTIONS, Correction, floor_moment},
};

#[test]
fn is_the_torque_that_holds_a_standing_person() {
    // On one leg, with the weight 5 cm in front of the ankle.
    let load = Load {
        force: 9.81,
        center: 0.05,
    };
    assert!((floor_moment(&load, 0.0, 0.08) - 9.81 * 0.05).abs() < 1e-5);
}

#[test]
fn agrees_with_the_cross_product_for_any_tilt() {
    // The floor pushes straight up with 12 N/kg at a spot of the sole. Worked out in the room, without any formula of the foot.
    for tilt in [-0.7_f64, -0.2, 0.0, 0.3] {
        for (place, height) in [(0.13, 0.08), (-0.05, 0.08), (0.05, 0.10)] {
            let (sin, cos) = tilt.sin_cos();
            // How far the spot is in front of the ankle, in the room.
            let ahead = place * cos + height * sin;
            let truth = 12.0 * ahead;
            // An insole only feels what comes straight up from the sole.
            let load = Load {
                force: (12.0 * cos) as f32,
                center: place as f32,
            };
            let found = f64::from(floor_moment(&load, tilt as f32, height as f32));
            assert!(
                (found - truth).abs() < 1e-4,
                "{found} instead of {truth} at {tilt}"
            );
        }
    }
}

#[test]
fn a_foot_in_the_air_needs_nothing_however_it_is_held() {
    let air = Load {
        force: 0.0,
        center: 0.0,
    };
    let correction = Correction([5.0; CORRECTIONS]);
    for tilt in [-1.0, 0.0, 0.9] {
        assert_eq!(floor_moment(&air, tilt, 0.08), 0.0);
        assert_eq!(correction.corrected(&air, tilt, 0.4, 0.08), 0.0);
    }
}

#[test]
fn what_was_learned_can_never_take_over() {
    // Numbers that make no sense, as from training on the wrong thing.
    let wild = Correction([
        1000.0, -1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0,
    ]);
    for (force, center) in [(10.0, 0.12), (3.0, -0.04), (12.0, 0.02)] {
        let load = Load { force, center };
        let plain = floor_moment(&load, -0.2, 0.08);
        let corrected = wild.corrected(&load, -0.2, 0.3, 0.08);
        assert!(
            (corrected - plain).abs() <= 0.3 * plain.abs() + 0.1 + 1e-5,
            "{plain} became {corrected}"
        );
    }
    let nan = Correction([f32::NAN; CORRECTIONS]);
    let load = Load {
        force: 10.0,
        center: 0.1,
    };
    assert_eq!(
        nan.corrected(&load, 0.0, 0.0, 0.08),
        floor_moment(&load, 0.0, 0.08)
    );
}
