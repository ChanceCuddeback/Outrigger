//! Lifting the toes higher after they came too close to the floor.

use outrigger::clearance::Clearance;

const CLEAR: Clearance = Clearance {
    least: 0.025,
    highest: 0.5,
    keeps: 5.0,
};
const BALL: f32 = 0.135;
const NEUTRAL: f32 = 0.087;
const DT: f32 = 0.002;

/// A leg that swings over a step for `seconds`, with the ball this far above the edge.
fn passes(last: f32, angle: f32, gap: f32, seconds: f32) -> f32 {
    (0..(seconds / DT) as usize).fold(last, |last, _| {
        CLEAR.raised(last, [NEUTRAL, angle, gap, BALL], 1.0, DT)
    })
}

#[test]
fn the_new_angle_would_have_given_enough_room() {
    // Turns the foot around the ankle, on paper: the ball goes up by its distance times the sine.
    for (angle, gap) in [(0.1_f32, 0.01), (0.3, 0.02), (0.35, 0.005)] {
        let needed = CLEAR.needed(angle, gap, BALL);
        let height = |angle: f32| BALL * angle.sin();
        let now = gap + height(needed) - height(angle);
        assert!((now - CLEAR.least).abs() < 0.002, "{now}");
    }
    // With enough room, it asks for nothing.
    assert_eq!(CLEAR.needed(0.2, 0.03, BALL), 0.2);
}

#[test]
fn gets_there_within_one_pass_and_never_beyond() {
    let raised = passes(0.0, 0.3, 0.01, 0.05);
    let needed = CLEAR.needed(0.3, 0.01, BALL) - NEUTRAL;
    assert!(
        raised <= needed && raised > 0.95 * needed,
        "{raised} of {needed}"
    );
    // An ankle does not go up without end, whatever the sensor says.
    let mut raised = 0.0;
    for _ in 0..100 {
        raised = passes(raised, NEUTRAL + raised, 0.0, 0.1);
    }
    assert!(raised <= CLEAR.highest - NEUTRAL + 1e-6);
}

#[test]
fn climbs_stairs_with_the_room_it_wants() {
    // Without help from the person, the ankle goes where the lift holds it. Every step of the stairs is 1.3 s after the last one.
    let (mut raised, mut gaps) = (0.0_f32, vec![]);
    for _ in 0..8 {
        let angle = NEUTRAL + raised;
        // At neutral, the ball would hit the edge 15 mm below it.
        let gap = -0.015 + BALL * (angle.sin() - NEUTRAL.sin());
        gaps.push(gap);
        raised = passes(raised, angle, gap, 0.04);
        for _ in 0..(1.26 / DT) as usize {
            raised = CLEAR.raised(raised, [NEUTRAL, angle, 0.1, BALL], 1.0, DT);
        }
    }
    // It loses a quarter between two steps, and gets most of it back.
    assert!(
        gaps[0] < 0.0 && gaps[2..].iter().all(|gap| *gap > 0.010),
        "{gaps:?}"
    );
}

#[test]
fn forgets_within_some_seconds() {
    let start = passes(0.0, 0.3, 0.01, 0.05);
    let after = (0..(CLEAR.keeps / DT) as usize).fold(start, |last, _| {
        CLEAR.raised(last, [NEUTRAL, 0.1, 0.1, BALL], 1.0, DT)
    });
    assert!((after / start - (-1.0_f32).exp()).abs() < 0.01);
}

#[test]
fn only_a_leg_that_swings_with_too_little_room_counts() {
    let raised = |gap: f32, swings: f32| CLEAR.raised(0.0, [NEUTRAL, 0.3, gap, BALL], swings, DT);
    assert_eq!(raised(0.0, 0.0), 0.0);
    assert_eq!(raised(0.026, 1.0), 0.0);
    assert!(raised(0.0, 1.0) > raised(0.0, 0.5) && raised(0.0, 0.5) > 0.0);
    // No jump where it begins.
    assert!(raised(0.0249, 1.0) < 0.002);
}

#[test]
fn bad_numbers_change_nothing() {
    for bad in [f32::NAN, f32::INFINITY] {
        for place in 0..4 {
            let mut numbers = [NEUTRAL, 0.3, 0.01, BALL];
            numbers[place] = bad;
            assert_eq!(CLEAR.raised(0.1, numbers, 1.0, DT), 0.1);
        }
        assert_eq!(CLEAR.raised(bad, [NEUTRAL, 0.3, 0.01, BALL], 1.0, DT), 0.0);
        assert_eq!(CLEAR.raised(0.1, [NEUTRAL, 0.3, 0.01, BALL], bad, DT), 0.1);
    }
    assert_eq!(
        Clearance::NONE.raised(0.0, [NEUTRAL, 0.3, 0.0, BALL], 1.0, DT),
        0.0
    );
}

#[test]
fn a_foot_that_hangs_low_does_not_take_away_what_was_learned() {
    // This moment alone would ask for less. It still only goes back as fast as it forgets.
    let raised = passes(0.35, 0.1, 0.02, 0.05);
    assert!(
        (raised - 0.35 * (-0.05_f32 / CLEAR.keeps).exp()).abs() < 0.001,
        "{raised}"
    );
}
