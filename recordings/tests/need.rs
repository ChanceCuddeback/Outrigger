//! Finding out whether somebody needs the lift.

use outrigger::need::{Need, Needed};

const NEED: Need = Need {
    hangs: -0.17,
    fine: -0.035,
    starts: 0.0,
};
const DT: f32 = 0.002;

/// So many swings of 0.2 s with this angle, in degrees, over the time in the swing from 0 to 1.
fn swings(mut last: Needed, count: u32, angle: impl Fn(f32) -> f32) -> Needed {
    for _ in 0..count {
        for i in 0..100 {
            last = NEED.step(last, angle(i as f32 / 100.0).to_radians(), 1.0, DT);
        }
        // On the floor, the ankle does what it likes.
        for _ in 0..400 {
            last = NEED.step(last, -40.0_f32.to_radians(), 0.0, DT);
        }
    }
    last
}

#[test]
fn healthy_toes_need_nothing() {
    // They come up from 15° down to 10° up, which is 0° on average or more.
    let after = swings(NEED.start(), 500, |x| (-15.0 + 50.0 * x).min(10.0));
    assert!(after.share < 0.05, "{}", after.share);
}

#[test]
fn toes_that_reach_for_the_next_stair_need_nothing() {
    // What healthy people of the Georgia Tech dataset do down stairs, in degrees, each 40 ms: toes up first, and then far down.
    let way = [5.0, 4.0, -1.0, -9.0, -18.0, -25.0];
    let down = |x: f32| {
        let (i, rest) = ((x * 5.0) as usize, (x * 5.0).fract());
        way[i] + (way[i + 1] - way[i]) * rest
    };
    // On average over the swing, they hang, so that is not what counts.
    assert!((0..100).map(|i| down(i as f32 / 100.0)).sum::<f32>() / 100.0 < -5.0);
    let after = swings(NEED.start(), 500, down);
    assert!(after.share < 0.05, "{}", after.share);
}

#[test]
fn a_short_stop_does_not_begin_a_new_swing() {
    // The toes reach down at the end, and for some ms the swing is not sure.
    let mut last = swings(NEED.start(), 1, |_| 5.0);
    for i in 0..100 {
        let (angle, swings) = match i {
            0..50 => (5.0_f32, 1.0),
            50..60 => (-25.0, 0.0),
            _ => (-25.0, 1.0),
        };
        last = NEED.step(last, angle.to_radians(), swings, DT);
    }
    assert!(last.share < 0.01, "{}", last.share);
}

#[test]
fn hanging_toes_get_all_of_it_within_one_swing() {
    let after = swings(NEED.start(), 1, |_| -25.0);
    assert!(after.share > 0.9, "{}", after.share);
    // In between, some of it.
    let some = swings(NEED.start(), 20, |_| -6.0).share;
    assert!(some > 0.3 && some < 0.7, "{some}");
    // It begins softly: a tenth of the way from fine to hanging gives much less than a tenth.
    let little = swings(NEED.start(), 20, |_| (NEED.fine - 0.1 * 0.135).to_degrees()).share;
    assert!(little < 0.04, "{little}");
}

#[test]
fn it_goes_away_over_minutes() {
    let hung = swings(NEED.start(), 2, |_| -25.0);
    // A minute is about 60 swings of one leg.
    assert!(swings(hung, 60, |_| 10.0).share > 0.75);
    let late = swings(hung, 600, |_| 10.0).share;
    assert!(late < 0.2 && late > 0.05, "{late}");
}

#[test]
fn it_never_leaves_0_to_1_and_does_not_jump() {
    let mut last = NEED.start();
    for i in 0..20_000 {
        let angle = 2.0 * (i as f32 * 0.7).sin();
        let next = NEED.step(last, angle, 1.0, DT);
        assert!((0.0..=1.0).contains(&next.share) && (next.share - last.share).abs() < 0.06);
        last = next;
    }
}

#[test]
fn bad_numbers_change_nothing() {
    let last = swings(NEED.start(), 20, |_| -6.0);
    assert!(last.share > 0.1 && last.share < 0.9);
    assert_eq!(NEED.step(last, f32::NAN, 1.0, DT), last);
    assert_eq!(NEED.step(last, 0.0, f32::NAN, DT), last);
    assert_eq!(NEED.step(last, 0.0, 1.0, f32::INFINITY), last);
    assert_eq!(NEED.step(last, 0.0, 1.0, 0.0), last);
    let upside_down = Need {
        hangs: 0.1,
        fine: -0.1,
        starts: 0.0,
    };
    assert_eq!(upside_down.step(last, -1.0, 1.0, DT), last);
}

#[test]
fn somebody_with_drop_foot_starts_with_all_of_it() {
    let start = |starts: f32| Need { starts, ..NEED }.start().share;
    assert_eq!(
        (start(1.0), start(7.0), start(-1.0), start(f32::NAN)),
        (1.0, 1.0, 0.0, 0.0)
    );
    // The first swing does not take it away, even if the lift already holds the toes up.
    assert!(
        swings(
            Need {
                starts: 1.0,
                ..NEED
            }
            .start(),
            1,
            |_| 15.0
        )
        .share
            > 0.99
    );
}
